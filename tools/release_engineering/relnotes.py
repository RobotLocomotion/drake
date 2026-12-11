r"""Tool to help populate doc/_release-notes/*.md entries by automatically
adding commit messages' content into a structured document template.

This program is intended only for use by Drake maintainers who are preparing
Drake's release notes documentation.

This program is supported only on Ubuntu (not macOS).

The usage of this tool is outlined in the Drake release playbook
document:

  https://drake.mit.edu/release_playbook.html

The tool reads the commit history of github.com/RobotLocomotion/drake using
the GitHub APIs -- the status of your current git clone is ignored.

Use bazel to build the executable relnotes tool:

  bazel build //tools/release_engineering:relnotes   # build
  bazel-bin/tools/release_engineering/relnotes       # run

To query GitHub APIs, you'll need to authenticate yourself first,
via a GitHub API token.

To create the required ~/.config/readonly_github_api_token.txt file, open a
browser to https://github.com/settings/tokens and create a new token (it does
not need any extra permissions; the default "no checkboxes are set" is good),
and save the plaintext hexadecimal token to that file. Tokens expire; if the
tool reports that GitHub rejected the token, create a new one.

Actions:

  --action=initial   Create the notes file for a new release and immediately
                     fill it in (create + update). Requires --prior_version.
  --action=create    Create only the (empty) notes skeleton.
  --action=update    Add every release-worthy PR in the notes' commit range
                     (up to --target_commit, or master) that relnotes has not
                     already emitted. Re-running is safe: PRs already emitted
                     are skipped, so a PR relabeled after the fact (e.g., from
                     "release notes: none") is picked up, while a bullet an
                     editor deliberately deleted is not re-added. Dependency
                     updates are written in final form into Build dependencies
                     (merged and sorted); a dependency update that also
                     changes public Drake code gets a [DEP-CHECK] placeholder
                     in its component's section for a human to decide.
  --action=check     Offline lint of the notes: every emitted PR still cited
                     (or listed as intentionally omitted), link definitions,
                     template structure, unpolished items. Run after edits.
                     After finalize, also enforces the structure policy.
  --action=finalize  Offline, ONLY at the very end, when the release date is
                     chosen (requires --release_date=YYYY-MM-DD): sets the
                     date, and applies the structure policy -- drop empty
                     "New features"/"Fixes" subsections; a section with no
                     items keeps a single "* None". Don't run it earlier; the
                     empty subsections are useful scaffolding while
                     polishing.
  --action=audit     Report label problems in the notes' commit range:
                     deprecation markers added/removed without the matching
                     label (and vice versa), and "release notes: none" PRs
                     that touch public API files.

To record that a PR was intentionally left out of the notes, add its number
to a line in the trailing comment block like:

  Intentionally omitted: 12345 12346

Examples:

To start the release notes for a new release (this creates the notes file
and fills it in with everything merged since the prior release):

  bazel build //tools/release_engineering:relnotes
  bazel-bin/tools/release_engineering/relnotes --action=initial \
    --version=v1.2.0 --prior_version=v1.1.0

Later, after more commits have landed on master, to add them to the existing
notes (this is safe to repeat as often as needed):

  bazel-bin/tools/release_engineering/relnotes --action=update \
    --version=v1.2.0

After editing the notes (by hand), to check that nothing was lost:

  bazel-bin/tools/release_engineering/relnotes --action=check \
    --version=v1.2.0

To review label problems (e.g., unlabeled deprecations) in the release's
commit range:

  bazel-bin/tools/release_engineering/relnotes --action=audit \
    --version=v1.2.0

At the very end, when the release date is chosen:

  bazel-bin/tools/release_engineering/relnotes --action=finalize \
    --version=v1.2.0 --release_date=2026-12-16
"""

import argparse
from collections import Counter
import logging
import os.path
from pathlib import Path
import re
import sys
import time

import github3

from tools.release_engineering import relnotes_text


def _format_inline_pr_link(pr_num):
    """Return an inline link to the PR `pr_num`.  The corresponding
    `_format_ref_pr_link` text must appear later in the file."""
    return relnotes_text.format_inline_pr_link(pr_num)


def _format_ref_pr_link(pr_num):
    """Return a reference link to the PR `pr_num`.  This goes at the bottom of
    the file and allows earlier `_format_inline_pr_link` to work."""
    url = f"https://github.com/RobotLocomotion/drake/pull/{pr_num}"
    return f"[_#{pr_num}]: {url}"


def _filename_to_primary_package(filename):
    """Given a filename (e.g., "systems/framework/system.h"), return its
    primary package (e.g., "systems").
    """
    if filename.startswith("tools/workspace/"):
        return "workspace"
    if filename.startswith("geometry/optimization/"):
        return "solvers"
    segments = filename.split("/")
    if len(segments) > 1:
        return segments[0]
    else:
        # For "." just make something up.
        return "tools"


def _pr_num_from_subject(subject):
    """Returns the PR number (as a str) from a squash-merge subject like
    "Fix the thing (#123)", or None."""
    match = re.match(r"^(.*) +\(#([\d]+)\)$", subject)
    return match.group(2) if match else None


def _format_commit(gh, drake, commit):
    """Returns a dict describing the given commit, or None if the commit is
    ineligible for release notes.

    The dict has keys:
      packages: list of top-level directories whose files were edited, most
                changed first.
      severities: the "release notes: ..." label suffixes.
      bullet: a "* TBD Detail (#123)  # body" summary for the release notes.
      pr_num: the PR number (str), or the commit sha if no PR was found.
      summary: the subject without the "(#123)" suffix.
      files: list of {filename, additions, deletions, patch} dicts.

    Ineligible commits are those where:
    - all changes were to files in dev directories; or
    - the "release notes: none" label has been applied to the PR.
    """
    # Grab the commit message subject and body.
    message = commit.message
    lines = message.splitlines()
    subject = lines[0]

    # Now, we'll try to find the pull request number and GH API object.  If
    # we can't find the PR number, we'll leave the sha there for someone to
    # clean up later.
    pr_num = commit.sha
    pr_summary = subject
    pr_object = None

    # See if the subject contained the pull request number.
    match = re.match(r"^(.*) +\(#([\d]+)\)$", subject)
    if match:
        # Yes; just use it.
        pr_summary, pr_num = match.groups()
        pr_object = drake.pull_request(int(pr_num))
    else:
        # No number in subject, so we'll have to look for PRs that mention this
        # commit.  Usually there is just the one PR in the search result (the
        # one that merged it), but sometimes other PRs might mention it (e.g.,
        # for reverts).
        time.sleep(0.2)  # Try not to hit GitHub API rate limits.
        results = list(
            gh.search_issues(
                f"{commit.sha} is:pr is:merged repo:RobotLocomotion/drake",
                number=2,
            )
        )
        if len(results) == 1:
            pr_object = results[0]
            pr_num = str(pr_object.number)

    # Check if this commit is ineligible due to a label, or otherwise which
    # kind of category it should appear in.
    label_needle = "release notes: "
    severities = []
    if pr_object is not None:
        for label in pr_object.labels:
            if not label["name"].startswith(label_needle):
                continue
            severity = label["name"][len(label_needle) :]
            severities.append(severity)
    else:
        # If we failed to associate the commit with a PR, ask the user to
        # manually check the label.
        severities = ["check label"]
    if severities == ["none"]:
        return None

    # Figure out which top-level package(s) were changed, to help the release
    # notes author sort things better.
    comparison = drake.compare_commits(
        base=commit.parents[0].get("sha"), head=commit.sha
    )
    files = [
        dict(
            filename=x.get("filename"),
            additions=x.get("additions", 0),
            deletions=x.get("deletions", 0),
            patch=x.get("patch", "") or "",
        )
        for x in comparison.files
    ]
    committed_files_weighted = {
        x.get("filename"): x.get("changes") for x in comparison.files
    }
    # If all files in the commit are in dev directories, return empty data to
    # indicate the commit is ineligible.
    committed_nondev_files = [
        x for x in committed_files_weighted if "/dev/" not in x
    ]
    if not committed_nondev_files:
        return None

    # Report packages in order of most lines changed.
    packages_weighted = sum(
        [
            Counter({_filename_to_primary_package(k): v})
            for k, v in committed_files_weighted.items()
        ],
        Counter(),
    )
    packages = [k for k, v in packages_weighted.most_common()] or ["tools"]
    if len(packages) > 1 and "bindings" in packages:
        packages.remove("bindings")

    # Remove subject line trailing period(s).
    nice_summary = pr_summary.strip().rstrip(".").strip()

    # If there is a commit message body, turn it into some end-of-line text
    # that we'll have to editorialize by hand. Also ignore "Co-Authored-By:
    # ..." (inserted by GitHub) as it's irrelevant.
    detail = " ".join(
        [
            x.strip()
            for x in lines[1:]
            if x and "co-authored-by:" not in x.lower()
        ]
    )
    # When squashing, reviewable repeats the subject in the body.
    redundant_detail = f"* {pr_summary}"
    if detail.startswith(redundant_detail):
        detail = detail[len(redundant_detail) :].strip()
    if detail:
        detail = f"  # {detail}"

    # Add a multi-packages hint, if we have too many.
    preamble = ""
    if len(packages) > 1:
        preamble = "[" + ",".join(packages) + "] "

    # Format as top-level bullet point.
    inline_link = _format_inline_pr_link(pr_num)
    bullet = f"* TBD {preamble}{nice_summary} ({inline_link}){detail}"
    return dict(
        packages=packages,
        severities=severities,
        bullet=bullet,
        pr_num=pr_num,
        summary=nice_summary,
        files=files,
    )


def _insert_into_section(lines, section_name, bullet, subsection=None):
    """Inserts the given bullet into a section indicated by `section_name`.

    The section is identified by a line that looks like:
      <relnotes for name1(,name2,name3) go here>.

    If `subsection` ("New features" or "Fixes") is given and that section has
    such a subsection, the bullet goes there; otherwise it goes just below
    the marker line. `section_name` should only appear once in lines.
    """
    relnotes_text.insert_bullet(lines, section_name, bullet, subsection)


def _dep_check_bullet(info, deps, public, internal):
    """Returns a [DEP-CHECK] placeholder bullet for a dependency update that
    also changed public Drake code."""
    by_name = {f["filename"]: f for f in info["files"]}

    def describe(names):
        return (
            ", ".join(
                f"{n} (+{by_name[n]['additions']}/-{by_name[n]['deletions']})"
                for n in names
            )
            or "none"
        )

    patches = "\n".join(f["patch"] for f in info["files"])
    added, removed = relnotes_text.deprecation_markers(patches)
    bindings = any(n.startswith("bindings/") for n in public)
    tests = any(
        re.search(r"(/test/|_test\.)", f["filename"]) for f in info["files"]
    )
    yes = {True: "yes", False: "no"}
    link = _format_inline_pr_link(info["pr_num"])
    return (
        f"* [DEP-CHECK] TBD {info['summary']} ({link})"
        f"  # Dependency update also changed Drake code. Is any of it"
        f" user-visible? If not, delete this line. deps: {'; '.join(deps)}."
        f" public files: {describe(public)}."
        f" internal files: {describe(internal)}."
        f" bindings: {yes[bindings]}."
        f" deprecations: {yes[bool(added or removed)]}."
        f" tests changed: {yes[tests]}."
    )


def _insert_commit(lines, info):
    """Files one formatted commit into the notes. Returns the number of
    bullets inserted."""
    severities = info["severities"]
    primary_package = info["packages"][0]
    if not severities or severities == ["check label"]:
        # Don't silently drop a PR that lacks a "release notes: ..." label
        # (or whose PR we couldn't find); file it for a human to triage.
        tag = "check label" if severities else "no release notes label"
        _insert_into_section(
            lines, primary_package, f"* [{tag}] {info['bullet'][2:]}"
        )
        return 1
    tagged = f"* [{' '.join(severities)}] {info['bullet'][2:]}"
    count = 0

    # Dependency updates are mechanical: write them in final form.
    deps = relnotes_text.classify_dependency_commit(
        info["summary"], [f["filename"] for f in info["files"]]
    )
    handled_primary = False
    if deps is not None and set(severities) & {"fix", "feature"}:
        link = _format_inline_pr_link(info["pr_num"])
        for body in deps:
            _insert_into_section(lines, "workspace", f"* {body} ({link})")
            count += 1
        public, internal = relnotes_text.code_files_changed_by_dependency(
            [f["filename"] for f in info["files"]]
        )
        if public:
            package = _filename_to_primary_package(public[0])
            try:
                _insert_into_section(
                    lines,
                    package,
                    _dep_check_bullet(info, deps, public, internal),
                )
            except RuntimeError:
                _insert_into_section(
                    lines,
                    "tools",
                    _dep_check_bullet(info, deps, public, internal),
                )
            count += 1
        handled_primary = True

    # For each known severity tag, we insert the bullet into the document
    # at a particular section. The bullet can be filed in multiple
    # sections. Unknown tags are an error.
    insertion_points = {
        "fix": primary_package,
        "feature": primary_package,
        "breaking change": "breaking-changes",
        "newly deprecated": "newly-deprecated",
        "removal of deprecated": "deprecated-removed",
        "announce": "announcements",
    }
    primary_used = handled_primary
    for severity in severities:
        package_name = insertion_points.get(severity, "")
        if package_name == "":
            raise RuntimeError(
                f"Unknown severity ('{severity}') prevents disposition:\n"
                f"   '{tagged[2:]}'"
            )
        subsection = None
        if package_name == primary_package:
            if primary_used:
                # We only file once per primary package.
                continue
            primary_used = True
            # File it in the subsection that matches its label.
            if "feature" in severities:
                subsection = "New features"
            elif "fix" in severities:
                subsection = "Fixes"
        _insert_into_section(lines, package_name, tagged, subsection)
        count += 1
    return count


def _read_commit_range(lines):
    """Returns (oldest_sha, newest_sha, newest_line_index) from the notes."""
    oldest = None
    newest = None
    newest_line = None
    for i, one_line in enumerate(lines):
        match = re.search(
            r"Current oldest_commit ([0-9a-f]{40}) .exclusive.", one_line
        )
        if match:
            (oldest,) = match.groups()
        match = re.search(
            r"Current newest_commit ([0-9a-f]{40}) .inclusive.", one_line
        )
        if match:
            assert not newest
            (newest,) = match.groups()
            newest_line = i
    if not oldest or not newest:
        raise RuntimeError("Could not find oldest_commit / newest_commit")
    return oldest, newest, newest_line


def _update(args, notes_filename, gh, drake, target_commit):
    """The --action=update action."""

    # Read in the existing content.
    text = notes_filename.read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)
    oldest, prior_newest, newest_line = _read_commit_range(lines)
    logging.debug(f"Range ({oldest}, {prior_newest}]")

    # The record of what we've emitted so far. Files from before the record
    # existed treat every cited PR as emitted.
    emitted = relnotes_text.parse_emitted(text)
    if emitted is None:
        emitted = dict(relnotes_text.cited_prs(text))

    # Walk the whole range, newest to oldest.
    start = target_commit or "master"
    commits = []
    for commit in drake.commits(sha=start):
        if commit.sha == oldest:
            break
        commits.append(commit)
        if len(commits) == args.max_num_commits:
            raise RuntimeError("Reached max_num_commits")
    else:
        raise RuntimeError(
            f"Did not reach oldest_commit {oldest} walking back from {start}"
        )
    shas = [c.sha for c in commits]
    if prior_newest != oldest and prior_newest not in shas:
        raise RuntimeError(
            f"{start} is older than the notes' newest_commit "
            f"({prior_newest}) or not on the master branch."
        )

    # Edit the newest_commit annotation.
    if commits:
        old_line = lines[newest_line]
        lines[newest_line] = re.sub(r"[0-9a-f]{40}", shas[0], old_line)

    # Add each not-yet-emitted commit to a section, based on its package.
    added_prs = set()
    added_bullets = 0
    for commit in commits:
        if len(commit.parents) > 1:
            logging.debug(f"Skipping merge commit {commit.sha}")
            continue
        subject = commit.message.splitlines()[0]
        key = _pr_num_from_subject(subject) or commit.sha
        if key in emitted:
            continue
        # Try not to hit GitHub API rate limits.
        time.sleep(0.2)
        info = _format_commit(gh, drake, commit)
        if info is None:
            # Ineligible (e.g., "release notes: none"). Not recorded, so a
            # later relabel will be picked up.
            continue
        count = _insert_commit(lines, info)
        pr_num = info["pr_num"]
        # A PR merged with a merge commit (not squashed) arrives as several
        # commits whose subjects lack "(#N)"; record each such commit's sha
        # so it isn't re-added, and total the bullets under the PR number.
        emitted[pr_num] = emitted.get(pr_num, 0) + count
        if key != pr_num:
            emitted[key] = 1
        added_prs.add(pr_num)
        added_bullets += count

    # Update the issue links.  Replace the text between these markers:
    # .. <begin issue links>
    # .. <end issue links>
    text = "".join(lines)
    text = relnotes_text.tidy_dependencies(text)
    lines = text.splitlines(keepends=True)
    begin = lines.index("<!-- <begin issue links> -->\n")
    end = lines.index("<!-- <end issue links> -->\n")
    assert begin < end
    pr_numbers = set()
    for i, one_line in enumerate(lines):
        if begin < i < end:
            continue
        while True:
            match = re.search(r"\[_#([0-9]*)\]", one_line)
            if not match:
                break
            (number,) = match.groups()
            pr_numbers.add(number)
            one_line = one_line[match.end(0) :]
    pr_links = [
        _format_ref_pr_link(n) + "\n" for n in sorted(pr_numbers, key=int)
    ]
    lines[begin + 1 : end] = pr_links
    text = relnotes_text.write_emitted("".join(lines), emitted)

    # Rewrite the notes file.
    temp_notes = notes_filename.with_suffix(".md~")
    temp_notes.write_text(text, encoding="utf-8")
    os.replace(temp_notes, notes_filename)

    # Summarize, so the person (or agent) running this knows what to triage.
    need_label = sum(
        1
        for x in lines
        if x.startswith(("* [no release notes label]", "* [check label]"))
    )
    dep_checks = sum(1 for x in lines if x.startswith("* [DEP-CHECK]"))
    print(
        f"relnotes: added {len(added_prs)} PRs ({added_bullets} bullets) "
        f"through {shas[0] if commits else prior_newest}. Now in the notes: "
        f"{need_label} item(s) needing a label decision, {dep_checks} "
        "[DEP-CHECK] item(s)."
    )


def _create(args, notes_dir, notes_filename, gh, drake):
    """The --action=create action."""

    if notes_filename.exists():
        raise RuntimeError(f"{notes_filename} already exists")

    # Update the version numbers in other documentation.
    for basename in ("apt.md", "from_binary.md"):
        full_path = notes_dir / "../_pages" / basename
        old_text = full_path.read_text(encoding="utf-8")
        new_text = old_text.replace(args.prior_version[1:], args.version[1:])
        full_path.write_text(new_text, encoding="utf-8")

    # Find the commit sha for the prior_version release.
    prior_sha = next(drake.commits(sha=args.prior_version)).sha
    logging.debug(f"Prior release {args.prior_version} was {prior_sha}")

    # Fill in the notes template.
    template = (notes_dir / "template.txt").read_text(encoding="utf-8")
    content = template.format(
        version=args.version[1:],
        prior_version=args.prior_version[1:],
        oldest_commit_exclusive=prior_sha,
        newest_commit_inclusive=prior_sha,
    )

    # Strip out "This document is the template ..." boilerplate, which is the
    # first line of the file.
    content = content[content.index("\n") + 1 :]

    # Write the notes skeleton to disk, with an empty emitted record.
    content = relnotes_text.write_emitted(content, {})
    notes_filename.write_text(content, encoding="utf-8")


def _check(notes_dir, notes_filename):
    """The --action=check action. Returns a process exit code."""
    text = notes_filename.read_text(encoding="utf-8")
    template = (notes_dir / "template.txt").read_text(encoding="utf-8")
    errors, warnings, report = relnotes_text.check(text, template)
    for x in errors:
        print(f"ERROR: {x}")
    for x in warnings:
        print(f"WARNING: {x}")
    print("\n".join(report))
    print("FAILED" if errors else "OK")
    return 1 if errors else 0


def _finalize(notes_dir, notes_filename, release_date):
    """The --action=finalize action. Returns a process exit code."""
    text = notes_filename.read_text(encoding="utf-8")
    try:
        text = relnotes_text.finalize(text, release_date)
    except ValueError as e:
        print(f"ERROR: {e}")
        return 1
    notes_filename.write_text(text, encoding="utf-8")
    return _check(notes_dir, notes_filename)


def _audit(notes_filename, drake, max_num_commits):
    """The --action=audit action. Returns a process exit code."""
    lines = notes_filename.read_text(encoding="utf-8").splitlines()
    oldest, newest, _ = _read_commit_range(lines)
    marker_problems = []
    none_public = []
    needle = "release notes: "
    count = 0
    for commit in drake.commits(sha=newest):
        if commit.sha == oldest:
            break
        count += 1
        if count > max_num_commits:
            raise RuntimeError("Reached max_num_commits")
        if len(commit.parents) > 1:
            continue
        subject = commit.message.splitlines()[0]
        pr_num = _pr_num_from_subject(subject)
        if pr_num is None:
            continue
        time.sleep(0.2)  # Try not to hit GitHub API rate limits.
        labels = {
            x["name"][len(needle) :]
            for x in drake.pull_request(int(pr_num)).labels
            if x["name"].startswith(needle)
        }
        comparison = drake.compare_commits(
            base=commit.parents[0].get("sha"), head=commit.sha
        )
        files = [x.get("filename") for x in comparison.files]
        diff = "\n".join(
            x.get("patch", "") or ""
            for x in comparison.files
            if "/test/" not in x.get("filename")
            and not x.get("filename").startswith("doc/_release-notes/")
        )
        added, removed = relnotes_text.deprecation_markers(diff)
        if added and "newly deprecated" not in labels:
            marker_problems.append(
                f"#{pr_num} adds deprecation markers but lacks 'newly "
                f"deprecated' ({subject})\n      e.g. {added[0][:100]}"
            )
        if removed and not added and "removal of deprecated" not in labels:
            marker_problems.append(
                f"#{pr_num} removes deprecation markers but lacks 'removal "
                f"of deprecated' ({subject})\n      e.g. {removed[0][:100]}"
            )
        if "newly deprecated" in labels and not added:
            marker_problems.append(
                f"#{pr_num} is labeled 'newly deprecated' but adds no "
                f"deprecation markers ({subject})"
            )
        if labels == {"none"}:
            public = [f for f in files if relnotes_text.is_public_api_file(f)]
            if public:
                none_public.append(
                    f"#{pr_num} ({subject})\n      "
                    + ", ".join(public[:6])
                    + (" ..." if len(public) > 6 else "")
                )
    else:
        raise RuntimeError(f"Did not reach oldest_commit {oldest}")
    print("== Deprecation markers vs. labels (review each):")
    print("\n".join(f"  {x}" for x in marker_problems) or "  none")
    print()
    print("== 'release notes: none' PRs touching public API files (review):")
    print("\n".join(f"  {x}" for x in none_public) or "  none")
    return 0


def _login(parser, token_file):
    """Returns (gh, drake) or exits with a helpful message."""
    path = os.path.expanduser(token_file)
    try:
        with open(path, "r") as f:
            token = f.read().strip()
    except FileNotFoundError:
        parser.error(
            f"GitHub token file {path} not found; see the instructions at the "
            "top of tools/release_engineering/relnotes.py"
        )
    gh = github3.login(token=token)
    try:
        drake = gh.repository("RobotLocomotion", "drake")
    except github3.exceptions.AuthenticationFailed:
        sys.exit(
            f"ERROR: GitHub rejected the API token in {path} (401 Bad "
            "credentials). It has probably expired. Create a new one at "
            "https://github.com/settings/tokens (no scopes needed) and save "
            "it to that file."
        )
    return gh, drake


def main():
    # Parse the args.
    parser = argparse.ArgumentParser(
        prog="relnotes",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument(
        "--action",
        type=str,
        choices=["initial", "create", "update", "check", "finalize", "audit"],
        required=True,
        help="What to do; see the actions described above",
    )
    parser.add_argument(
        "--version",
        type=str,
        required=True,
        help="Notes file to create or edit, e.g., v1.2.0",
    )
    parser.add_argument(
        "--prior_version",
        type=str,
        help="Prior revision (required iff creating new notes)",
    )
    parser.add_argument(
        "--max_num_commits",
        type=int,
        default=400,
        help="Stop after chasing this many commits",
    )
    parser.add_argument(
        "--target_commit",
        type=str,
        help="Use this as the target commit for --action=update. This *must* "
        "not be older than the notes' newest_commit, and must be a fully "
        "resolved 40-character SHA1.",
    )
    parser.add_argument(
        "--token_file",
        default="~/.config/readonly_github_api_token.txt",
        help="Uses an API token read from this filename (default: %(default)s)",
    )
    parser.add_argument(
        "--release_date",
        type=str,
        help="The release date (YYYY-MM-DD); required by --action=finalize",
    )
    parser.add_argument("--verbose", action="store_true", default=False)
    args = parser.parse_args()
    if args.verbose:
        logging.basicConfig(level=logging.DEBUG)
    if args.version[0] != "v":
        parser.error("Versions are formatted like vM.m.p with the 'v'")
    if args.prior_version and args.prior_version[0] != "v":
        parser.error("Versions are formatted like vM.m.p with the 'v'")
    if args.target_commit is not None:
        if args.action not in ("initial", "update"):
            parser.error(
                "--target_commit is only valid with --action=initial/update"
            )
        if not re.match(r"^[0-9a-f]{40}$", args.target_commit):
            parser.error(
                f"--target_commit={args.target_commit} is not a "
                f"40-character SHA1"
            )

    # Find the file to operate on.
    me = os.path.realpath(sys.argv[0])
    workspace = Path(os.path.dirname(os.path.dirname(os.path.dirname(me))))
    notes_dir = workspace / "doc/_release-notes"
    if not notes_dir.is_dir():
        parser.error("Could not find release_notes directory")
    notes_filename = notes_dir / f"{args.version}.md"

    # Offline actions.
    if args.action == "check":
        sys.exit(_check(notes_dir, notes_filename))
    if args.action == "finalize":
        if not args.release_date:
            parser.error("--action=finalize requires --release_date")
        sys.exit(_finalize(notes_dir, notes_filename, args.release_date))

    # Authenticate to GitHub.
    gh, drake = _login(parser, args.token_file)

    # Perform the requested action.
    if args.action in ("create", "initial"):
        if not args.prior_version:
            parser.error(
                f"--prior_version is required to --action={args.action}"
            )
        _create(args, notes_dir, notes_filename, gh, drake)
        if args.action == "initial":
            _update(args, notes_filename, gh, drake, args.target_commit)
    elif args.action == "update":
        _update(args, notes_filename, gh, drake, args.target_commit)
    else:
        assert args.action == "audit"
        sys.exit(_audit(notes_filename, drake, args.max_num_commits))


if __name__ == "__main__":
    main()
