"""Plans the "Cutting the release" staging builds (release playbook steps 1, 2,
and the start of 5), checking everything that can be checked first.

This version only PRINTS the plan; it never starts a Jenkins job. It:

- validates the version (with or without a leading "v");
- finds the release sha (default: the tip of the `nightly-release` branch)
  and checks it matches the release notes' `newest_commit`;
- checks Jenkins health (Nightly Production idle, Production clean) and that
  the Staging view has exactly the expected jobs;
- warns if binaries for this version are already staged (re-staging the same
  version can be served stale by the CDN for up to a day);
- prints the exact command that would start each staging job, and what to
  run afterwards.

Usage:

  bazel run //tools/release_engineering:stage_release -- --version 1.2.0

Starting the jobs requires a Jenkins API token (Jenkins: your user ->
Security -> Add new token) saved as one line "<user>:<token>" in
~/.config/drake_jenkins_api_token.txt (chmod 600).
"""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request

from tools.release_engineering import release_info

_TOKEN_FILE = "~/.config/drake_jenkins_api_token.txt"


def _get_json(path):
    # Quote the path but keep Jenkins' tree syntax ([], commas) intact.
    url = f"{release_info.JENKINS_URL}/{path}"
    with urllib.request.urlopen(url, timeout=30) as f:
        return json.load(f)


def _url_exists(url):
    request = urllib.request.Request(url, method="HEAD")
    try:
        with urllib.request.urlopen(request, timeout=30) as f:
            return f.status == 200
    except urllib.error.HTTPError:
        return False


def _nightly_release_sha():
    out = subprocess.run(
        [
            "git",
            "ls-remote",
            "https://github.com/RobotLocomotion/drake",
            "refs/heads/nightly-release",
        ],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return out.split()[0]


def _notes_newest_commit(version):
    drake_root = Path(__file__).resolve().parent.parent.parent
    notes = drake_root / "doc" / "_release-notes" / f"{version}.md"
    if not notes.exists():
        return None, notes
    match = re.search(
        r"Current newest_commit ([0-9a-f]{40})", notes.read_text()
    )
    return (match.group(1) if match else None), notes


def _view_jobs(view):
    data = _get_json(
        f"view/{urllib.parse.quote(view)}/api/json?tree=jobs[name,color]"
    )
    return {x["name"]: x["color"] for x in data["jobs"]}


def main():
    parser = argparse.ArgumentParser(
        prog="stage_release",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument("--version", required=True, help="M.m.p ('v' ok)")
    parser.add_argument(
        "--sha",
        help="The release sha (default: tip of nightly-release)",
    )
    args = parser.parse_args()

    problems = []
    try:
        version, bare = release_info.parse_version(args.version)
    except release_info.VersionError as e:
        parser.error(str(e))

    # The sha.
    nightly = _nightly_release_sha()
    sha = args.sha or nightly
    if not re.fullmatch(r"[0-9a-f]{40}", sha):
        parser.error(f"--sha must be a full 40-character sha, not {sha}")
    print(f"Release:        {version}  (Jenkins release_version={bare})")
    print(f"Release sha:    {sha}")
    print(f"nightly-release tip: {nightly}")
    if sha != nightly:
        problems.append("The sha is not the tip of nightly-release.")
    newest, notes = _notes_newest_commit(version)
    if newest is None:
        problems.append(f"Could not read newest_commit from {notes}.")
    else:
        print(f"Notes newest_commit: {newest}")
        if newest != sha:
            problems.append(
                "The notes' newest_commit differs from the sha; run "
                "relnotes --action=update --target_commit=<sha> first."
            )

    # Jenkins health.
    print()
    for view in ("Nightly Production", "Production"):
        jobs = _view_jobs(view)
        running = sorted(k for k, v in jobs.items() if v.endswith("_anime"))
        failing = sorted(
            k
            for k, v in jobs.items()
            if v.split("_")[0] not in ("blue", "notbuilt", "disabled")
        )
        print(
            f"{view}: {len(jobs)} jobs, {len(running)} running, "
            f"{len(failing)} not green"
        )
        for k in failing:
            print(f"    not green: {k} ({jobs[k]})")
        if view == "Nightly Production" and running:
            problems.append(
                "Nightly Production is still running; wait for it to finish."
            )
        if failing:
            problems.append(
                f"{view} is not clean; per the playbook, try again tomorrow."
            )
    staging = _view_jobs("Staging")
    if sorted(staging) != sorted(release_info.STAGING_JOBS):
        problems.append(
            "The Staging view's jobs differ from release_info.STAGING_JOBS: "
            f"view-only {sorted(set(staging) - set(release_info.STAGING_JOBS))}"
            f", expected-only "
            f"{sorted(set(release_info.STAGING_JOBS) - set(staging))}"
        )
    building = sorted(k for k, v in staging.items() if v.endswith("_anime"))
    if building:
        problems.append(f"Staging jobs already running: {building}")

    # Already staged?
    staged = [
        x
        for x in release_info.binary_filenames(bare)
        if _url_exists(f"{release_info.STAGING_BASE_URL}/{x}")
    ]
    if staged:
        problems.append(
            f"{len(staged)} binaries for {version} are already staged; "
            "re-staging the same version can be served stale by the CDN "
            "for up to 24 hours."
        )

    # Token presence (never print its contents).
    token_path = os.path.expanduser(_TOKEN_FILE)
    if not os.path.exists(token_path):
        problems.append(f"No Jenkins API token at {_TOKEN_FILE}.")

    # The plan.
    print()
    print("Plan (NOT executed; this version only prints it):")
    for job in release_info.STAGING_JOBS:
        print(
            f'  curl -s -X POST --user "$(cat {_TOKEN_FILE})" '
            f"{release_info.JENKINS_URL}/job/{job}/buildWithParameters "
            f"--data-urlencode sha1={sha} "
            f"--data-urlencode release_version={bare}"
        )
    print()
    print("Each should answer HTTP 201. The builds take about 70 minutes.")
    print("Then check, and finally download, with:")
    print(
        "  bazel run //tools/release_engineering:download_release_candidate "
        f"-- --version {version} --check_only"
    )
    print(
        "  bazel run //tools/release_engineering:download_release_candidate "
        f"-- --version {version}"
    )

    print()
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print(f"  - {p}")
        sys.exit(1)
    print("No problems found.")


if __name__ == "__main__":
    main()
