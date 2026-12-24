"""Launches the release staging builds ("Cutting the release" steps 1, 2, and
the start of 5), after checking everything that can be checked first.

Without --execute it only checks and prints the plan. It:

- validates the version (with or without a leading "v");
- finds the release sha (default: the tip of the `nightly-release` branch)
  and checks it matches the release notes' `newest_commit`;
- checks Jenkins health (Nightly Production idle, Production clean), that
  the Staging view has exactly the expected jobs, and that none is running;
- checks that binaries for this version are not already staged (re-staging
  the same version can be served stale by the CDN for up to a day);
- checks that the Jenkins API token file exists;
- prints the plan.

With --execute=M.m.p (the version, repeated as a deliberate confirmation),
and only if the checks found no problems, it also starts each staging job,
confirms through the Jenkins API that each build received exactly the
intended sha1 and release_version, and prints the build URLs. If any job
fails to start correctly, it stops the builds it already started. With
--wait, it then waits for all of the builds (about 70 minutes), reports
their results, and checks that every binary is staged.

Usage:

  bazel run //tools/release_engineering:stage_release -- --version 1.2.0
  bazel run //tools/release_engineering:stage_release -- --version 1.2.0 \
      --execute=1.2.0 --wait

Use --jobs=<job>[,<job>...] to act on only some of the staging jobs (e.g.,
to re-run one that failed). With --jobs, binaries already staged by the
other jobs are reported but do not block.

Starting jobs requires a Jenkins API token (Jenkins: your user -> Security
-> Add new token) saved as one line "<user>:<token>" in
~/.config/drake_jenkins_api_token.txt (chmod 600). The token is never
printed.
"""

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request

from tools.release_engineering import release_info, release_staging

_TOKEN_FILE = "~/.config/drake_jenkins_api_token.txt"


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


def _view_jobs(jenkins, view):
    data = jenkins.get_json(
        f"view/{urllib.parse.quote(view)}/api/json?tree=jobs[name,color]"
    )
    return {x["name"]: x["color"] for x in data["jobs"]}


def _staged(bare):
    return [
        x
        for x in release_info.binary_filenames(bare)
        if _url_exists(f"{release_info.STAGING_BASE_URL}/{x}")
    ]


def main():
    # Print each line as it happens, even when the output is redirected.
    sys.stdout.reconfigure(line_buffering=True)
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
    parser.add_argument(
        "--execute",
        metavar="VERSION",
        help="Actually start the staging builds; must repeat --version",
    )
    parser.add_argument(
        "--wait",
        action="store_true",
        help="With --execute, wait for the builds and check the results",
    )
    parser.add_argument(
        "--jobs",
        help="Comma-separated subset of the staging jobs (default: all)",
    )
    args = parser.parse_args()

    try:
        version, bare = release_info.parse_version(args.version)
    except release_info.VersionError as e:
        parser.error(str(e))
    if args.execute is not None:
        try:
            confirmed = release_info.parse_version(args.execute)
        except release_info.VersionError as e:
            parser.error(f"--execute: {e}")
        if confirmed != (version, bare):
            parser.error("--execute must repeat the same version as --version")
    if args.wait and args.execute is None:
        parser.error("--wait requires --execute")
    jobs = release_info.STAGING_JOBS
    if args.jobs:
        jobs = [x.strip() for x in args.jobs.split(",") if x.strip()]
        unknown = sorted(set(jobs) - set(release_info.STAGING_JOBS))
        if unknown:
            parser.error(f"Unknown staging jobs: {unknown}")
    subset = sorted(jobs) != sorted(release_info.STAGING_JOBS)

    problems = []
    anonymous = release_staging.Jenkins(release_info.JENKINS_URL)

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
        view_jobs = _view_jobs(anonymous, view)
        running = sorted(
            k for k, v in view_jobs.items() if v.endswith("_anime")
        )
        failing = sorted(
            k
            for k, v in view_jobs.items()
            if v.split("_")[0] not in ("blue", "notbuilt", "disabled")
        )
        print(
            f"{view}: {len(view_jobs)} jobs, {len(running)} running, "
            f"{len(failing)} not green"
        )
        for k in failing:
            print(f"    not green: {k} ({view_jobs[k]})")
        if view == "Nightly Production" and running:
            problems.append(
                "Nightly Production is still running; wait for it to finish."
            )
        if failing:
            problems.append(
                f"{view} is not clean; per the playbook, try again tomorrow."
            )
    staging = _view_jobs(anonymous, "Staging")
    if sorted(staging) != sorted(release_info.STAGING_JOBS):
        problems.append(
            "The Staging view's jobs differ from release_info.STAGING_JOBS: "
            f"view-only {sorted(set(staging) - set(release_info.STAGING_JOBS))}"
            f", expected-only "
            f"{sorted(set(release_info.STAGING_JOBS) - set(staging))}"
        )
    building = sorted(
        k for k, v in staging.items() if v.endswith("_anime") and k in jobs
    )
    if building:
        problems.append(f"Staging jobs already running: {building}")

    # Already staged?
    staged = _staged(bare)
    if staged:
        message = (
            f"{len(staged)} binaries for {version} are already staged; "
            "re-staging the same version can be served stale by the CDN "
            "for up to 24 hours."
        )
        if subset:
            print(f"Note: {message} (Not blocking, since --jobs was given.)")
        else:
            problems.append(message)

    # Token (never print its contents).
    credentials = release_staging.read_credentials(
        os.path.expanduser(_TOKEN_FILE)
    )
    if credentials is None:
        problems.append(
            f"No usable Jenkins API token (one line '<user>:<token>') at "
            f"{_TOKEN_FILE}."
        )

    # The plan.
    print()
    print(
        "Plan: start these staging builds with "
        f"sha1={sha} release_version={bare}:"
    )
    for job in jobs:
        print(f"  {release_info.JENKINS_URL}/job/{job}/")
    print()
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print(f"  - {p}")
        if args.execute is not None:
            print("Not starting anything.")
        sys.exit(1)
    print("No problems found.")
    if args.execute is None:
        print(
            f"To start the builds, re-run with --execute={bare} (and --wait "
            "to wait for them)."
        )
        return

    # Execute.
    print()
    print("Starting the staging builds:")
    jenkins = release_staging.Jenkins(
        release_info.JENKINS_URL, credentials=credentials
    )
    try:
        builds = release_staging.launch(jenkins, jobs, sha, bare)
    except release_staging.LaunchError as e:
        print(f"ERROR: {e}")
        sys.exit(1)
    for job, number in builds:
        print(
            "  "
            + release_staging.build_url(release_info.JENKINS_URL, job, number)
        )
    if not args.wait:
        print("The builds take about 70 minutes. Afterwards, run:")
        print(
            "  bazel run "
            "//tools/release_engineering:download_release_candidate "
            f"-- --version {version} --check_only"
        )
        return

    print()
    print("Waiting for the builds (about 70 minutes):")
    results = release_staging.wait_all(jenkins, builds)
    failed = []
    for (job, number), result in sorted(results.items()):
        if result == "SUCCESS":
            continue
        # A failed build may have been re-run meanwhile (with --jobs).
        rerun = release_staging.find_rerun(
            jenkins, job, number, {"sha1": sha, "release_version": bare}
        )
        if rerun is not None and rerun[2] == "SUCCESS":
            print(f"  {job} #{number}: superseded by #{rerun[0]}: SUCCESS")
            continue
        message = f"{job} #{number}: {result}"
        if rerun is not None and rerun[1]:
            message += f" (re-run #{rerun[0]} is still running)"
        failed.append(message)
    if failed:
        print("FAILED builds:")
        for x in failed:
            print(f"  - {x}")
        print("Re-run just those with --jobs=<job>[,<job>...].")
        sys.exit(1)
    print("All builds succeeded.")
    if subset:
        return
    missing = sorted(
        set(release_info.binary_filenames(bare)) - set(_staged(bare))
    )
    if missing:
        print(f"ERROR: builds succeeded, but these are not staged: {missing}")
        sys.exit(1)
    print("Every binary is staged. Next, download them with:")
    print(
        "  bazel run //tools/release_engineering:download_release_candidate "
        f"-- --version {version}"
    )


if __name__ == "__main__":
    main()
