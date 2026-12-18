"""Starts one of the release's Jenkins jobs that take no parameters:

  documentation   The docs build, run after the release notes PR merges
                  ("Cutting the release" step 6).
  mirror_to_s3    Mirrors the published GitHub release's attachments to S3
                  ("Cutting the release" step 8).

Without --execute it only checks (the job isn't already running; a Jenkins
API token is available) and prints what it would start. With
--execute=<job> (the job name, repeated as a deliberate confirmation) it
starts the job and prints the build URL; with --wait it then waits for the
build and reports its result.

Usage:

  bazel run //tools/release_engineering:run_release_job -- --job documentation
  bazel run //tools/release_engineering:run_release_job -- --job documentation \
      --execute=documentation --wait

Starting a job requires a Jenkins API token (Jenkins: your user -> Security
-> Add new token) saved as one line "<user>:<token>" in
~/.config/drake_jenkins_api_token.txt (chmod 600). The token is never
printed.
"""

import argparse
import os
import sys

from tools.release_engineering import release_info, release_staging

_TOKEN_FILE = "~/.config/drake_jenkins_api_token.txt"

_JOBS = {
    "documentation": release_info.DOCUMENTATION_JOB,
    "mirror_to_s3": release_info.MIRROR_TO_S3_JOB,
}


def main():
    # Print each line as it happens, even when the output is redirected.
    sys.stdout.reconfigure(line_buffering=True)
    parser = argparse.ArgumentParser(
        prog="run_release_job",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument("--job", required=True, choices=sorted(_JOBS))
    parser.add_argument(
        "--execute",
        metavar="JOB",
        help="Actually start the job; must repeat --job",
    )
    parser.add_argument(
        "--wait",
        action="store_true",
        help="With --execute, wait for the build and report its result",
    )
    args = parser.parse_args()
    if args.execute is not None and args.execute != args.job:
        parser.error("--execute must repeat the same name as --job")
    if args.wait and args.execute is None:
        parser.error("--wait requires --execute")

    job = _JOBS[args.job]
    url = f"{release_info.JENKINS_URL}/job/{job}/"
    problems = []
    anonymous = release_staging.Jenkins(release_info.JENKINS_URL)
    if anonymous.is_building(job):
        problems.append(f"{job} is already running; wait for it to finish.")
    credentials = release_staging.read_credentials(
        os.path.expanduser(_TOKEN_FILE)
    )
    if credentials is None:
        problems.append(
            f"No usable Jenkins API token (one line '<user>:<token>') at "
            f"{_TOKEN_FILE}."
        )

    print(f"Plan: start {url}")
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print(f"  - {p}")
        if args.execute is not None:
            print("Not starting anything.")
        sys.exit(1)
    if args.execute is None:
        print(
            f"No problems found. To start it, re-run with --execute={args.job}"
        )
        return

    jenkins = release_staging.Jenkins(
        release_info.JENKINS_URL, credentials=credentials
    )
    try:
        number = release_staging.launch_parameterless(jenkins, job)
    except release_staging.LaunchError as e:
        print(f"ERROR: {e}")
        sys.exit(1)
    build = release_staging.build_url(release_info.JENKINS_URL, job, number)
    print(f"Started {build}")
    if not args.wait:
        return
    results = release_staging.wait_all(jenkins, [(job, number)], poll_s=60)
    result = results[(job, number)]
    if result != "SUCCESS":
        print(f"FAILED: {job} #{number}: {result}")
        sys.exit(1)
    print(f"{job} #{number} succeeded.")


if __name__ == "__main__":
    main()
