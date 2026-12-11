"""Verifies that a published Drake release is complete everywhere users get
it from. Read-only; needs no credentials.

Checks:
- GitHub: the release exists, is published (not a draft), and has exactly
  the expected attachments.
- S3 mirror: each attachment is at drake-packages/drake/release/.
- PyPI: the version exists, with each expected wheel.
- apt: each published distro/architecture lists the version. The apt
  repository is updated after the release by the "Post-Release Actions"
  issue, so a missing apt version is reported as pending, not as a problem,
  unless --require_apt is given.

Usage:

  bazel run //tools/release_engineering:verify_release -- --version 1.2.0
"""

import argparse
import json
import re
import sys
import urllib.error
import urllib.request

from tools.release_engineering import release_info

_GITHUB_API = "https://api.github.com/repos/RobotLocomotion/drake"
_S3_RELEASE = "https://drake-packages.csail.mit.edu/drake/release"
_APT = "https://drake-apt.csail.mit.edu"
_APT_DISTROS = ("noble", "resolute")


def _fetch(url):
    """Returns (status, body_text)."""
    request = urllib.request.Request(
        url, headers={"User-Agent": "drake-verify-release"}
    )
    try:
        with urllib.request.urlopen(request, timeout=30) as f:
            return f.status, f.read().decode("utf-8", errors="replace")
    except urllib.error.HTTPError as e:
        return e.code, ""


def _head_ok(url):
    request = urllib.request.Request(url, method="HEAD")
    try:
        with urllib.request.urlopen(request, timeout=30) as f:
            return f.status == 200
    except urllib.error.HTTPError:
        return False


def main():
    parser = argparse.ArgumentParser(
        prog="verify_release",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument("--version", required=True, help="M.m.p ('v' ok)")
    parser.add_argument(
        "--require_apt",
        action="store_true",
        help="Report a missing apt version as a problem (use once the "
        "Post-Release Actions issue is done)",
    )
    args = parser.parse_args()
    try:
        version, bare = release_info.parse_version(args.version)
    except release_info.VersionError as e:
        parser.error(str(e))
    expected = release_info.release_upload_filenames(bare)
    problems = []
    pending = []

    # GitHub.
    status, body = _fetch(f"{_GITHUB_API}/releases/tags/{version}")
    if status != 200:
        problems.append(f"GitHub: no published release {version} ({status})")
        assets = []
    else:
        release = json.loads(body)
        if release.get("draft"):
            problems.append("GitHub: the release is still a draft")
        assets = sorted(x["name"] for x in release.get("assets", []))
        missing = sorted(set(expected) - set(assets))
        extra = sorted(set(assets) - set(expected))
        print(f"GitHub: {len(assets)} attachments (expect {len(expected)})")
        if missing:
            problems.append(f"GitHub: missing attachments {missing}")
        if extra:
            problems.append(f"GitHub: unexpected attachments {extra}")

    # S3 mirror.
    absent = [x for x in expected if not _head_ok(f"{_S3_RELEASE}/{x}")]
    print(f"S3 mirror: {len(expected) - len(absent)}/{len(expected)} present")
    if absent:
        problems.append(
            f"S3 mirror: {len(absent)} missing (run the Mirror to S3 job?): "
            f"{absent[:4]}{' ...' if len(absent) > 4 else ''}"
        )

    # PyPI.
    status, body = _fetch(f"https://pypi.org/pypi/drake/{bare}/json")
    wheels = [x for x in expected if x.endswith(".whl")]
    if status != 200:
        problems.append(f"PyPI: drake {bare} not found ({status})")
    else:
        files = {x["filename"] for x in json.loads(body).get("urls", [])}
        missing = sorted(set(wheels) - files)
        print(f"PyPI: {len(files)} files for {bare}")
        if missing:
            problems.append(f"PyPI: missing wheels {missing}")

    # apt.
    for distro in _APT_DISTROS:
        status, release_text = _fetch(f"{_APT}/{distro}/dists/{distro}/Release")
        if status != 200:
            print(f"apt {distro}: no repository ({status}); skipped")
            continue
        match = re.search(r"^Architectures: (.*)$", release_text, re.MULTILINE)
        arches = match.group(1).split() if match else []
        for arch in arches:
            status, packages = _fetch(
                f"{_APT}/{distro}/dists/{distro}/main/binary-{arch}/Packages"
            )
            ok = f"Version: {bare}-1" in packages
            print(f"apt {distro}/{arch}: {'ok' if ok else 'MISSING'}")
            if not ok:
                message = f"apt {distro}/{arch}: {bare}-1 not listed"
                (problems if args.require_apt else pending).append(message)

    print()
    if pending:
        print("PENDING (done by the Post-Release Actions issue):")
        for p in pending:
            print(f"  - {p}")
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print(f"  - {p}")
        sys.exit(1)
    if pending:
        print(f"{version} is otherwise complete everywhere checked.")
        return
    print(f"{version} is complete everywhere checked.")


if __name__ == "__main__":
    main()
