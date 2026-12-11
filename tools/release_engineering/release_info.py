"""Shared facts about Drake release artifacts and the release CI jobs.

This is the single source of truth for which binaries a release has, so that
download_release_candidate, stage_release, and verify_release agree. When the
set of platforms changes, update this file (and the release playbook's
description of the uploads).
"""

import re

STAGING_BASE_URL = "https://drake-packages.csail.mit.edu/drake/staging"

JENKINS_URL = "https://drake-jenkins.csail.mit.edu"

# The Jenkins jobs that build the release binaries, in playbook order. Each
# takes the parameters `sha1` (a full git sha) and `release_version` (M.m.p,
# with NO leading "v").
STAGING_JOBS = [
    "linux-noble-unprovisioned-gcc-wheel-staging-release",
    "linux-arm64-noble-unprovisioned-gcc-wheel-staging-release",
    "mac-tahoe-clang-wheel-staging-release",
    "linux-noble-unprovisioned-gcc-cmake-staging-packaging",
    "linux-arm64-noble-unprovisioned-gcc-cmake-staging-packaging",
    "linux-resolute-unprovisioned-gcc-cmake-staging-packaging",
    "linux-amd64v1-resolute-unprovisioned-gcc-cmake-staging-packaging",
    "linux-arm64-resolute-unprovisioned-gcc-cmake-staging-packaging",
    "mac-tahoe-clang-cmake-staging-packaging",
]


# Other release jobs, which take no parameters ("Build now"): the docs
# build to run after the release notes are merged, and the mirroring of the
# published GitHub release's attachments to S3.
DOCUMENTATION_JOB = "linux-noble-unprovisioned-gcc-bazel-nightly-documentation"
MIRROR_TO_S3_JOB = "linux-noble-unprovisioned-gcc-bazel-continuous-mirror-to-s3"


class VersionError(ValueError):
    pass


def parse_version(version):
    """Accepts "1.2.3" or "v1.2.3" and returns ("v1.2.3", "1.2.3")."""
    bare = version.removeprefix("v")
    if not re.fullmatch(r"\d+\.\d+\.\d+", bare):
        raise VersionError(
            f"Bad version {version!r}; expected M.m.p (with or without 'v')"
        )
    return f"v{bare}", bare


def binary_filenames(version):
    """Returns the staged binary filenames (not including checksums) for the
    given version (with or without a leading "v")."""
    _, v = parse_version(version)
    return [
        # Wheel filenames.
        f"drake-{v}-cp312-abi3-manylinux_2_34_x86_64.whl",
        f"drake-{v}-cp312-abi3-manylinux_2_34_aarch64.whl",
        f"drake-{v}-cp312-abi3-macosx_26_0_arm64.whl",
        # Deb filenames.
        f"drake-dev_{v}-1_amd64-noble.deb",
        f"drake-dev_{v}-1_arm64-noble.deb",
        f"drake-dev_{v}-1_amd64-resolute.deb",
        f"drake-dev_{v}-1_amd64v3-resolute.deb",
        f"drake-dev_{v}-1_arm64-resolute.deb",
        # Tarball filenames.
        f"drake-{v}-noble.tar.gz",
        f"drake-{v}-noble-arm64.tar.gz",
        f"drake-{v}-resolute-amd64.tar.gz",
        f"drake-{v}-resolute-amd64v3.tar.gz",
        f"drake-{v}-resolute-arm64.tar.gz",
        f"drake-{v}-mac-arm64.tar.gz",
    ]


def source_filename(version):
    _, v = parse_version(version)
    return f"drake-{v}-src.tar.gz"


def release_upload_filenames(version):
    """Returns every file to attach to the GitHub release: each binary and
    the source archive, each with its .sha256 checksum."""
    names = binary_filenames(version) + [source_filename(version)]
    return sorted(names + [f"{x}.sha256" for x in names])
