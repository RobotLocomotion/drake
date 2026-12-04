load("//tools/workspace:github.bzl", "github_archive")

def dm_control_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "deepmind/dm_control",
        upgrade_type = "release",
        commit = "1.0.52",
        sha256 = "a21da410236f17d44d836d11a8ca3904cf43c4fe77c05afa4698483b89c9cda4",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
