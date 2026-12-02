load("@drake//tools/workspace:github.bzl", "github_archive")

def tinygltf_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "syoyo/tinygltf",
        upgrade_type = "release",
        commit = "v3.1.0",
        sha256 = "6e3043d1353d31daa4a06b17606bc9f4c46bf8f047bddffe1a63a6a79446182e",  # noqa
        build_file = ":package.BUILD.bazel",
        patches = [
            ":patches/never_destroyed.patch",
            ":patches/require_position_bounds.patch",
        ],
        mirrors = mirrors,
    )
