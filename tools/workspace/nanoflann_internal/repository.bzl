load("//tools/workspace:github.bzl", "github_archive")

def nanoflann_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "jlblancoc/nanoflann",
        upgrade_type = "release",
        commit = "2.0.2",
        sha256 = "b1e7c95852576742ba9fd83392f19c1ba25e7ad13252f66b18c294e183feaf1a",  # noqa
        build_file = ":package.BUILD.bazel",
        patches = [
            ":patches/namespace.patch",
        ],
        mirrors = mirrors,
    )
