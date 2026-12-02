load("//tools/workspace:github.bzl", "github_archive")

def daqp_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "darnstrom/daqp",
        upgrade_type = "tag",
        commit = "v0.11.2",
        sha256 = "844ec9d86853253104bf853ff03bdfea189a4c85696c9774aa4b3cf680215de4",  # noqa
        build_file = ":package.BUILD.bazel",
        patches = [
            ":patches/calloc.patch",
        ],
        mirrors = mirrors,
    )
