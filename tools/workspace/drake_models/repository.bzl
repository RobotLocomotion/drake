load("//tools/workspace:github.bzl", "github_archive")

def drake_models_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "RobotLocomotion/models",
        upgrade_type = "commit",
        # TEMPORARY: head of RobotLocomotion/models PR 130.
        commit = "aed1ff110a7f14451f9d6927fc55457dc857940c",
        sha256 = "873b1f392f814bd46d2cb63bdb81c16b056260a2c230bc013382bbf8bd24be14",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
