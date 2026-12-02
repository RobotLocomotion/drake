load("//tools/workspace:github.bzl", "github_archive")

def drake_models_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "RobotLocomotion/models",
        upgrade_type = "commit",
        commit = "a81a3ea3d1c0ba9f8812c88a325de27e120b91c6",
        sha256 = "b4171ade57eed07f0d946ac15b235a6c08c5bafdbc70cec7e5dcd2b5b4aae76d",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
