load("//tools/workspace:github.bzl", "github_archive")

def drake_models_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "RobotLocomotion/models",
        upgrade_type = "commit",
        commit = "a7ba22fa4f5488b494727e7a015acefd84befa9f",
        sha256 = "ee41750598eb5540ac6560846f35bc0131875440199623915c460150fcd7a782",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
