load("//tools/workspace:github.bzl", "github_archive")

def drake_models_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "RobotLocomotion/models",
        upgrade_type = "commit",
        commit = "da07bdf71c42d8b37055de871fe83811c4d9a42d",
        sha256 = "3546a322623b037e45fc17f74d6ddd8e1804240a2b42512e5842069410007f0c",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
