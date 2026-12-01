load("//tools/workspace:github.bzl", "github_archive")

def gklib_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "KarypisLab/GKlib",
        upgrade_type = "commit",
        commit = "a4aeab508ee27ae102ce9b5fcc268615d07eb400",
        sha256 = "7297232906a9b1cf2c95e7fa6685f230e7ef4a0bce868e8e106f9dbd547838ae",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
