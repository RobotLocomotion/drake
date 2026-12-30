load("//tools/workspace:github.bzl", "github_archive")

def scip_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "scipopt/scip",
        upgrade_type = "release",
        commit = "v10.1.1",
        sha256 = "e766826408f2a653b67943804914429c2ac883a68e1a014d6aef3bf755433599",  # noqa
        build_file = ":package.BUILD.bazel",
        # Ignore conditional feature settings when reading upstream versions.
        patch_cmds = [
            "grep '^set(SCIP_VERSION_' CMakeLists.txt > version.cmake",
        ],
        mirrors = mirrors,
    )
