load("//tools/workspace:github.bzl", "github_archive")

def scipsdp_internal_repository(
        name,
        mirrors = None):
    github_archive(
        name = name,
        repository = "scipopt/SCIP-SDP",
        # The latest tagged release predates support for SCIP 10.
        upgrade_type = "commit",
        commit = "6dc76a717281e04a499ca61bd8a3428e3e946e7f",
        sha256 = "e4fff0663f80038059939d0ecce90b667b1e4683cab82139f740dea166133cdf",  # noqa
        build_file = ":package.BUILD.bazel",
        mirrors = mirrors,
    )
