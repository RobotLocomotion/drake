import unittest

from tools.release_engineering import relnotes_text as mut

SHA = "0" * 40


def _notes(
    announcements="* None",
    systems_features="* None",
    systems_fixes="* None",
    deps="* None",
    links="",
    record="",
):
    return f"""\
---
title: Drake v1.1.0
date: 2099-12-31
released: YYYY-MM-DD
---

# Announcements

<!-- <relnotes for announcements go here> -->

{announcements}

# Changes since v1.0.0

## Dynamical Systems

<!-- <relnotes for systems go here> -->


New features

{systems_features}

Fixes

{systems_fixes}

## Build dependencies

<!-- <relnotes for workspace go here> -->

{deps}

# Notes


Thanks.

<!-- <begin issue links> -->
{links}<!-- <end issue links> -->

<!--
  Current oldest_commit {SHA} (exclusive).
  Current newest_commit {SHA} (inclusive).
{record}-->
"""


def _link(n):
    return f"[_#{n}]: https://github.com/RobotLocomotion/drake/pull/{n}\n"


class TestDependencies(unittest.TestCase):
    def test_normalize_version(self):
        self.assertEqual(mut.normalize_version("v9.3.3"), "9.3.3")
        self.assertEqual(mut.normalize_version("vtk"), "vtk")
        self.assertEqual(mut.normalize_version("latest"), "latest commit")
        self.assertEqual(mut.normalize_version("1.2.3."), "1.2.3")

    def test_classify(self):
        c = mut.classify_dependency_commit
        self.assertEqual(
            c("Update dependency bazel to v9.3.3", []),
            ["Update dependency bazel to 9.3.3"],
        )
        self.assertEqual(
            c("[workspace] Update dependency daqp_internal to 0.11.2", []),
            ["Update dependency daqp_internal to 0.11.2"],
        )
        self.assertEqual(
            c(
                "[workspace] Update dependency drake_models to latest commit",
                [],
            ),
            ["Update dependency drake_models to latest commit"],
        )
        self.assertEqual(
            c("[setup] Upgrade Python venv to latest", []),
            ["Update Python venv to latest"],
        )
        self.assertEqual(
            c("[workspace] Update crate_universe to latest", []),
            ["Update crate_universe to latest"],
        )
        self.assertEqual(
            c("[workspace] Use libpng from BCR", []),
            ["Use libpng from Bazel Central Registry"],
        )
        self.assertEqual(
            c("[workspace] Depend on libtiff from BCR", []),
            ["Use libtiff from Bazel Central Registry"],
        )
        # Abbreviated names are expanded from the files changed.
        cru = "common_robotics_utilities_internal"
        vgt = "voxelized_geometry_tools_internal"
        self.assertEqual(
            c(
                "Update CRU and VGT to latest, plus consuming API updates",
                [
                    f"tools/workspace/{cru}/repository.bzl",
                    f"tools/workspace/{vgt}/repository.bzl",
                    "planning/experimental/voxel_self_filter_internal.h",
                ],
            ),
            [
                f"Update dependency {cru} to latest commit",
                f"Update dependency {vgt} to latest commit",
            ],
        )
        # Not dependency updates.
        self.assertIsNone(c("[multibody] Add ManipulabilityCost", []))
        self.assertIsNone(c("[doc] Update the README to latest style", []))

    def test_code_files_changed(self):
        public, internal = mut.code_files_changed_by_dependency(
            [
                "tools/workspace/foo/repository.bzl",
                "MODULE.bazel",
                "planning/experimental/voxel_self_filter_internal.h",
                "planning/foo.cc",
                "planning/foo.h",
                "planning/BUILD.bazel",
                "planning/internal/bar.h",
                "bindings/pydrake/planning/planning_py.cc",
                "bindings/pydrake/planning/test/foo_test.py",
            ]
        )
        self.assertEqual(
            public,
            ["planning/foo.h", "bindings/pydrake/planning/planning_py.cc"],
        )
        self.assertEqual(
            internal,
            [
                "planning/experimental/voxel_self_filter_internal.h",
                "planning/foo.cc",
                "planning/BUILD.bazel",
                "planning/internal/bar.h",
                "bindings/pydrake/planning/test/foo_test.py",
            ],
        )

    def test_tidy_merges_sorts_and_moves(self):
        text = _notes(
            systems_fixes=(
                "* Update dependency zlib to 1.3 ([#3][_#3])\n"
                "* [fix] TBD Something else ([#9][_#9])"
            ),
            deps=(
                "* Update dependency rules_cc to 0.2.28 ([#1][_#1])\n"
                "* Update dependency rules_cc to 0.2.29 ([#2][_#2])\n"
                "* Use libpng from Bazel Central Registry ([#5][_#5])\n"
                "* Update dependency Abc to latest commit ([#4][_#4])\n"
                "* Update Python venv to latest ([#6][_#6])\n"
                "* None"
            ),
        )
        tidy = mut.tidy_dependencies(text)
        start = tidy.index("<!-- <relnotes for workspace go here> -->")
        section = tidy[start : tidy.index("# Notes")]
        bullets = [x for x in section.splitlines() if x.startswith("* ")]
        self.assertEqual(
            bullets,
            [
                "* Update Python venv to latest ([#6][_#6])",
                "* Use libpng from Bazel Central Registry ([#5][_#5])",
                "* Update dependency Abc to latest commit ([#4][_#4])",
                "* Update dependency rules_cc to 0.2.29 ([#1][_#1], [#2][_#2])",
                "* Update dependency zlib to 1.3 ([#3][_#3])",
            ],
        )
        # The unpolished bullet stays where it was.
        self.assertIn("* [fix] TBD Something else", tidy[:start])
        self.assertNotIn("zlib", tidy[:start])
        # Idempotent.
        self.assertEqual(mut.tidy_dependencies(tidy), tidy)

    def test_tidy_newest_pr_version_wins(self):
        text = _notes(
            deps=(
                "* Update dependency foo to 2.0 ([#20][_#20])\n"
                "* Update dependency foo to 1.0 ([#10][_#10])"
            )
        )
        self.assertIn(
            "* Update dependency foo to 2.0 ([#10][_#10], [#20][_#20])",
            mut.tidy_dependencies(text),
        )


class TestInsertBullet(unittest.TestCase):
    def _insert(self, text, *args):
        lines = text.splitlines(keepends=True)
        mut.insert_bullet(lines, *args)
        return "".join(lines)

    def _section(self, text, heading, next_heading):
        return text[text.index(heading) : text.index(next_heading)]

    def test_into_labeled_subsection(self):
        out = self._insert(_notes(), "systems", "* Feat", "New features")
        out = self._insert(out, "systems", "* Fix1", "Fixes")
        out = self._insert(out, "systems", "* Fix2", "Fixes")
        sec = self._section(out, "## Dynamical Systems", "## Build")
        self.assertIn("New features\n\n* Feat\n", sec)
        # Newest insert goes on top; the placeholder was replaced.
        self.assertIn("Fixes\n\n* Fix2\n* Fix1\n", sec)
        self.assertNotIn("* None", sec)

    def test_unlabeled_goes_below_marker(self):
        out = self._insert(_notes(), "systems", "* [check label] X")
        sec = self._section(out, "## Dynamical Systems", "## Build")
        self.assertIn(
            "<!-- <relnotes for systems go here> -->\n\n* [check label] X\n",
            sec,
        )
        # The subsections' placeholders are untouched.
        self.assertEqual(sec.count("* None"), 2)

    def test_plain_section_placeholder_replaced(self):
        out = self._insert(_notes(), "announcements", "* News")
        sec = self._section(out, "# Announcements", "# Changes")
        self.assertIn("* News\n", sec)
        self.assertNotIn("* None", sec)
        out = self._insert(out, "announcements", "* More")
        sec = self._section(out, "# Announcements", "# Changes")
        self.assertIn("* More\n* News\n", sec)

    def test_missing_subsection_falls_back_to_marker(self):
        out = self._insert(_notes(), "announcements", "* News", "Fixes")
        sec = self._section(out, "# Announcements", "# Changes")
        self.assertIn("* News\n", sec)


class TestRecord(unittest.TestCase):
    def test_round_trip(self):
        text = _notes()
        self.assertIsNone(mut.parse_emitted(text))
        emitted = {str(n): 1 for n in range(10000, 10030)}
        emitted["10005"] = 3
        emitted["deadbeef"] = 1
        out = mut.write_emitted(text, emitted)
        for line in out.splitlines():
            self.assertLessEqual(len(line), 79)
        self.assertEqual(mut.parse_emitted(out), emitted)
        # Rewriting replaces (doesn't duplicate) the record.
        out2 = mut.write_emitted(out, {"1": 2})
        self.assertEqual(mut.parse_emitted(out2), {"1": 2})


class TestCodeChangeHelpers(unittest.TestCase):
    def test_deprecation_markers(self):
        diff = (
            "+++ b/foo.h\n"
            '+  DRAKE_DEPRECATED("2027-03-01", "Use Bar.")\n'
            "-# Remove on 2026-12-01 along with deprecation.\n"
            "+  int x;\n"
            '+    deprecation = "DRAKE DEPRECATED: flag",\n'
        )
        added, removed = mut.deprecation_markers(diff)
        self.assertEqual(len(added), 2)
        self.assertEqual(len(removed), 1)
