#include "drake/geometry/meshcat_path_internal.h"

#include <string_view>

#include <gtest/gtest.h>

namespace drake {
namespace geometry {
namespace internal {
namespace {

GTEST_TEST(DrakeMeshcatPathTest, SlashReplacement) {
  // The replacement character is U+233F APL FUNCTIONAL SYMBOL SLASH BAR.
  EXPECT_EQ(DrakeMeshcatPath::kSlashReplacement, "⌿");
}

GTEST_TEST(DrakeMeshcatPathTest, Empty) {
  const DrakeMeshcatPath dut;
  EXPECT_EQ(dut.ToString(), "");
}

GTEST_TEST(DrakeMeshcatPathTest, FromMeshcatPath) {
  auto to_string = [](std::string_view meshcat_path) {
    return DrakeMeshcatPath::FromMeshcatPath(meshcat_path).ToString();
  };
  // No replacement occurs; every "/" is a separator.
  EXPECT_EQ(to_string("/drake/a/b"), "/drake/a/b");
  EXPECT_EQ(to_string("a/b"), "a/b");
  EXPECT_EQ(to_string("a"), "a");
  EXPECT_EQ(to_string("/a"), "/a");

  // Empty segments are discarded.
  EXPECT_EQ(to_string("//a///b//"), "/a/b");
  EXPECT_EQ(to_string("a//"), "a");
  EXPECT_EQ(to_string("//"), "/");
  EXPECT_EQ(to_string("/"), "/");
  EXPECT_EQ(to_string(""), "");

  // Previously replaced characters survive a round trip.
  EXPECT_EQ(to_string("x/a⌿b"), "x/a⌿b");
}

GTEST_TEST(DrakeMeshcatPathTest, AppendName) {
  auto to_string = [](std::string_view name) {
    return DrakeMeshcatPath().AppendName(name).ToString();
  };
  EXPECT_EQ(to_string("plain"), "plain");
  EXPECT_EQ(to_string("a/b"), "a⌿b");
  EXPECT_EQ(to_string("/"), "⌿");
  EXPECT_EQ(to_string("/a//b/"), "⌿a⌿⌿b⌿");
  // Nothing else is special.
  EXPECT_EQ(to_string(R"(a\b::c)"), R"(a\b::c)");
  // An empty name contributes nothing.
  EXPECT_EQ(to_string(""), "");
  EXPECT_EQ(DrakeMeshcatPath().AppendName("a").AppendName("").ToString(), "a");

  // The separator is only inserted between node names.
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath("/").AppendName("a").ToString(),
            "/a");
  EXPECT_EQ(DrakeMeshcatPath().AppendName("a").AppendName("b").ToString(),
            "a/b");
}

GTEST_TEST(DrakeMeshcatPathTest, FromScopedName) {
  auto to_string = [](std::string_view name) {
    return DrakeMeshcatPath::FromScopedName(name).ToString();
  };
  EXPECT_EQ(to_string("body"), "body");
  EXPECT_EQ(to_string("model::body"), "model/body");
  EXPECT_EQ(to_string("a::b::c"), "a/b/c");
  EXPECT_EQ(to_string("model::a/b"), "model/a⌿b");
  EXPECT_EQ(to_string("m/n::a/b"), "m⌿n/a⌿b");
  EXPECT_EQ(to_string("/::/"), "⌿/⌿");
  // Splitting is lexical, left to right; empty pieces are discarded.
  EXPECT_EQ(to_string("a:::b"), "a/:b");
  EXPECT_EQ(to_string("::a::::b::"), "a/b");
  EXPECT_EQ(to_string("::"), "");
  EXPECT_EQ(to_string("::prefixed"), "prefixed");
  EXPECT_EQ(to_string("suffixed::"), "suffixed");
  EXPECT_EQ(to_string("final_trio:::"), "final_trio/:");
  // A single ":" and a "\\" are not special.
  EXPECT_EQ(to_string("single:colon"), "single:colon");
  EXPECT_EQ(to_string(R"(back\slash)"), R"(back\slash)");
}

GTEST_TEST(DrakeMeshcatPathTest, Append) {
  DrakeMeshcatPath dut = DrakeMeshcatPath::FromMeshcatPath("/drake/prefix");
  // Appending returns *this for chaining.
  DrakeMeshcatPath& result =
      dut.AppendScopedName("model::finger/left").AppendName("geo/0");
  EXPECT_EQ(&result, &dut);
  EXPECT_EQ(dut.ToString(), "/drake/prefix/model/finger⌿left/geo⌿0");

  // A meshcat path parsed from a DrakeMeshcatPath's string is unchanged;
  // previously replaced "/" survive the round trip.
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath(dut.ToString()).ToString(),
            dut.ToString());
}

}  // namespace
}  // namespace internal
}  // namespace geometry
}  // namespace drake
