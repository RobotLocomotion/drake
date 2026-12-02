#include "drake/geometry/meshcat_path_internal.h"

#include <string>
#include <string_view>
#include <vector>

#include <gtest/gtest.h>

namespace drake {
namespace geometry {
namespace internal {
namespace {

GTEST_TEST(DrakeMeshcatPathTest, SlashReplacement) {
  // The replacement character is U+233F APL FUNCTIONAL SYMBOL SLASH BAR.
  EXPECT_EQ(DrakeMeshcatPath::kSlashReplacement, "\u233F");
}

GTEST_TEST(DrakeMeshcatPathTest, Empty) {
  const DrakeMeshcatPath dut;
  EXPECT_TRUE(dut.segments().empty());
  EXPECT_EQ(dut.ToString(), "");
}

GTEST_TEST(DrakeMeshcatPathTest, FromMeshcatPath) {
  using V = std::vector<std::string>;
  // No replacement occurs; every "/" is a separator.
  const DrakeMeshcatPath abs = DrakeMeshcatPath::FromMeshcatPath("/drake/a/b");
  EXPECT_EQ(abs.segments(), V({"drake", "a", "b"}));
  EXPECT_EQ(abs.ToString(), "/drake/a/b");

  const DrakeMeshcatPath rel = DrakeMeshcatPath::FromMeshcatPath("a/b");
  EXPECT_EQ(rel.segments(), V({"a", "b"}));
  EXPECT_EQ(rel.ToString(), "a/b");

  // Empty segments are discarded.
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath("//a///b//").ToString(), "/a/b");
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath("a//").ToString(), "a");
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath("/").ToString(), "/");
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath("").ToString(), "");

  // Previously replaced characters survive a round trip.
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath("x/a\u233Fb").segments(),
            V({"x", "a\u233Fb"}));
}

GTEST_TEST(DrakeMeshcatPathTest, AppendName) {
  auto from_name = [](std::string_view name) {
    return DrakeMeshcatPath().AppendName(name);
  };
  using V = std::vector<std::string>;
  EXPECT_EQ(from_name("plain").segments(), V({"plain"}));
  EXPECT_EQ(from_name("a/b").segments(), V({"a\u233Fb"}));
  EXPECT_EQ(from_name("/").segments(), V({"\u233F"}));
  EXPECT_EQ(from_name("/a//b/").segments(), V({"\u233Fa\u233F\u233Fb\u233F"}));
  // Nothing else is special.
  EXPECT_EQ(from_name(R"(a\b::c)").segments(), V({R"(a\b::c)"}));
  // An empty name contributes nothing.
  EXPECT_TRUE(from_name("").segments().empty());
  EXPECT_EQ(from_name("a").ToString(), "a");
}

GTEST_TEST(DrakeMeshcatPathTest, FromScopedName) {
  auto to_string = [](std::string_view name) {
    return DrakeMeshcatPath::FromScopedName(name).ToString();
  };
  EXPECT_EQ(to_string("body"), "body");
  EXPECT_EQ(to_string("model::body"), "model/body");
  EXPECT_EQ(to_string("a::b::c"), "a/b/c");
  EXPECT_EQ(to_string("model::a/b"), "model/a\u233Fb");
  EXPECT_EQ(to_string("m/n::a/b"), "m\u233Fn/a\u233Fb");
  EXPECT_EQ(to_string("/::/"), "\u233F/\u233F");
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
  EXPECT_EQ(dut.ToString(), "/drake/prefix/model/finger\u233Fleft/geo\u233F0");

  // A meshcat path parsed from a DrakeMeshcatPath's string has the same
  // segments; previously replaced "/" survive the round trip.
  EXPECT_EQ(DrakeMeshcatPath::FromMeshcatPath(dut.ToString()).segments(),
            dut.segments());
}

}  // namespace
}  // namespace internal
}  // namespace geometry
}  // namespace drake
