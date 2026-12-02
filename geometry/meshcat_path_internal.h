#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "drake/common/drake_copyable.h"

namespace drake {
namespace geometry {
namespace internal {

/* Drake allows "/" in element names, but meshcat treats "/" as a path
separator. %DrakeMeshcatPath creates a meshcat-safe path representation by
replacing "/" with kSlashReplacement. For example, the name "finger/left"
becomes "finger⌿left" in the path (and is displayed as such in meshcat.html).

Code that builds meshcat paths from Drake names should do so with this class
(rather than, e.g., `fmt::format("{}/{}", ...)`).

Empty segments are never stored. Meshcat treats a sequence of consecutive "/"
as a single "/" and ignores a trailing "/", so an empty segment would have no
effect on the path anyway. */
class DrakeMeshcatPath final {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(DrakeMeshcatPath);

  /* The character that replaces each "/" in a name when that name is used in
  a meshcat path segment: U+233F APL FUNCTIONAL SYMBOL SLASH BAR ("⌿"),
  encoded as UTF-8. This character suggests a slash without being mistaken for
  one.

  Users should avoid using "⌿" in element names. */
  static constexpr std::string_view kSlashReplacement = "\xE2\x8C\xBF";

  /* Constructs an empty, relative path. */
  DrakeMeshcatPath() = default;

  /* Constructs a path from a string that is *already* a meshcat path (e.g., the
  `prefix` parameter of a visualizer, or a path reported by the meshcat
  browser). Every "/" in `meshcat_path` is a separator; no replacement occurs.
  Empty segments (from repeated, leading, or trailing "/") are discarded.

  This function is the only way to create an _absolute_ path -- a path with a
  leading "/". */
  static DrakeMeshcatPath FromMeshcatPath(std::string_view meshcat_path);

  /* Constructs a relative path from a "::"-scoped name. Equivalent to
  `DrakeMeshcatPath().AppendScopedName(scoped_name)`. */
  static DrakeMeshcatPath FromScopedName(std::string_view scoped_name);

  /* Appends `name` as a single segment of this path, replacing each "/" in
  `name` with kSlashReplacement. For example, appending "a/b" to the path "x"
  produces "x/a⌿b". Appending an empty name has no effect. If `name` contains
  "::", it will be preserved as part of the resulting path segment (in contrast
  to AppendScopedName()).
  @returns `*this`, to allow chaining. */
  DrakeMeshcatPath& AppendName(std::string_view name);

  /* Appends a name scoped with "::" (e.g., the SceneGraph frame name
  "model::body/left") as a sequence of segments (e.g., "model" and
  "body⌿left"). The `scoped_name` is split on each "::" (found left to right),
  and each resulting piece is appended via AppendName().

  Note: the splitting is purely lexical, so "a:::b" becomes the segments "a" and
  ":b", and "::a::" becomes the single segment "a". If there are no instances
  of "::", it is equivalent to calling AppendName().
  @returns `*this`, to allow chaining. */
  DrakeMeshcatPath& AppendScopedName(std::string_view scoped_name);

  /* Returns the (non-empty) node names that make up this path, ordered from
  root-most to leaf-most. Any name that was appended has already had its "/"
  characters replaced. */
  const std::vector<std::string>& segments() const { return segments_; }

  /* Returns the string representation of this path, suitable for passing to
  Meshcat: the segments joined with "/", with a leading "/" iff the path is
  absolute. An empty relative path is "" and an empty absolute path is "/". */
  std::string ToString() const;

 private:
  std::vector<std::string> segments_;
  bool is_absolute_{false};
};

}  // namespace internal
}  // namespace geometry
}  // namespace drake
