#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "drake/common/drake_copyable.h"
#include "drake/common/memory_file.h"
#include "drake/geometry/geometry_ids.h"
#include "drake/geometry/meshcat_file_storage_internal.h"
#include "drake/geometry/scene_graph_inspector.h"

namespace drake {
namespace geometry {
namespace internal {

/* Returns the static content for the given URL, or nullopt when the URL is
invalid. The valid static resource URLs are:
- `/favicon.ico`
- `/meshcat.html`
- `/meshcat.js` */
std::optional<std::string_view> GetMeshcatStaticResource(
    std::string_view url_path);

/* UuidGenerator generates random UUIDs:
https://en.wikipedia.org/wiki/Universally_unique_identifier#Version_4_(random)

This object is stateful so that each UUID will be distinct; the intended use is
to create one long-lived instance that services all requests for the lifetime of
the process.

Note that the UUIDs are *deterministically* random -- the i'th random UUID will
be the same from one run to the next. There is no re-seeding. */
class UuidGenerator final {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(UuidGenerator);

  UuidGenerator();
  ~UuidGenerator();

  /* Returns a newly-generated random UUID. */
  std::string GenerateRandom();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/* Rewrites a glTF file in memory so that all of its URIs refer to assets in
FileStorage, instead of their original location.

When a glTF file has bundled assets (i.e., data URIs) this decodes and unbundles
them. Meshcat is MUCH slower at loading bundled assets compared to unbundled.

When a glTF file has relative path URIs (i.e., unbundled files on disk), this
loads the files into FileStorage so that we can serve them later, even if the
original file has disappeared in the meantime.

@param[in] mesh_source The MeshSource for the given glTF, used to resolve file
  URIs used in the `gltf_contents`. The actual contents of
  `source.in_memory().mesh_file` will _not_ be used; `gltf_contents` takes
  precedence, but is expected to be a copy of the source's glTF file contents.

@param[in,out] gltf_contents The glTF data named in `mesh_source`. It will be
  edited in place to replace the URIs. (We assume that the caller has created
  this as a unique, editable copy of the glTF data, whether from on-disk or
  in-memory, so here we can just operate on that string as an [in,out]
  parameter.)

@param[in,out] storage The database where assets should be stored.

@returns The handles for all assets cited by `gltf_contents`. */
[[nodiscard]] std::vector<std::shared_ptr<const MemoryFile>> UnbundleGltfAssets(
    const MeshSource& mesh_source, std::string* gltf_contents,
    FileStorage* storage);

/* The character that replaces each "/" in a name when that name is used as
(part of) a meshcat path: U+233F APL FUNCTIONAL SYMBOL SLASH BAR ("⌿"), encoded
as UTF-8. Meshcat always interprets "/" as a path separator, so a "/" in, e.g.,
a body name would otherwise nest that body inside of a spurious parent element
(#25303). This character suggests a slash without being mistaken for one.

We assume that names never contain this character, which makes the replacement
invertible. Names that *do* contain it lead to unpredictable results.

N.B. If this changes, make sure to update _MESHCAT_SLASH_REPLACEMENT in
_meldis.py to match. */
inline constexpr std::string_view kMeshcatSlashReplacement = "\xE2\x8C\xBF";

/* Converts `name` so that it can be used as a single segment of a meshcat path:
each "/" is replaced with kMeshcatSlashReplacement. For example, the name "a/b"
becomes the segment "a⌿b", which meshcat treats as a single element of the
scene tree (and not "b" nested inside of "a"). */
std::string NameToMeshcatPathSegment(std::string_view name);

/* Converts a SceneGraph name, scoped with "::" (e.g., "model::body/left"), into
a relative meshcat path (e.g., "model/body⌿left"). Each "/" in the name is
replaced (see NameToMeshcatPathSegment()) and then each "::" becomes "/".

Note: This replaces all "::" pairs (found left to right), even if there are
multiple instances in sequence, or it is at the beginning or end of a
sequence. */
std::string ScopedNameToMeshcatPath(std::string_view scoped_name);

/* Converts a geometry name into a meshcat path using ScopedNameToMeshcatPath().
So, a geometry named `my_scope::Mesh` becomes my_scope/Mesh.

Note: This replaces all "::" pairs, even if there are multiple instances in
sequence, or it is at the beginning or end of a sequence.

We may produce strings of the form: "a//b", "/a", or "b/". We assume these are
not problematic for the following reasons:

  - "a//b" - meshcat treats multiple '/' in a row as a single '/'.
  - "b/" - meshcat elides trailing '/'.
  - "/a" - although this may *look* like an absolute path, our basic assumption
           is that the transformed geometry name will be concatenated to a
           longer path (so it will never accidentally be used in a way that
           would be interpreted as an absolute path).

(Examples of the slash elision can be seen in meshcat_manual_test.cc -- the
sphere and cylinder shapes.) */
template <typename T>
std::string TransformGeometryName(GeometryId geom_id,
                                  const SceneGraphInspector<T>& inspector);

}  // namespace internal
}  // namespace geometry
}  // namespace drake
