#include "drake/geometry/meshcat_path_internal.h"

namespace drake {
namespace geometry {
namespace internal {

DrakeMeshcatPath DrakeMeshcatPath::FromMeshcatPath(
    std::string_view meshcat_path) {
  DrakeMeshcatPath result;
  if (meshcat_path.starts_with('/')) {
    result.path_ = "/";
  }
  size_t start = 0;
  while (start < meshcat_path.size()) {
    size_t end = meshcat_path.find('/', start);
    if (end == std::string_view::npos) end = meshcat_path.size();
    // The piece contains no "/", so AppendName() performs no replacement; it
    // simply skips empty pieces and inserts the separator.
    result.AppendName(meshcat_path.substr(start, end - start));
    start = end + 1;
  }
  return result;
}

DrakeMeshcatPath DrakeMeshcatPath::FromScopedName(
    std::string_view scoped_name) {
  DrakeMeshcatPath result;
  result.AppendScopedName(scoped_name);
  return result;
}

DrakeMeshcatPath& DrakeMeshcatPath::AppendName(std::string_view name) {
  if (name.empty()) return *this;
  if (!path_.empty() && path_ != "/") {
    path_.push_back('/');
  }
  for (const char c : name) {
    if (c == '/') {
      path_.append(kSlashReplacement);
    } else {
      path_.push_back(c);
    }
  }
  return *this;
}

DrakeMeshcatPath& DrakeMeshcatPath::AppendScopedName(
    std::string_view scoped_name) {
  size_t start = 0;
  while (true) {
    const size_t end = scoped_name.find("::", start);
    if (end == std::string_view::npos) {
      AppendName(scoped_name.substr(start));
      return *this;
    }
    AppendName(scoped_name.substr(start, end - start));
    start = end + 2;
  }
}

}  // namespace internal
}  // namespace geometry
}  // namespace drake
