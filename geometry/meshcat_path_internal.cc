#include "drake/geometry/meshcat_path_internal.h"

#include <utility>

#include <fmt/format.h>
#include <fmt/ranges.h>

namespace drake {
namespace geometry {
namespace internal {

DrakeMeshcatPath DrakeMeshcatPath::FromMeshcatPath(
    std::string_view meshcat_path) {
  DrakeMeshcatPath result;
  result.is_absolute_ = meshcat_path.starts_with('/');
  size_t start = 0;
  while (start <= meshcat_path.size()) {
    size_t end = meshcat_path.find('/', start);
    if (end == std::string_view::npos) end = meshcat_path.size();
    if (end > start) {
      result.segments_.emplace_back(meshcat_path.substr(start, end - start));
    }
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
  std::string segment;
  segment.reserve(name.size());
  for (const char c : name) {
    if (c == '/') {
      segment.append(kSlashReplacement);
    } else {
      segment.push_back(c);
    }
  }
  segments_.push_back(std::move(segment));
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

std::string DrakeMeshcatPath::ToString() const {
  return fmt::format("{}{}", is_absolute_ ? "/" : "",
                     fmt::join(segments_, "/"));
}

}  // namespace internal
}  // namespace geometry
}  // namespace drake
