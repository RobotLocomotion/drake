#include "drake/multibody/parsing/detail_path_utils.h"

#include <filesystem>
#include <optional>
#include <regex>
#include <string>
#include <vector>

#include <fmt/format.h>

#include "drake/common/drake_assert.h"
#include "drake/common/never_destroyed.h"

namespace drake {
namespace multibody {
namespace internal {

namespace fs = std::filesystem;

using drake::internal::DiagnosticPolicy;
using std::string;

namespace {

int HexDigitValue(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}

// Decodes each valid "%XX" in `path` to the byte it names. Keeps a '%' without
// two hex digits after it, and keeps "%00" because a filename cannot contain
// NUL.
std::string PercentDecode(const std::string& path) {
  std::string result;
  result.reserve(path.size());
  for (size_t i = 0; i < path.size(); ++i) {
    if (path[i] == '%' && i + 2 < path.size()) {
      const int high = HexDigitValue(path[i + 1]);
      const int low = HexDigitValue(path[i + 2]);
      if (high >= 0 && low >= 0 && (high != 0 || low != 0)) {
        result.push_back(static_cast<char>(high * 16 + low));
        i += 2;
        continue;
      }
    }
    result.push_back(path[i]);
  }
  return result;
}

}  // namespace

std::string ResolveUriResult::GetStringPathIfExists() const {
  return exists ? full_path.string() : std::string{};
}

ResolveUriResult ResolveUri(const DiagnosticPolicy& diagnostic,
                            const string& uri, const PackageMap& package_map,
                            const string& root_dir) {
  fs::path result;

  // Parse the given URI into pieces.
  static const never_destroyed<std::regex> uri_matcher{
      "^([a-z0-9+.-]+)://([^/]*)/+(.*)"};
  std::smatch match;
  if (std::regex_match(uri, match, uri_matcher.access())) {
    // The `uri` was actually a URI (not a bare filename).
    DRAKE_DEMAND(match.size() == 4);
    const std::string& uri_scheme = match[1];
    const std::string& uri_package = match[2];
    const std::string& uri_path = match[3];
    if (uri_scheme == "file") {
      result = "/" + PercentDecode(uri_path);
    } else if ((uri_scheme == "model") || (uri_scheme == "package")) {
      if (!package_map.Contains(uri_package)) {
        diagnostic.Error(fmt::format("URI '{}' refers to unknown package '{}'",
                                     uri, uri_package));
        return {};
      }
      std::optional<string> deprecation;
      const std::string& package_path =
          package_map.GetPath(uri_package, &deprecation);
      if (deprecation.has_value()) {
        diagnostic.Warning(fmt::format("In URI '{}': {}", uri, *deprecation));
      }
      result = fs::path(package_path) / PercentDecode(uri_path);
    } else {
      diagnostic.Error(fmt::format(
          "URI '{}' specifies an unsupported scheme; supported schemes are "
          "'file://', 'model://', and 'package://'.",
          uri));
      return {};
    }
  } else {
    if (root_dir.empty()) {
      diagnostic.Error(fmt::format(
          "URI '{}' is invalid when parsing a string instead of a filename.",
          uri));
      return {};
    }
    // Strictly speaking a URI should not just be a bare filename, but we allow
    // this for backward compatibility and user convenience.
    diagnostic.Warning(fmt::format(
        "URI '{}' is a filename, not a URI. Accepting filenames (resolved "
        "relative to the parsed file) is a Drake extension that other tools "
        "may not support; consider using a 'package://' or 'file://' URI "
        "instead.",
        uri));
    const string& filename = uri;
    if (fs::path(filename).is_absolute()) {
      result = filename;
    } else if (fs::path(root_dir).is_absolute()) {
      result = root_dir;
      result.append(filename);
    } else {
      result = fs::current_path() / root_dir / filename;
    }
  }

  ResolveUriResult compound_result;
  compound_result.full_path = result.lexically_normal();
  compound_result.exists = fs::exists(compound_result.full_path);
  if (!compound_result.exists) {
    diagnostic.Error(
        fmt::format("URI '{}' resolved to '{}' which does not exist.", uri,
                    result.string()));
  }
  return compound_result;
}

}  // namespace internal
}  // namespace multibody
}  // namespace drake
