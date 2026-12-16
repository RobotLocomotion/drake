#pragma once

#include <optional>
#include <string>
#include <vector>

#include "drake/common/diagnostic_policy.h"
#include "drake/multibody/parsing/detail_common.h"
#include "drake/multibody/parsing/detail_parsing_workspace.h"
#include "drake/multibody/parsing/model_directives.h"
#include "drake/multibody/parsing/model_instance_info.h"
#include "drake/multibody/tree/multibody_tree_indexes.h"
#include "drake/multibody/tree/scoped_name.h"

namespace drake {
namespace multibody {
namespace internal {

// DMD adds one small bit of sugar to Drake's ScopedName idiom:  When a name
// refers to a frame, the name "world" always refers to the world frame
// regardless of any enclosing scopes. Use this function only for such
// references. Do not use it for the name of a model, model instance, namespace
// or collision filter group: those are scoped like any other name, so join them
// with ScopedName::Join().
ScopedName DmdScopedNameJoin(const std::string& namespace_name,
                             const std::string& element_name);

// Loads model directives from the given data source, reporting errors via
// @p diagnostic. Returns std::nullopt if an error was reported (and the
// diagnostic policy did not throw).
std::optional<parsing::ModelDirectives> LoadModelDirectives(
    const DataSource& data_source,
    const drake::internal::DiagnosticPolicy& diagnostic);

std::vector<parsing::ModelInstanceInfo> ParseModelDirectives(
    const parsing::ModelDirectives& directives,
    const std::optional<std::string>& parent_model_name,
    const ParsingWorkspace& workspace);

// Parses DMD (Drake Model Directive) data.
class DmdParserWrapper final : public ParserInterface {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(DmdParserWrapper);
  DmdParserWrapper();
  ~DmdParserWrapper() final;
  std::optional<ModelInstanceIndex> AddModel(
      const DataSource& data_source, const std::string& model_name,
      const std::optional<std::string>& parent_model_name,
      const ParsingWorkspace& workspace) final;

  std::vector<ModelInstanceIndex> AddAllModels(
      const DataSource& data_source,
      const std::optional<std::string>& parent_model_name,
      const ParsingWorkspace& workspace) final;
};

}  // namespace internal
}  // namespace multibody
}  // namespace drake
