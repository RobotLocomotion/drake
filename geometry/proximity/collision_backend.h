#pragma once

#include <tuple>

#include "drake/common/autodiff.h"
#include "drake/common/symbolic/expression.h"
#include "drake/geometry/collision_backend.h"
#include "drake/geometry/proximity/coal_backend.h"
#include "drake/geometry/proximity/fcl_backend.h"

/* @file
 Lists the collision backend policies, reports which one new ProximityEngine
 instances use, and defines macros for instantiating templates on each policy.
 See fcl_backend.h for the policy contract.

 To add a backend, give it an enumerator in drake/geometry/collision_backend.h,
 include its policy header here, add its target to this library's deps, and
 add it to each macro below. The macros follow the patterns in
 drake/common/default_scalars.h but enumerate backend policies, not scalars.

 Use these macros in .cc files containing the template definitions. There are
 no DECLARE counterparts: an extern-template declaration would pull a concrete
 backend -- and its collision library -- into the header. */

namespace drake {
namespace geometry {
namespace internal {

/* Returns the backend that newly-constructed ProximityEngine instances will
 be built on.

 On the first call this is initialized from the DRAKE_PROXIMITY_BACKEND
 environment variable; an unset or empty variable selects FCL, and an
 unrecognized value logs a warning once and selects FCL. */
CollisionBackend GetDefaultCollisionBackend();

}  // namespace internal
}  // namespace geometry
}  // namespace drake

// clang-format off

/* Defines instantiations for a class template whose sole parameter is the
 backend policy. For use in .cc files only. */
#define DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_BACKENDS( \
    SomeType) \
template SomeType<::drake::geometry::internal::FclBackend>; \
template SomeType<::drake::geometry::internal::CoalBackend>;

/* Defines instantiations for a class template parameterized on a scalar and
 then the backend policy, in that order. For use in .cc files only. */
#define DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_SCALARS_AND_BACKENDS( \
    SomeType) \
template SomeType<double, \
    ::drake::geometry::internal::FclBackend>; \
template SomeType<::drake::AutoDiffXd, \
    ::drake::geometry::internal::FclBackend>; \
template SomeType<::drake::symbolic::Expression, \
    ::drake::geometry::internal::FclBackend>; \
template SomeType<double, \
    ::drake::geometry::internal::CoalBackend>; \
template SomeType<::drake::AutoDiffXd, \
    ::drake::geometry::internal::CoalBackend>; \
template SomeType<::drake::symbolic::Expression, \
    ::drake::geometry::internal::CoalBackend>;

/* Defines instantiations for free function templates whose sole parameter is
 the backend policy. The argument is a parenthesized, comma-separated list of
 function pointers written in terms of a template parameter named `Backend`,
 e.g.

   DRAKE_DEFINE_FUNCTION_TEMPLATE_INSTANTIATIONS_ON_BACKENDS(
       (&Callback<Backend>));

 This follows the same used-constexpr-tuple idiom as the scalar-spanning
 function macro in drake/common/default_scalars.h. For use in .cc files only,
 inside the namespace that declares the functions. */
#define DRAKE_DEFINE_FUNCTION_TEMPLATE_INSTANTIATIONS_ON_BACKENDS( \
    FunctionPointersTuple) \
template <typename Backend> \
constexpr auto Make_Backend_Function_Pointers() { \
  return std::make_tuple FunctionPointersTuple ; \
} \
static constexpr auto Backend_Function_Templates __attribute__((used)) = \
    std::tuple_cat( \
        Make_Backend_Function_Pointers< \
            ::drake::geometry::internal::FclBackend>(), \
        Make_Backend_Function_Pointers< \
            ::drake::geometry::internal::CoalBackend>());

/* Defines instantiations for free function templates parameterized on a
 scalar and then the backend policy, in that order. The argument is a
 parenthesized, comma-separated list of function pointers written in terms of
 template parameters named `T` and `Backend`, e.g.

   DRAKE_DEFINE_FUNCTION_TEMPLATE_INSTANTIATIONS_ON_SCALARS_AND_BACKENDS(
       (&Callback<T, Backend>));

 For use in .cc files only, inside the namespace that declares the
 functions. */
#define \
  DRAKE_DEFINE_FUNCTION_TEMPLATE_INSTANTIATIONS_ON_SCALARS_AND_BACKENDS( \
      FunctionPointersTuple) \
template <typename T, typename Backend> \
constexpr auto Make_Scalar_Backend_Function_Pointers() { \
  return std::make_tuple FunctionPointersTuple ; \
} \
template <typename Backend> \
constexpr auto Make_Scalar_Backend_Function_Pointers_Pack() { \
  return std::tuple_cat( \
      Make_Scalar_Backend_Function_Pointers<double, Backend>(), \
      Make_Scalar_Backend_Function_Pointers<::drake::AutoDiffXd, Backend>(), \
      Make_Scalar_Backend_Function_Pointers< \
          ::drake::symbolic::Expression, Backend>()); \
} \
static constexpr auto Scalar_Backend_Function_Templates \
    __attribute__((used)) = std::tuple_cat( \
        Make_Scalar_Backend_Function_Pointers_Pack< \
            ::drake::geometry::internal::FclBackend>(), \
        Make_Scalar_Backend_Function_Pointers_Pack< \
            ::drake::geometry::internal::CoalBackend>());

// clang-format on
