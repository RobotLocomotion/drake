#pragma once

#ifndef DRAKE_COMMON_SYMBOLIC_EXPRESSION_ALL
#error Do not include this file. Use "drake/common/symbolic/expression.h".
#endif

#include <cstdint>

namespace drake {
namespace symbolic {

/** Kinds of symbolic expressions.
@internal The constants here are carefully chosen to support nanboxing. Every
element except Constant must be at least Var, and must fit in 19 bits (so that
it can be stored in the sign, exponent, quiet, and kind bits of a boxed cell).
The values are consecutive so that BoxedCell can decode a kind with a single
comparison. Refer to the details in boxed_cell.h for more information. */
enum class ExpressionKind : std::uint32_t {
  // clang-format off
  Constant = 0,           ///< constant (double)
  Var = 0x7FFC0u,         ///< variable
  Add,                    ///< addition (+)
  Mul,                    ///< multiplication (*)
  Div,                    ///< division (/)
  Log,                    ///< logarithms
  Abs,                    ///< absolute value function
  Exp,                    ///< exponentiation
  Sqrt,                   ///< square root
  Pow,                    ///< power function
  Sin,                    ///< sine
  Cos,                    ///< cosine
  Tan,                    ///< tangent
  Asin,                   ///< arcsine
  Acos,                   ///< arccosine
  Atan,                   ///< arctangent
  Atan2,                  ///< arctangent2 (atan2(y,x) = atan(y/x))
  Sinh,                   ///< hyperbolic sine
  Cosh,                   ///< hyperbolic cosine
  Tanh,                   ///< hyperbolic tangent
  Min,                    ///< min
  Max,                    ///< max
  Ceil,                   ///< ceil
  Floor,                  ///< floor
  IfThenElse,             ///< if then else
  NaN,                    ///< NaN
  UninterpretedFunction,  ///< Uninterpreted function
  // TODO(soonho): add Integral
  // clang-format on
};

/** Total ordering between ExpressionKinds. */
inline bool operator<(ExpressionKind k1, ExpressionKind k2) {
  return static_cast<std::uint32_t>(k1) < static_cast<std::uint32_t>(k2);
}

}  // namespace symbolic
}  // namespace drake
