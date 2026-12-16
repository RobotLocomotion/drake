#pragma once

#ifndef DRAKE_COMMON_SYMBOLIC_EXPRESSION_ALL
#error Do not include this file. Use "drake/common/symbolic/expression.h".
#endif

#include <cstdint>
#include <cstring>
#include <memory>
#include <utility>

#include "drake/common/drake_assert.h"

namespace drake {
namespace symbolic {

class ExpressionCell;

namespace internal {

/* BoxedCell is an internal class that provides an extremely efficient
storage format for the data inside an Expression.

Conceptually, it stores three pieces of information:

(1) `ExpressionKind kind` -- the operation (e.g., add, mul, cos, max, ...).

(2) `double value` -- the constant value iff `kind == ExpressionKind::Constant`.

(3) `shared_ptr<ExpressionCell> cell` -- a copy-on-write, heap-allocated object
that stores the details of the expression operation (e.g., the terms to sum).
This is only used for expressions with `kind != ExpressionKind::Constant`; for
constants, the cell is conceptually nullptr.

In a naive implementation, those three fields would consume 2 + 8 + 16 == 26
bytes (which the compiler will often round up to 32). The crux of this class is
to represent that information using only 8 bytes (as a `double value_;`), with a
trick called "nanboxing".

Refer to https://piotrduperas.com/posts/nan-boxing for good overview of the
technique. Definitely read the background material before proceeding through the
rest of this overview!

In the following sections, we'll summarize the reasons we're using nanboxing,
recap the highlights of the technique, and discuss the specific implementation
choices used within BoxedCell.

===== Speed-ups =====

(1) Information density.

We use nanboxing in part for the typical payoff -- packing a lot of information
into a tiny space and avoiding pointer-chasing for literal values.

(2) Speculative arithmetic.

For floating-point arithmetic in particular, representing pointers as NaNs
allows us to use _speculative_ arithmetic for even more throughput.

Consider the following math: x = a*b + c*d + e*f + g*h. If all of the values are
constants (i.e., have no Variables), then ideally we'd like to compute `x` using
just 7 flops (and at most 7 machine instructions, or perhaps fewer with SIMD).
Naively, we could first check all 8 inputs (a..h) for whether they are constant,
and if yes then do the flops, otherwise fall back to the slower, fully-symbolic
evaluation. (Or worse, check before every binary operator in which case we'd
need 14 checks.) Those 8 or 14 branches (>1 per flop) are not cheap, though!
Ideally we would like to see very few branches per flop on average, for best
throughput.

Since non-constants (cell pointers) are always NaN when interpreted as a double,
another way we can implement that math is to first compute the result `x` using
7 flops, and then _afterwards_ check only `x` for NaN instead of all of the the
inputs. (Per IEEE754, any operation on NaN input always produces a NaN output.)
If `x` ends up non-NaN, that means none of the inputs could have been NaN, which
means none of the inputs could have been variables, and we're done! One branch
per 7 flops. In case `x` did end up as NaN, then we throw away the speculative
result and branch to the fully-symbolic evaluation.

Note that with how Expression is implemented today in terms of binary operations
that run one by one, this technique is only used to partial effect. We still end
up checking for some intermediate NaNs, just not as many. To take full effect,
we will need to specialize Eigen's matrix-operation functors.

Note that `x` could end up NaN even when a..h were all constants (e.g., when
subtracting infinity from itself, or dividing by zero). This is a rare case,
so we're satisfied to use the slower symbolic codepath to handle it.

(3) Fast pattern matching.

The implementation also provides some clever functions such as constant_or_nan()
or is_kind<ExpressionKind>() that allow for efficient machine code for the most
frequent operations performed on an Expression.

In many cases (e.g., std::map), the Expression::Less and Expression::EqualTo
are called extremely many times, so it's critically important that they bail
out early in case the cell pointer or constant is the same, or the kind is
different.

===== The BoxedCell implementation and its representation choices =====

When the BoxedCell kind is a Constant, then its `value_` directly holds the
constant value. As bits, an IEEE754 64-bit double looks like
 SEEEEEEE EEEEMMMM MMMMMMMM MMMMMMMM MMMMMMMM MMMMMMMM MMMMMMMM MMMMMMMM
where S is the sign bit, E are the 11 exponent bits, and M are the 52 mantissa
bits.

When the E bits are all 1's, then the floating-point value is non-finite:
- If M are all zero, then the value is ±infinity (based on the sign bit).
- Otherwise, the value is NaN (no matter the sign bit).

Because Expression does not allow NaN values as a Constant (instead, there is a
cell type ExpressionNaN), we have the opportunity to re-purpose the meaning of
the NaN bit pattern. Our chosen layout for a non-Constant is:
 KKKKKKKK KKKKKKKK KKKPPPPP PPPPPPPP PPPPPPPP PPPPPPPP PPPPPPPP PPPPPPPP
where K is a 19-bit ExpressionKind and P is a 45-bit pointer value. We'll
explain the encoding of each part in turn:

(1) ExpressionKind

For non-Constant expressions, the upper 19 bits form the ExpressionKind:
 SEEEEEEE EEEEMMMM MMM(M...)
 KKKKKKKK KKKKKKKK KKK(P...)
Because the value must be a NaN, the E's must all be 1 and the most-significant
mantissa bit will be the "quiet" bit; we'll call it Q:
 S1111111 1111Qxxx xxx
We use Q=1 (a "quiet NaN") so that speculative arithmetic (described above) on a
signaling NaN doesn't raise the sticky floating-point "invalid" exception flag.
Callers that check the flag (e.g., NumPy, after a ufunc loop) would otherwise
see spurious errors. We arbitrarily choose S=1, and therefore our (non-Constant)
ExpressionKind values always look like:
 11111111 11111xxx xxx
so we have 6 bits (64 distinct values) available to specify the kind.

The upper 19 bits of the stored value are called the "tag". When the tag is less
than ExpressionKind::Var (11111111'11111000'001), then the value is a Constant.
(The tag 11111111'11111000'000 is reserved and unused.) Otherwise, the tag is
exactly the ExpressionKind. That makes get_kind() a single comparison, and
because is_kind<kind>() compares the full tag against a compile-time constant,
no dereference of the pointer is needed to determine the kind.

(2) Pointer

The pointer to an ExpressionCell is at least 8-byte aligned (so its lower 3 bits
are zero), and x86_64 pointers only have 48 significant bits (47 for user space
addresses on Linux, but AArch64 Linux user space addresses can use all 48, e.g.,
heap and stack addresses like 0x0000aaaa'... and 0x0000ffff'...); see
 https://en.wikipedia.org/wiki/X86-64#Architectural_features
or
 https://www.amd.com/system/files/TechDocs/24593.pdf
for details. The same is true of the nominal AArch64 virtual addresses used on
macOS (running `sysctl machdep.virtual_address_size` reports 47 on Apple M1),
and we don't expect to ever compile with "pointer authentication" (i.e., "PAC")
enabled. (PAC lays claim to the upper bits of the pointer.) Therefore, we store
`pointer >> 3` in the lowest 45 bits. */
class BoxedCell {
 public:
  /* Default constructor constructs zero. */
  BoxedCell() : BoxedCell(0.0) {}

  /* Constructs a constant. */
  explicit BoxedCell(double constant) : value_(constant) {
    DRAKE_ASSERT(!std::isnan(constant));
  }

  /* Copyable-constructible. */
  BoxedCell(const BoxedCell& other) {
    if (other.is_constant()) {
      value_ = other.value_;
    } else {
      ConstructCopy(other);
    }
  }

  /* Copyable-assignable. */
  BoxedCell& operator=(const BoxedCell& other) {
    if (is_constant() && other.is_constant()) {
      value_ = other.value_;
    } else {
      AssignCopy(other);
    }
    return *this;
  }

  /* Move-constructible. After the move, `other` will be zero. */
  BoxedCell(BoxedCell&& other) noexcept {
    // When other is not a Constant, transfers ownership of other.cell() to
    // this with no change to the cell's use_count.
    value_ = other.value_;
    other.value_ = 0;
  }

  /* Move-assignable. After the move, `other` will be zero. */
  BoxedCell& operator=(BoxedCell&& other) noexcept {
    if (!is_constant()) {
      // Decrement the use_count of our currently-managed cell.
      Release();
    }
    // When other is not a Constant, transfers ownership of other.cell() to
    // this with no change to the cell's use_count.
    value_ = other.value_;
    other.value_ = 0;
    return *this;
  }

  ~BoxedCell() {
    // This is required in order to decrement the use_count of our cell.
    Release();
  }

  friend void swap(BoxedCell& a, BoxedCell& b) {
    std::swap(a.value_, b.value_);
  }

  /* Returns the contained ExpressionKind. */
  [[nodiscard]] ExpressionKind get_kind() const {
    const std::uint32_t tag = tag_bits();
    return (tag < static_cast<std::uint32_t>(ExpressionKind::Var))
               ? ExpressionKind::Constant
               : static_cast<ExpressionKind>(tag);
  }

  /* Returns true iff get_kind() == ExpressionKind::Constant. */
  [[nodiscard]] bool is_constant() const { return !std::isnan(value_); }

  /* Returns true iff get_kind() == kind.
  @pre kind is not ExpressionKind::Constant (use is_constant() instead) */
  template <ExpressionKind kind>
  [[nodiscard]] bool is_kind() const {
    static_assert(kind != ExpressionKind::Constant);
    return tag_bits() == static_cast<std::uint32_t>(kind);
  }

  /* Returns the Constant value.
  @pre This expression is a Constant. */
  [[nodiscard]] double constant() const {
    DRAKE_ASSERT(is_constant());
    return value_;
  }

  /* If this is a Constant, then returns the value; otherwise, returns NaN. */
  [[nodiscard]] double constant_or_nan() const { return value_; }

  /* Returns true iff this and other are "trivially" equal, i.e., they are
  either the both same Constant value, or else both point to the same cell. */
  [[nodiscard]] bool trivially_equals(const BoxedCell& other) const {
    return value_bits() == other.value_bits();
  }

  /* Sets this to a new Constant value.
  @pre This expression is already a Constant.
  @pre The new_value is not NaN. */
  void update_constant(double new_value) {
    DRAKE_ASSERT(is_constant());
    DRAKE_ASSERT(!std::isnan(new_value));
    value_ = new_value;
  }

  /* Returns a const reference to the owned cell.
  @pre This expression is not a Constant. */
  [[nodiscard]] const ExpressionCell& cell() const {
    DRAKE_ASSERT(!is_constant());
    // Convert the bit pattern back to the `owned` pointer.
    // https://en.cppreference.com/w/cpp/language/reinterpret_cast (case 3)
    return *reinterpret_cast<ExpressionCell*>(pointer_bits());
  }

  /* Sets this to point at the given cell_to_share, incrementing its use_count.
  @pre This is a Constant (i.e., does currently not own any cell).
  @pre cell_to_share is not null. */
  void SetSharedCell(const ExpressionCell* cell_to_share) noexcept;

 private:
  explicit BoxedCell(std::unique_ptr<ExpressionCell> cell);

  /* Implements copy construction when other is not a constant. */
  void ConstructCopy(const BoxedCell& other);

  /* Implements copy-assignment when either this or other are not constants. */
  void AssignCopy(const BoxedCell& other);

  /* Assigns the Constant value 0.0 to this cell. If our current value was not
  already a Constant, then decrements the use_count of our currently-owned cell
  beforehand and also deletes the cell in case the use_count reached zero. */
  void Release() noexcept;

  /* The number of bits below the tag. */
  static constexpr int kTagShift = 45;

  /* The number of bits in the tag. */
  static constexpr int kTagBits = 64 - kTagShift;

  /* The ExpressionCell pointer is aligned to 1 << kPointerShift bytes, so we
  store `pointer >> kPointerShift`. */
  static constexpr int kPointerShift = 3;

  /* The tag bits that are set in every non-Constant: the sign bit, the exponent
  bits, and the quiet bit. The remaining low 6 bits of the tag distinguish the
  non-Constant kinds. Refer to the BoxedCell class overview comment for
  additional details. */
  static constexpr std::uint32_t kNanTagBits = 0x7FFC0;

  /* Returns our value_ as an unsigned integer. If this is not a Constant, then
  the upper 19 bits are the tag (which is our ExpressionKind) and the lower 45
  bits are the pointer to the shared ExpressionCell, shifted right by 3. Refer
  to the BoxedCell class overview comment for additional details. */
  std::uint64_t value_bits() const {
    std::uint64_t result;
    std::memcpy(&result, &value_, sizeof(result));
    return result;
  }

  /* Returns the tag portion of our value_. If this is not a Constant, then the
  result is our ExpressionKind. Refer to the BoxedCell class overview comment
  for additional details. */
  std::uint32_t tag_bits() const {
    return static_cast<std::uint32_t>(value_bits() >> kTagShift);
  }

  /* Returns the pointer to our ExpressionCell, as an integer. This is only
  meaningful if this is not a Constant. Refer to the BoxedCell class overview
  for additional details. */
  std::uintptr_t pointer_bits() const {
    // Clears the tag bits, and shifts the pointer bits left by kPointerShift.
    return static_cast<std::uintptr_t>((value_bits() << kTagBits) >>
                                       (kTagBits - kPointerShift));
  }

#ifdef DRAKE_ASSERT_IS_ARMED
  double value_{};
#else
  // N.B. We are careful that every constructor always sets this.
  // Leaving it non-redundantly initialized here is slightly faster.
  double value_;
#endif
};

}  // namespace internal
}  // namespace symbolic
}  // namespace drake
