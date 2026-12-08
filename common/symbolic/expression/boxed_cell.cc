/* clang-format off to disable clang-format-includes */
// NOLINTNEXTLINE(build/include): Our header file is included by all.h.
#include "drake/common/symbolic/expression/all.h"
/* clang-format on */

#define DRAKE_COMMON_SYMBOLIC_EXPRESSION_DETAIL_HEADER
#include "drake/common/symbolic/expression/expression_cell.h"
#undef DRAKE_COMMON_SYMBOLIC_EXPRESSION_DETAIL_HEADER

namespace drake {
namespace symbolic {
namespace internal {

void BoxedCell::ConstructCopy(const BoxedCell& other) {
  DRAKE_ASSERT(!other.is_constant());
  SetSharedCell(&other.cell());
}

void BoxedCell::AssignCopy(const BoxedCell& other) {
  if (this == &other) {
    return;
  }
  // Decrement the use_count of our currently-managed cell.
  Release();
  if (other.is_constant()) {
    value_ = other.value_;
  } else {
    SetSharedCell(&other.cell());
  }
}

void BoxedCell::SetSharedCell(const ExpressionCell* cell) noexcept {
  DRAKE_ASSERT(cell != nullptr);
  DRAKE_ASSERT(is_constant());

  // Convert the `cell` pointer to a bit pattern.
  // https://en.cppreference.com/w/cpp/language/reinterpret_cast (case 2)
  const std::uint64_t pointer = reinterpret_cast<std::uintptr_t>(cell);

  // The pointer must be 8-byte aligned, and must fit within 48 bits, so that
  // `pointer >> 3` fits within the 45 bits we have available.
  DRAKE_ASSERT((pointer & 0x7) == 0);
  DRAKE_ASSERT((pointer >> 48) == 0);

  // Compute the tag (quiet-NaN bits plus the kind code).
  const ExpressionKind kind = cell->get_kind();
  const std::uint64_t tag = kTaggedMask | EncodeKind(kind);
  // It must be possible to recover the kind, and the code must not be zero
  // (which would be a plain quiet NaN with an empty payload).
  DRAKE_ASSERT(DecodeKind(EncodeKind(kind)) == kind);
  DRAKE_ASSERT(EncodeKind(kind) != 0);

  const std::uint64_t bit_buffer = (tag << kTagShift) | (pointer >> 3);

  // Bit-cast it into a double.
  static_assert(sizeof(value_) == sizeof(bit_buffer));
  std::memcpy(&value_, &bit_buffer, sizeof(value_));
  DRAKE_ASSERT(std::isnan(value_));

  // Claim a use of the cell.
  ++(cell->use_count());
}

void BoxedCell::Release() noexcept {
  if (!is_constant()) {
    const auto& owned = cell();
    const int new_use_count = --owned.use_count();
    if (new_use_count == 0) {
      delete &owned;
    }
  }
  value_ = 0.0;
}

}  // namespace internal
}  // namespace symbolic
}  // namespace drake
