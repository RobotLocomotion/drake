#pragma once

#include "drake/common/drake_assert.h"
#include "drake/common/eigen_types.h"
#include "drake/multibody/contact_solvers/matrix_block.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace internal {

/* Accumulates one diagonal block of SAP's approximate Delassus operator.
 For a Jacobian with blocks Jc and clique dynamics matrices Ac, SAP uses
 W = ∑c Jc diag(Ac)⁻¹ Jcᵀ and assigns the same root mean square of all
 entries of W to each equation. Both ordinary constraints and individual
 samples in a grouped contact need this same approximation.

 Call Reset() before accumulating a new block. Repeated blocks of the same
 size reuse the matrix storage. */
template <typename T>
class SapDelassusBlock {
 public:
  void Reset(int num_equations) {
    DRAKE_DEMAND(num_equations > 0);
    W_.setZero(num_equations, num_equations);
  }

  /* Adds the contribution of one clique. A zero entry of inverse_diagonal
   is equivalent to removing the corresponding column of J, e.g., for a
   locked degree of freedom. */
  void AddClique(const MatrixBlock<T>& J, const VectorX<T>& inverse_diagonal) {
    J.MultiplyWithScaledTransposeAndAddTo(inverse_diagonal, &W_);
  }

  T CalcRms() const {
    DRAKE_DEMAND(W_.rows() > 0);
    return W_.norm() / W_.rows();
  }

 private:
  MatrixX<T> W_;
};

}  // namespace internal
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
