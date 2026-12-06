#pragma once

#include <optional>
#include <string>

#include "drake/common/name_value.h"

namespace drake {
namespace geometry {

/** These properties will be used as defaults when the geometry as
added via API calls or parsed from model files doesn't say anything more
specific.  @see @ref compliant_contact, @ref hydroelastic_user_guide,
@ref friction_model and subsections therein. */
struct DefaultProximityProperties {
  /** Passes this object to an Archive.
  Refer to @ref yaml_serialization "YAML Serialization" for background. */
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(compliance_type));
    a->Visit(DRAKE_NVP(hydroelastic_modulus));
    a->Visit(DRAKE_NVP(resolution_hint));
    a->Visit(DRAKE_NVP(slab_thickness));
    a->Visit(DRAKE_NVP(margin));
    a->Visit(DRAKE_NVP(dynamic_friction));
    a->Visit(DRAKE_NVP(static_friction));
    a->Visit(DRAKE_NVP(hunt_crossley_dissipation));
    a->Visit(DRAKE_NVP(relaxation_time));
    a->Visit(DRAKE_NVP(point_stiffness));
    ValidateOrThrow();
  }
  /** @name Hydroelastic Contact Properties

  These properties affect hydroelastic contact only.
  @see geometry::AddRigidHydroelasticProperties,
  geometry::AddCompliantHydroelasticProperties,
  geometry::AddCompliantHydroelasticPropertiesForHalfSpace,
  @ref hug_properties. */
  /// @{
  /** There are three valid options for `compliance_type`:
  - "undefined": hydroelastic contact will not be used.
  - "rigid": the default hydroelastic compliance type will be rigid; note that
     rigid-rigid contact is not supported by the hydroelastic contact model,
     but is supported by point contact (multibody::ContactModel::kPoint or
     multibody::ContactModel::kHydroelasticWithFallback).
  - "compliant": the default hydroelastic compliance type will be compliant. */
  std::string compliance_type{"undefined"};

  /** A measure of material stiffness, in units of Pascals.

  When present, the value must satisfy `hydroelastic_modulus > 0`. +∞ is allowed
  (it is mathematically equivalent to a rigid object). */
  std::optional<double> hydroelastic_modulus{1e7};

  /** Controls how finely primitive geometries are tessellated, units of
  meters.

  When present, the value must satisfy `0 < resolution_hint < ∞`.

  While no single value is universally appropriate, this value was selected
  based on the following idea. We're attempting to make introducing novel
  manipulands as easy as possible. Considering a simple soup can as a
  representative manipuland, we've picked a value that would result in a
  tessellated cylinder with enough faces to be appropriate for contact with
  a compliant gripper. */
  std::optional<double> resolution_hint{0.02};

  /** For a halfspace, the thickness of compliant material to model, in units
  of meters.

  When present, the value must satisfy `0 < slab_thickness < ∞`. */
  std::optional<double> slab_thickness;

  /** (Advanced) Specifies a thin layer of thickness "margin" (in meters) around
  each geometry. Two bodies with margins δ₁ and δ₂ are considered for contact
  resolution whenever their distance is within δ₁ + δ₂. That is, (speculative)
  contact constraints are added for objects at a distance smaller than δ₁+δ₂.

  When present, the value must satisfy `0 ≤ margin < ∞`.

  Refer to @ref hydro_margin for further details, including theory, examples,
  recommended margin values and limitations.

  There will only be _contact_ if the two zero level sets intersect. Unless the
  zero level sets of both geometries overlap, there is no contact and no
  contact force. However, (speculative) contact constraints will be added
  allowing our discrete contact solvers to predict if a contact "will" occur at
  the next time step. This leads to additional time coherence and stability.
  Analytical studies of stability show that a value of 0.1 mm to 1.0 mm is more
  than enough for most robotics applications. This is not an
  "action-at-a-distance" trick, there is no contact when the thin margin layers
  of two objects overlap. The margin is simply a "cheap" mechanism to avoid
  significantly more complex and costly strategies such as Continuous Collision
  Detection.

  @note Inflating the geometries does not appreciably change the domain of
  contact. In the original mesh, the contact pressure is zero on the mesh's
  boundary surface. When inflating the meshes, we redefine the pressure field
  so that its zero level set field is a good approximation to the surface of
  the original geometry. When visualizing hydroelastic proximity geometry, the
  rendered geometry will include the inflation.

  @note Currently margin only applies to _compliant_ hydroelastic contact and
  it does not affect point contact. */
  std::optional<double> margin;
  /// @}

  /** @name General Contact Properties

  These properties affect contact in general.
  @see geometry::AddContactMaterial, multibody::CoulombFriction,
  @ref mbp_contact_modeling, @ref mbp_dissipation_model. */
  /// @{
  /** Dynamic Coulomb friction coefficient (unitless).

  To be valid, either both friction values must be populated, or neither. When
  present, the value must satisfy `dynamic_friction ≥ 0`. +∞ is allowed.
  Additional relationship constraints with `static_friction` are enforced by
  multibody::CoulombFriction. */
  std::optional<double> dynamic_friction{0.5};
  /** Static Coulomb friction coefficient (unitless).
  @see dynamic_friction. */
  std::optional<double> static_friction{0.5};

  /** Controls energy dissipation from contact, for contact approximations
  _other than_ multibody::DiscreteContactApproximation::kSap. Units are seconds
  per meter.

  When present, the value must satisfy `hunt_crossley_dissipation ≥ 0`. +∞ is
  allowed.

  If a non-deformable geometry is missing a value for dissipation,
  MultibodyPlant will generate a default value (based on
  multibody::MultibodyPlantConfig::penetration_allowance). However, this
  behavior will be going away. Therefore, we recommend guaranteeing that every
  geometry has a dissipation value either by assigning the property directly to
  the geometry or by providing a non-null value here.

  Please refer to @ref contact_defaults "Default Contact Parameters" for more
  details on Drake's defaults along with guidelines on how to estimate
  parameters specific to your model. */
  std::optional<double> hunt_crossley_dissipation{50.0};

  /** Controls energy damping from contact, *only for*
  multibody::DiscreteContactApproximation::kSap. Units are seconds.

  When present, the value must satisfy `0 ≤ relaxation_time < ∞`. */
  std::optional<double> relaxation_time{0.1};
  /// @}

  /** @name Point Contact Properties

  These properties affect point contact only.
  @see @ref point_forces_modeling "Compliant Point Contact Forces",
  geometry::AddContactMaterial. */
  /// @{

  /** A measure of material stiffness, in units of Newtons per meter.

  When present, the value must satisfy `point_stiffness > 0`. +∞ is allowed.

  If a non-deformable geometry is missing a value for stiffness,
  MultibodyPlant will generate a default value (based on
  multibody::MultibodyPlantConfig::penetration_allowance). However, this
  behavior will be going away. Therefore, we recommend guaranteeing that every
  geometry has a stiffness value either by assigning the property directly to
  the geometry or by providing a non-null value here.

  Please refer to @ref contact_defaults "Default Contact Parameters" for more
  details on Drake's defaults along with guidelines on how to estimate
  parameters specific to your model. */
  std::optional<double> point_stiffness{1e6};
  /// @}

  /** Throws if the values are inconsistent. */
  void ValidateOrThrow() const;
};

/** The set of configurable properties on a SceneGraph. */
struct SceneGraphConfig {
  /** Passes this object to an Archive.
  Refer to @ref yaml_serialization "YAML Serialization" for background. */
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(default_proximity_properties));
    a->Visit(DRAKE_NVP(contact_surface_num_threads));
  }

  /** Provides SceneGraph-wide contact material values to use when none have
  been otherwise specified. */
  DefaultProximityProperties default_proximity_properties;

  /** The number of threads that hydroelastic contact surface queries (e.g.,
  QueryObject::ComputeContactSurfaces() and
  QueryObject::ComputeContactSurfacesWithFallback()) may use. The default of 1
  computes serially.

  When greater than 1, the candidate geometry pairs are distributed across
  threads dynamically, one pair at a time, so that pairs of very different cost
  stay balanced. The results are identical to the serial results, including
  their order. When the computation for a pair fails, the error names the same
  pair as in the serial computation. (If a pair's computation instead throws an
  unexpected exception, the exception reported may differ from the serial one.)
  Threads are only used when Drake is built with OpenMP; otherwise this setting
  has no effect, and only queries with `double` scalars use threads. The count
  is capped at drake::Parallelism::Max() (which honors the DRAKE_NUM_THREADS and
  OMP_NUM_THREADS environment variables), so a larger value is treated as if it
  were Parallelism::Max().

  @note OpenMP can be slow to bring a thread team back to full size after other
  code in the process has run a parallel region with fewer threads. If other
  parts of your program use OpenMP, consider giving them the same thread count.

  The value is copied into each Context when it is created, like the other
  settings here.

  The value must satisfy `contact_surface_num_threads ≥ 1`. */
  int contact_surface_num_threads{1};

  /** Throws if the values are inconsistent. */
  void ValidateOrThrow() const;
};

}  // namespace geometry
}  // namespace drake
