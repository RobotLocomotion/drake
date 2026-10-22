#pragma once

#include <memory>
#include <string_view>
#include <utility>
#include <vector>

#include <fcl/fcl.h>

#include "drake/common/drake_export.h"
#include "drake/common/eigen_types.h"
#include "drake/geometry/collision_backend.h"
#include "drake/geometry/proximity/shape_kind.h"
#include "drake/math/rigid_transform.h"

namespace drake {
namespace geometry {
namespace internal DRAKE_NO_EXPORT {

/* @file
 Drake's proximity queries are written against a *backend policy*: a trait
 struct that names the third-party collision library's types and wraps the
 handful of places where libraries of this family disagree. The algorithm code
 is templated on that policy, so a single source of truth serves every backend.

 FclBackend, below, is the policy for FCL
 (https://github.com/flexible-collision-library/fcl).

 <h3>What a policy must absorb</h3>

 The policy boundary accounts for differences between FCL and Coal
 (https://github.com/coal-library/coal), a descendant of FCL. The two libraries
 agree on most of the surface Drake uses -- `getNodeType()`,
 `collisionGeometry()`, `setUserData()`, `setTransform()`, `computeLocalAABB()`,
 the broadphase manager's register/update/getObjects methods, and the shapes of
 the free `collide()` and `distance()` functions are all common. They disagree
 in seven places, and absorbing these seven is the policy's whole job:

 - D1 Shape data members are spelled differently. FCL stores a box's full
      extent in `side` and a cylinder's full length in `lz`; Coal stores
      `halfSide` and `halfLength`. Hence the static accessors (half_extents(),
      half_length(), ...) rather than direct member access at the call sites.
      Constructors, by contrast, agree, so reification needs no shim.
 - D2 Request fields diverge in both directions. On `DistanceRequest`, FCL's
      `distance_tolerance` and `gjk_solver_type` have no Coal counterpart
      (Coal's accuracy knob is `gjk_tolerance`), and Coal deprecates
      `enable_nearest_points` because it always computes nearest points. On
      `CollisionRequest`, both libraries have `gjk_tolerance`, but only FCL has
      `gjk_solver_type`. Conversely, Coal's requests (via their common
      `QueryRequest` base) have `collision_distance_threshold`, which FCL
      lacks. Hence the Configure*Request() statics.
 - D3 Contact sign convention. FCL's `Contact::penetration_depth` is a positive
      depth; Coal's is a signed distance, negative when the shapes overlap.
      Drake wants a positive overlap. Hence ContactDepth().
 - D4 Convex hull representation. FCL's `Convex` consumes Drake's
      PolygonSurfaceMesh face encoding directly; Coal's needs the faces
      fan-triangulated into `Triangle32`, and its constructor takes a different
      argument list (including the face count, which for Coal is the number
      of triangles rather than the number of polygons). Hence FaceData and
      MakeFaces()/MakeConvex(). They are separate so that a caller can convert
      a hull's faces once and share the result among several Convex instances
      (e.g., scaled copies of one hull).
 - D5 Broadphase callback protocol. FCL takes a function pointer plus an opaque
      `void* cdata`; Coal takes a subclass of CollisionCallBackBase /
      DistanceCallBackBase. Drake's narrowphase callbacks keep the FCL-style
      free-function signature and the Coal policy adapts them. Hence the
      Collide()/Distance() broadphase overloads.
 - D6 The NODE_TYPE enumerator sets differ. Coal adds GEOM_CONVEX16, HF_AABB
      and HF_OBBRSS, makes GEOM_CONVEX an alias for GEOM_CONVEX32, and orders
      the enumerators differently. An exhaustive switch therefore cannot be
      shared. Hence Classify(), which maps the library's node type onto the
      backend-independent ShapeKind that shared code switches on instead.
 - D7 Transform types differ. FCL's `setTransform()` and free functions take an
      `Eigen::Isometry3d`; Coal has its own `Transform3s`. Hence Transform and
      ToTransform()/FromTransform().

 The policy interface is structural: it contains only the members used by
 backend-independent proximity code (including its test utilities), with no
 separate base class or interface declaration to keep synchronized. */
struct FclBackend {
  /* Identifies this policy; see collision_backend.h. */
  static constexpr CollisionBackend kId = CollisionBackend::kFcl;

  using Object = fcl::CollisionObjectd;

  /* The signatures Drake's narrowphase callbacks present to the broadphase
   (see D5).  */
  using CollisionFunction = bool (*)(Object*, Object*, void*);
  using DistanceFunction = bool (*)(Object*, Object*, void*, double&);

  using Geometry = fcl::CollisionGeometryd;
  using NodeType = fcl::NODE_TYPE;
  using Transform = Eigen::Isometry3d;

  using Box = fcl::Boxd;
  using Capsule = fcl::Capsuled;
  using Convex = fcl::Convexd;
  using Cylinder = fcl::Cylinderd;
  using Ellipsoid = fcl::Ellipsoidd;
  using Halfspace = fcl::Halfspaced;
  using Sphere = fcl::Sphered;

  /* The common base of the primitive shape types, which the engine holds
   while reifying. */
  using ShapeBase = fcl::ShapeBased;

  /* The per-face data a Convex is built from (see D4). FCL consumes Drake's
   PolygonSurfaceMesh encoding -- [count, v0, v1, ..., count, ...] -- as is. */
  using FaceData = std::vector<int>;

  using CollisionRequest = fcl::CollisionRequestd;
  using CollisionResult = fcl::CollisionResultd;
  using DistanceRequest = fcl::DistanceRequestd;
  using DistanceResult = fcl::DistanceResultd;
  using Contact = fcl::Contactd;
  using Broadphase = fcl::DynamicAABBTreeCollisionManager<double>;

  /* Configures a request asking only whether two geometries collide -- no
   contact data (see D2).

   NOTE: As of 5/1/2018 the GJK implementation of Libccd appears to be
   superior to FCL's "independent" implementation. Furthermore, libccd
   appears to behave badly if its gjk tolerance is much tighter than
   2e-12. Until this changes, we explicitly specify these parameters rather
   than relying on FCL's defaults.  */
  static void ConfigureHasCollisionRequest(CollisionRequest* request) {
    request->num_max_contacts = 1;
    request->enable_contact = false;
    request->gjk_tolerance = 2e-12;
    request->gjk_solver_type = fcl::GJKSolverType::GST_LIBCCD;
  }

  /* Configures a request for a single contact, with contact data (see D2).
   See ConfigureHasCollisionRequest() for the note on the GJK solver.  */
  static void ConfigurePenetrationRequest(CollisionRequest* request) {
    request->num_max_contacts = 1;
    request->enable_contact = true;
    request->gjk_tolerance = 2e-12;
    request->gjk_solver_type = fcl::GJKSolverType::GST_LIBCCD;
  }

  /* Returns the contact's penetration depth as Drake defines it: positive
   when the geometries overlap (see D3). FCL already reports it that way.  */
  static double ContactDepth(const Contact& contact) {
    return contact.penetration_depth;
  }

  /* Configures a request for a signed-distance query that reports witness
   points, with `tol` governing the accuracy of the separated-distance answer
   (see D2).  */
  static void ConfigureSignedDistanceRequest(DistanceRequest* request,
                                             double tol) {
    request->enable_nearest_points = true;
    request->enable_signed_distance = true;
    request->distance_tolerance = tol;
    request->gjk_solver_type = fcl::GJKSolverType::GST_LIBCCD;
  }

  /* Performs a narrowphase distance query between two geometries at the given
   poses. Results are expressed in whatever frame the poses are measured in.
   */
  static void Distance(const Geometry* a, const Transform& X_WA,
                       const Geometry* b, const Transform& X_WB,
                       const DistanceRequest& request, DistanceResult* result) {
    fcl::distance(a, X_WA, b, X_WB, request, *result);
  }

  /* Performs narrowphase collision between two objects. Any contact positions
   in `result` are measured from a's origin, not the world origin.  */
  static void CollidePair(const Object* a, const Object* b,
                          const CollisionRequest& request,
                          CollisionResult* result) {
    // Frame S is W shifted to Ao. For nearby shapes far from Wo, this keeps
    // FCL's coordinates small (#25411). We edit FCL's transforms directly,
    // since converting to RigidTransform and back is slow compared to this
    // query.
    const Transform& X_WA = a->getTransform();
    const Transform& X_WB = b->getTransform();
    Transform X_SA = X_WA;
    X_SA.translation().setZero();
    Transform X_SB = X_WB;
    X_SB.translation() -= X_WA.translation();
    fcl::collide(a->collisionGeometry().get(), X_SA,
                 b->collisionGeometry().get(), X_SB, request, *result);
  }

  /* @name Broadphase traversal (see D5)

   Drake's narrowphase callbacks are free functions taking an opaque
   `void* data`, which is FCL's protocol; Coal instead wants a callback
   object, so its policy adapts. These overloads also absorb the libraries'
   inconsistent use of `const`: the broadphase structures do not change
   during a query, but are nevertheless declared non-const.  */
  //@{
  static void Collide(const Broadphase& tree, void* data,
                      CollisionFunction callback) {
    const_cast<Broadphase&>(tree).collide(data, callback);
  }

  static void Collide(const Broadphase& tree1, const Broadphase& tree2,
                      void* data, CollisionFunction callback) {
    const_cast<Broadphase&>(tree1).collide(const_cast<Broadphase*>(&tree2),
                                           data, callback);
  }

  static void Distance(const Broadphase& tree, void* data,
                       DistanceFunction callback) {
    const_cast<Broadphase&>(tree).distance(data, callback);
  }

  static void Distance(const Broadphase& tree, Object* object, void* data,
                       DistanceFunction callback) {
    const_cast<Broadphase&>(tree).distance(object, data, callback);
  }

  static void Distance(const Broadphase& tree1, const Broadphase& tree2,
                       void* data, DistanceFunction callback) {
    const_cast<Broadphase&>(tree1).distance(const_cast<Broadphase*>(&tree2),
                                            data, callback);
  }
  //@}

  /* Converts a Drake pose into the transform type the library's API consumes.
   */
  static Transform ToTransform(const math::RigidTransformd& X_AB) {
    return X_AB.GetAsIsometry3();
  }

  /* Converts a transform from the library's API back into a Drake pose; the
   inverse of ToTransform(). */
  static math::RigidTransformd FromTransform(const Transform& X_AB) {
    return math::RigidTransformd(X_AB);
  }

  /* Converts the faces of a convex PolygonSurfaceMesh, given in that class's
   flat encoding, into the face data a Convex requires (see D4). FCL stores
   polygons directly, so this is the identity. */
  static FaceData MakeFaces(const std::vector<int>& face_data) {
    return face_data;
  }

  /* Constructs a convex hull geometry from its vertices and the face data
   produced by MakeFaces(). Any counts the library's constructor requires are
   derived from the arguments (see D4).
   @pre `faces` was produced by MakeFaces() and references only indices into
        `vertices`. */
  static std::shared_ptr<Convex> MakeConvex(
      std::shared_ptr<std::vector<Vector3<double>>> vertices,
      std::shared_ptr<FaceData> faces);

  /* Maps the library's node type onto the backend-independent ShapeKind that
   shared code switches on (see D6).

   Drake only ever registers the seven geometry types that ShapeKind names;
   every other node type the library can represent -- cones, planes, octrees,
   triangles and the bounding-volume types -- reports kUnsupported. Note in
   particular that Drake's Mesh and Convex shapes are both represented as
   convex hulls, and so report kConvex. Neither GEOM_TRIANGLE (FCL's
   single-triangle shape, TriangleP) nor a BVH of triangles (whose node type is
   one of the BV_* values) is something Drake creates.  */
  static ShapeKind Classify(NodeType node_type);

  /* @name Shape accessors (see D1)

   The libraries spell these differently -- FCL stores a box's full extent and
   a capsule's/cylinder's full length, Coal stores the halves -- so shared code
   goes through these rather than touching members directly.  */
  //@{
  static Eigen::Vector3d half_extents(const Box& box) { return box.side / 2.0; }
  static double radius(const Capsule& capsule) { return capsule.radius; }
  static double half_length(const Capsule& capsule) { return capsule.lz / 2.0; }
  static double radius(const Cylinder& cylinder) { return cylinder.radius; }
  static double half_length(const Cylinder& cylinder) {
    return cylinder.lz / 2.0;
  }
  static double radius(const Sphere& sphere) { return sphere.radius; }
  static const Eigen::Vector3d& radii(const Ellipsoid& ellipsoid) {
    return ellipsoid.radii;
  }
  static const Eigen::Vector3d& normal(const Halfspace& halfspace) {
    return halfspace.n;
  }
  static double offset(const Halfspace& halfspace) { return halfspace.d; }
  //@}
};

// clang-format off
}  // namespace internal
// clang-format on
}  // namespace geometry
}  // namespace drake
