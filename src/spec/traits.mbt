///|
/// Error category for structured handling across callers.
#derive(Eq, Debug)
pub(all) enum SkelErrorKind {
  Refused
  Invalid
  Range
  Format
}

///|
/// Structured error type raised by skeleton validation, retargeting and asset loading.
#derive(Debug)
pub(all) suberror SkelError {
  EmptySkeleton(String)
  InvalidTopology(String)
  BoneOutOfRange(String)
  InvalidWeight(String)
  ParseError(String)
}

///|
/// Classifies a `SkelError` into a stable `SkelErrorKind`.
pub fn SkelError::kind(self : SkelError) -> SkelErrorKind {
  match self {
    EmptySkeleton(_) => SkelErrorKind::Refused
    InvalidTopology(_) => SkelErrorKind::Refused
    BoneOutOfRange(_) => SkelErrorKind::Range
    InvalidWeight(_) => SkelErrorKind::Invalid
    ParseError(_) => SkelErrorKind::Format
  }
}

///|
/// Raycast hit sample returned by a `GroundCast` backend.
#derive(Eq, Debug)
pub(all) struct GroundHit {
  height : Double
  nx : Double
  ny : Double
  nz : Double
}

///|
/// Open trait for iterative inverse-kinematics solvers.
///
/// `solve` receives the joint positions (root first), the target position and a maximum iteration
/// count, and returns the solved joint positions in the same order. The root stays anchored.
pub(open) trait IkSolver {
  fn solve(
    Self,
    Array[(Double, Double, Double)],
    (Double, Double, Double),
    Int32,
  ) -> Array[(Double, Double, Double)]
}

///|
/// Open trait for custom procedural or learned animation blend nodes.
///
/// `evaluate` produces a local `Pose` for the supplied `Skeleton` at local time `time` seconds.
pub(open) trait BlendNode {
  fn evaluate(Self, Skeleton, Double) -> Pose
}

///|
/// Open dependency-inversion trait for ground raycasting used by foot-planting IK.
///
/// `cast_down` traces vertically downward from `(x, y, z)` up to `max_dist` units and returns the
/// contact height and surface normal when ground is hit.
pub(open) trait GroundCast {
  fn cast_down(Self, Double, Double, Double, Double) -> GroundHit?
}
