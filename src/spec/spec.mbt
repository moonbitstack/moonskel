///|
/// A translation and rotation in 3D space.
///
/// - `px`, `py`, `pz` — translation in rig units; for 2D rigs keep `z` at `0.0`.
/// - `qx`, `qy`, `qz`, `qw` — unit rotation quaternion; identity is `(0, 0, 0, 1)`.
#derive(Eq, Debug)
pub(all) struct Transform {
  px : Double
  py : Double
  pz : Double
  qx : Double
  qy : Double
  qz : Double
  qw : Double
}

///|
/// Returns the identity transform: zero translation and the identity quaternion.
pub fn Transform::identity() -> Transform {
  { px: 0.0, py: 0.0, pz: 0.0, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, }
}

///|
/// Returns a transform with the given translation and the identity quaternion.
///
/// - `px`, `py`, `pz` — translation components in rig units.
pub fn Transform::from_pos(px : Double, py : Double, pz : Double) -> Transform {
  { px, py, pz, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, }
}

///|
/// One bone of a skeleton, stored in parent-before-child order.
///
/// - `name` — readable identifier of the bone.
/// - `parent` — index of the parent bone, or `-1` for a root.
/// - `local_bind` — rest pose transform relative to the parent.
#derive(Eq, Debug)
pub(all) struct Bone {
  name : String
  parent : Int32
  local_bind : Transform
}

///|
/// A skeleton: bones in parent-before-child order, so a parent index is always smaller than the
/// index of its children.
#derive(Eq, Debug)
pub(all) struct Skeleton {
  bones : Array[Bone]
}

///|
/// Creates a skeleton from `bones`, which must list every parent before its children.
pub fn Skeleton::new(bones : Array[Bone]) -> Skeleton {
  { bones, }
}

///|
/// A keyframe of a clip, targeting one bone.
///
/// - `time` — keyframe time in seconds, within the clip duration.
/// - `bone_idx` — index of the animated bone in its skeleton.
/// - `local_xform` — local transform of the bone at this keyframe.
#derive(Eq, Debug)
pub(all) struct Keyframe {
  time : Double
  bone_idx : Int32
  local_xform : Transform
}

///|
/// A named animation clip.
///
/// - `name` — clip name, used by state machines and UI labels.
/// - `duration` — clip length in seconds.
/// - `keyframes` — keyframes for all animated bones.
#derive(Eq, Debug)
pub(all) struct Clip {
  name : String
  duration : Double
  keyframes : Array[Keyframe]
}

///|
/// A pose: one local transform per bone, in skeleton order.
#derive(Eq, Debug)
pub(all) struct Pose {
  locals : Array[Transform]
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
