///|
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
pub fn Transform::identity() -> Transform {
  { px: 0.0, py: 0.0, pz: 0.0, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, }
}

///|
pub fn Transform::from_pos(px : Double, py : Double, pz : Double) -> Transform {
  { px, py, pz, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, }
}

///|
#derive(Eq, Debug)
pub(all) struct Bone {
  name : String
  parent : Int32
  local_bind : Transform
}

///|
#derive(Eq, Debug)
pub(all) struct Skeleton {
  bones : Array[Bone]
}

///|
pub fn Skeleton::new(bones : Array[Bone]) -> Skeleton {
  { bones, }
}

///|
#derive(Eq, Debug)
pub(all) struct Keyframe {
  time : Double
  bone_idx : Int32
  local_xform : Transform
}

///|
#derive(Eq, Debug)
pub(all) struct Clip {
  name : String
  duration : Double
  keyframes : Array[Keyframe]
}

///|
#derive(Eq, Debug)
pub(all) struct Pose {
  locals : Array[Transform]
}

///|
pub(open) trait IkSolver {
  fn solve(
    Self,
    Array[(Double, Double, Double)],
    (Double, Double, Double),
    Int32,
  ) -> Array[(Double, Double, Double)]
}
