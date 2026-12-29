///|
/// A full 3D TRS transform with translation, unit rotation quaternion and non-uniform scale.
///
/// - `px`, `py`, `pz` — translation in rig units; for 2D rigs keep `z` at `0.0`.
/// - `qx`, `qy`, `qz`, `qw` — unit rotation quaternion; identity is `(0, 0, 0, 1)`.
/// - `sx`, `sy`, `sz` — scale factors; identity is `(1, 1, 1)`.
#derive(Eq, Debug)
pub(all) struct Transform {
  px : Double
  py : Double
  pz : Double
  qx : Double
  qy : Double
  qz : Double
  qw : Double
  sx : Double
  sy : Double
  sz : Double
}

///|
/// Returns the identity transform: zero translation, identity quaternion and unit scale.
pub fn Transform::identity() -> Transform {
  {
    px: 0.0,
    py: 0.0,
    pz: 0.0,
    qx: 0.0,
    qy: 0.0,
    qz: 0.0,
    qw: 1.0,
    sx: 1.0,
    sy: 1.0,
    sz: 1.0,
  }
}

///|
/// Returns a transform with the given translation, identity rotation and unit scale.
///
/// - `px`, `py`, `pz` — translation components in rig units.
pub fn Transform::from_pos(px : Double, py : Double, pz : Double) -> Transform {
  { px, py, pz, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, sx: 1.0, sy: 1.0, sz: 1.0, }
}

///|
/// Returns a transform with translation and rotation quaternion and unit scale.
pub fn Transform::from_pos_rot(
  px : Double,
  py : Double,
  pz : Double,
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
) -> Transform {
  { px, py, pz, qx, qy, qz, qw, sx: 1.0, sy: 1.0, sz: 1.0, }
}

///|
/// Returns a transform with full translation, rotation quaternion and non-uniform scale.
pub fn Transform::from_trs(
  pos : @moonmath.Vec3,
  rot : @moonmath.Quat,
  scale : @moonmath.Vec3,
) -> Transform {
  {
    px: pos.x.to_double(),
    py: pos.y.to_double(),
    pz: pos.z.to_double(),
    qx: rot.x.to_double(),
    qy: rot.y.to_double(),
    qz: rot.z.to_double(),
    qw: rot.w.to_double(),
    sx: scale.x.to_double(),
    sy: scale.y.to_double(),
    sz: scale.z.to_double(),
  }
}

///|
/// Converts a `@moonmath.Trs` into a `Transform`.
pub fn Transform::from_math_trs(trs : @moonmath.Trs) -> Transform {
  Transform::from_trs(trs.translation, trs.rotation, trs.scale)
}

///|
/// Converts this transform into a `@moonmath.Trs`.
pub fn Transform::to_math_trs(self : Transform) -> @moonmath.Trs {
  @moonmath.Trs::new(self.pos(), self.rot(), self.scale())
}

///|
/// Converts a `@moonmath.DualQuat` into a rigid `Transform` with unit scale.
pub fn Transform::from_dual_quat(dq : @moonmath.DualQuat) -> Transform {
  let t = dq.translation()
  let q = dq.rotation()
  Transform::from_trs(t, q, @moonmath.Vec3::new(1.0, 1.0, 1.0))
}

///|
/// Converts this transform's translation and rotation into a `@moonmath.DualQuat`.
pub fn Transform::to_dual_quat(self : Transform) -> @moonmath.DualQuat {
  @moonmath.DualQuat::from_rotation_translation(self.rot(), self.pos())
}

///|
/// Converts a `@moonmath.Mat4` into a `Transform`, or returns `None` if decomposition fails.
pub fn Transform::from_mat4(m : @moonmath.Mat4) -> Transform? {
  match m.to_trs() {
    Some(trs) => Some(Transform::from_math_trs(trs))
    None => None
  }
}

///|
/// Converts this transform into a column-major `@moonmath.Mat4`.
pub fn Transform::to_mat4(self : Transform) -> @moonmath.Mat4 {
  @moonmath.Mat4::from_trs(self.to_math_trs())
}

///|
/// Returns the translation component as a `@moonmath.Vec3`.
pub fn Transform::pos(self : Transform) -> @moonmath.Vec3 {
  @moonmath.Vec3::new(
    Float::from_double(self.px),
    Float::from_double(self.py),
    Float::from_double(self.pz),
  )
}

///|
/// Returns the rotation component as a `@moonmath.Quat`.
pub fn Transform::rot(self : Transform) -> @moonmath.Quat {
  @moonmath.Quat::new(
    Float::from_double(self.qx),
    Float::from_double(self.qy),
    Float::from_double(self.qz),
    Float::from_double(self.qw),
  )
}

///|
/// Returns the scale component as a `@moonmath.Vec3`.
pub fn Transform::scale(self : Transform) -> @moonmath.Vec3 {
  @moonmath.Vec3::new(
    Float::from_double(self.sx),
    Float::from_double(self.sy),
    Float::from_double(self.sz),
  )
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
/// Validates parent-before-child topological ordering and returns `SkelError` on invalid indices.
pub fn Skeleton::try_new(bones : Array[Bone]) -> Skeleton raise SkelError {
  if bones.length() == 0 {
    raise SkelError::EmptySkeleton("skeleton must contain at least one bone")
  }
  for i = 0; i < bones.length(); i = i + 1 {
    let p = bones[i].parent
    if p < -1 || p >= i {
      raise SkelError::InvalidTopology(
        "bone " + i.to_string() + " has invalid parent index " + p.to_string(),
      )
    }
  }
  { bones, }
}

///|
/// Number of bones in the skeleton.
pub fn Skeleton::length(self : Skeleton) -> Int32 {
  self.bones.length()
}

///|
/// Returns the bone at index `idx`.
#alias("_[_]")
pub fn Skeleton::at(self : Skeleton, idx : Int32) -> Bone {
  self.bones[idx]
}

///|
/// Finds a bone index by name, or returns `None` if absent.
pub fn Skeleton::find(self : Skeleton, name : String) -> Int32? {
  for i = 0; i < self.bones.length(); i = i + 1 {
    if self.bones[i].name == name {
      return Some(i)
    }
  }
  None
}

///|
/// Iterates over all bones in skeleton order.
pub fn Skeleton::iter(self : Skeleton) -> Iter[Bone] {
  self.bones.iter()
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
/// Returns a pose initialized to every bone's bind transform.
pub fn Pose::bind(skel : Skeleton) -> Pose {
  let locals : Array[Transform] = []
  for b in skel.bones {
    locals.push(b.local_bind)
  }
  { locals, }
}

///|
/// Per-bone blend weights in `[0, 1]` for layered blending and partial masks.
#derive(Eq, Debug)
pub(all) struct BoneMask {
  weights : Array[Double]
}

///|
/// Creates a mask with uniform weight `value` across `count` bones.
pub fn BoneMask::uniform(count : Int32, value : Double) -> BoneMask {
  let w = if value < 0.0 { 0.0 } else if value > 1.0 { 1.0 } else { value }
  let weights : Array[Double] = []
  for _i = 0; _i < count; _i = _i + 1 {
    weights.push(w)
  }
  { weights, }
}

///|
/// Creates a mask where only `root` and its descendants in `skel` receive weight `1.0`.
pub fn BoneMask::subtree(skel : Skeleton, root : Int32) -> BoneMask {
  let n = skel.bones.length()
  let weights : Array[Double] = []
  for i = 0; i < n; i = i + 1 {
    if i == root {
      weights.push(1.0)
    } else {
      let p = skel.bones[i].parent
      if p >= 0 && p < i && weights[p] > 0.0 {
        weights.push(1.0)
      } else {
        weights.push(0.0)
      }
    }
  }
  { weights, }
}

///|
/// Returns the clamped weight for bone `idx`, defaulting to `1.0` when out of range.
pub fn BoneMask::weight_of(self : BoneMask, idx : Int32) -> Double {
  if idx < 0 || idx >= self.weights.length() {
    1.0
  } else {
    let w = self.weights[idx]
    if w < 0.0 {
      0.0
    } else if w > 1.0 {
      1.0
    } else {
      w
    }
  }
}
