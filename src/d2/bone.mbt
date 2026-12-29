///|
/// A planar bone for 2D rigs with optional non-uniform scale and shear.
///
/// - `name` — readable identifier of the bone.
/// - `parent` — index of the parent bone, or `-1` for a root.
/// - `length` — bone length in rig units.
/// - `angle_rad` — local rotation relative to the parent, in radians.
/// - `sx`, `sy` — local scale factors; defaults to `1.0`.
/// - `shear_x`, `shear_y` — local skew factors; defaults to `0.0`.
#derive(Eq, Debug)
pub(all) struct Bone2D {
  name : String
  parent : Int32
  length : Double
  angle_rad : Double
  sx : Double
  sy : Double
  shear_x : Double
  shear_y : Double
}

///|
/// Constructs a rigid planar bone with unit scale and zero shear.
pub fn Bone2D::simple(
  name : String,
  parent : Int32,
  length : Double,
  angle_rad : Double,
) -> Bone2D {
  {
    name,
    parent,
    length,
    angle_rad,
    sx: 1.0,
    sy: 1.0,
    shear_x: 0.0,
    shear_y: 0.0,
  }
}

///|
/// Computes the world-space tip of every bone with planar forward kinematics.
///
/// Bones must be listed parent-before-child. A root starts at the origin with zero inherited angle;
/// each child tip is the parent tip plus its own rotated and scaled `length`.
pub fn fk_2d(bones : Array[Bone2D]) -> Array[(Double, Double)] {
  let tips : Array[(Double, Double)] = []
  let world_ang : Array[Double] = []
  for i = 0; i < bones.length(); i = i + 1 {
    let b = bones[i]
    let (bx, by, pang) = if b.parent < 0 || b.parent >= i {
      (0.0, 0.0, 0.0)
    } else {
      (tips[b.parent].0, tips[b.parent].1, world_ang[b.parent])
    }
    let ang = pang + b.angle_rad
    world_ang.push(ang)
    let lx = b.length * b.sx
    let ly = b.length * b.shear_y
    let c = @math.cos(ang)
    let s = @math.sin(ang)
    tips.push((bx + lx * c - ly * s, by + lx * s + ly * c))
  }
  tips
}

///|
/// Draw-order slot referencing a bone index and an active attachment name.
#derive(Eq, Debug)
pub(all) struct Slot2D {
  name : String
  bone_idx : Int32
  draw_order : Int32
  attachment : String?
}

///|
/// Returns slots sorted by ascending `draw_order`.
pub fn sort_slots(slots : Array[Slot2D]) -> Array[Slot2D] {
  let out = slots.copy()
  out.sort_by((a, b) => a.draw_order.compare(b.draw_order))
  out
}

///|
/// Analytical two-bone IK with the root at the origin of the XY plane.
///
/// - `l1` — length of the first bone.
/// - `l2` — length of the second bone.
/// - `tx` — target x coordinate.
/// - `ty` — target y coordinate.
///
/// Returns `(joint, end_effector)` as 2D points; unreachable targets are clamped.
pub fn two_bone_ik_2d(
  l1 : Double,
  l2 : Double,
  tx : Double,
  ty : Double,
) -> ((Double, Double), (Double, Double)) {
  let (j, e) = @ik.solve_two_bone_ik((0.0, 0.0, 0.0), l1, l2, (tx, ty, 0.0))
  ((j.0, j.1), (e.0, e.1))
}

///|
/// Analytical two-bone 2D IK with explicit bend direction (`bend_sign >= 0` bends counter-clockwise).
pub fn two_bone_ik_2d_dir(
  l1 : Double,
  l2 : Double,
  tx : Double,
  ty : Double,
  bend_sign : Double,
) -> ((Double, Double), (Double, Double)) {
  let raw_d = (tx * tx + ty * ty).sqrt()
  let min_d = (l1 - l2).abs() + 1.0e-6
  let max_d = l1 + l2 - 1.0e-6
  let d = if raw_d < min_d {
    min_d
  } else if raw_d > max_d {
    max_d
  } else {
    raw_d
  }
  let base_ang = @math.atan2(ty, tx)
  let raw_cos_a = (l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)
  let cos_a = if raw_cos_a < -1.0 {
    -1.0
  } else if raw_cos_a > 1.0 {
    1.0
  } else {
    raw_cos_a
  }
  let raw_cos_b = (l2 * l2 + d * d - l1 * l1) / (2.0 * l2 * d)
  let cos_b = if raw_cos_b < -1.0 {
    -1.0
  } else if raw_cos_b > 1.0 {
    1.0
  } else {
    raw_cos_b
  }
  let sign = if bend_sign < 0.0 { -1.0 } else { 1.0 }
  let a1 = base_ang + sign * @math.acos(cos_a)
  let a2 = base_ang - sign * @math.acos(cos_b)
  let j = (l1 * @math.cos(a1), l1 * @math.sin(a1))
  let e = (j.0 + l2 * @math.cos(a2), j.1 + l2 * @math.sin(a2))
  (j, e)
}
