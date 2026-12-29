///|
fn dist3(a : (Double, Double, Double), b : (Double, Double, Double)) -> Double {
  let dx = a.0 - b.0
  let dy = a.1 - b.1
  let dz = a.2 - b.2
  (dx * dx + dy * dy + dz * dz).sqrt()
}

///|
fn clamp_unit(v : Double) -> Double {
  if v < -1.0 {
    -1.0
  } else if v > 1.0 {
    1.0
  } else {
    v
  }
}

///|
fn dot3(a : (Double, Double, Double), b : (Double, Double, Double)) -> Double {
  a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

///|
fn cross3(
  a : (Double, Double, Double),
  b : (Double, Double, Double),
) -> (Double, Double, Double) {
  (a.1 * b.2 - a.2 * b.1, a.2 * b.0 - a.0 * b.2, a.0 * b.1 - a.1 * b.0)
}

///|
fn norm3(v : (Double, Double, Double)) -> (Double, Double, Double) {
  let l = (v.0 * v.0 + v.1 * v.1 + v.2 * v.2).sqrt()
  if l > 1.0e-12 {
    (v.0 / l, v.1 / l, v.2 / l)
  } else {
    (0.0, 0.0, 0.0)
  }
}

///|
/// Analytical two-bone IK for a root, two bone lengths and a target position in the XY plane.
///
/// Targets outside the reachable annulus are clamped to the nearest reachable distance. Returns
/// `(joint, end_effector)`, where `joint` is the elbow position; `z` is preserved from `root`.
pub fn solve_two_bone_ik(
  root : (Double, Double, Double),
  l1 : Double,
  l2 : Double,
  target : (Double, Double, Double),
) -> ((Double, Double, Double), (Double, Double, Double)) {
  let dx = target.0 - root.0
  let dy = target.1 - root.1
  let raw_d = (dx * dx + dy * dy).sqrt()
  let min_d = (l1 - l2).abs() + 1.0e-6
  let max_d = l1 + l2 - 1.0e-6
  let d = if raw_d < min_d {
    min_d
  } else if raw_d > max_d {
    max_d
  } else {
    raw_d
  }
  let base_ang = @math.atan2(dy, dx)
  let cos_a = clamp_unit((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d))
  let cos_b = clamp_unit((l2 * l2 + d * d - l1 * l1) / (2.0 * l2 * d))
  let a1 = base_ang - @math.acos(cos_a)
  let a2 = base_ang + @math.acos(cos_b)
  let joint = (root.0 + l1 * @math.cos(a1), root.1 + l1 * @math.sin(a1), root.2)
  let end_eff = (
    joint.0 + l2 * @math.cos(a2),
    joint.1 + l2 * @math.sin(a2),
    root.2,
  )
  (joint, end_eff)
}

///|
/// Analytical 3D two-bone IK with an explicit `pole_target` plane and soft-extension damping.
///
/// The mid joint lies strictly inside the plane spanned by `root`, `target` and `pole_target`, and
/// bone lengths `l1` and `l2` are preserved exactly.
pub fn solve_two_bone_pole(
  root : (Double, Double, Double),
  l1 : Double,
  l2 : Double,
  target : (Double, Double, Double),
  pole_target : (Double, Double, Double),
  soft_lock~ : Double = 0.995,
) -> ((Double, Double, Double), (Double, Double, Double)) {
  let to_t = (target.0 - root.0, target.1 - root.1, target.2 - root.2)
  let raw_d = (to_t.0 * to_t.0 + to_t.1 * to_t.1 + to_t.2 * to_t.2).sqrt()
  let dir = if raw_d > 1.0e-12 {
    (to_t.0 / raw_d, to_t.1 / raw_d, to_t.2 / raw_d)
  } else {
    (1.0, 0.0, 0.0)
  }
  let max_reach = l1 + l2
  let min_reach = (l1 - l2).abs() + 1.0e-6
  let soft_start = max_reach *
    (if soft_lock < 0.5 {
      0.5
    } else if soft_lock > 1.0 {
      1.0
    } else {
      soft_lock
    })
  let mut d = if raw_d < min_reach { min_reach } else { raw_d }
  if d > soft_start && max_reach > soft_start {
    let over = d - soft_start
    let room = max_reach - soft_start
    d = soft_start + room * (1.0 - @math.exp(-over / room))
  }
  if d > max_reach - 1.0e-6 {
    d = max_reach - 1.0e-6
  }

  // Project pole vector perpendicular to dir to construct bend plane
  let to_p = (
    pole_target.0 - root.0,
    pole_target.1 - root.1,
    pole_target.2 - root.2,
  )
  let proj = dot3(to_p, dir)
  let raw_bend = (
    to_p.0 - dir.0 * proj,
    to_p.1 - dir.1 * proj,
    to_p.2 - dir.2 * proj,
  )
  let bend_len = (raw_bend.0 * raw_bend.0 +
  raw_bend.1 * raw_bend.1 +
  raw_bend.2 * raw_bend.2).sqrt()
  let bend = if bend_len > 1.0e-9 {
    (raw_bend.0 / bend_len, raw_bend.1 / bend_len, raw_bend.2 / bend_len)
  } else {
    let up = if dir.1.abs() < 0.9 { (0.0, 1.0, 0.0) } else { (1.0, 0.0, 0.0) }
    norm3(cross3(dir, up))
  }

  let cos_a = clamp_unit((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d))
  let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt()
  let along = l1 * cos_a
  let out = l1 * sin_a
  let joint = (
    root.0 + dir.0 * along + bend.0 * out,
    root.1 + dir.1 * along + bend.1 * out,
    root.2 + dir.2 * along + bend.2 * out,
  )
  let end_eff = (root.0 + dir.0 * d, root.1 + dir.1 * d, root.2 + dir.2 * d)
  (joint, end_eff)
}

///|
fn quat_from_arc(
  from : (Double, Double, Double),
  to : (Double, Double, Double),
) -> (Double, Double, Double, Double) {
  let f = norm3(from)
  let t = norm3(to)
  let d = clamp_unit(dot3(f, t))
  if d > 0.999999 {
    return (0.0, 0.0, 0.0, 1.0)
  }
  if d < -0.999999 {
    let axis = if f.0.abs() < 0.9 {
      norm3(cross3(f, (1.0, 0.0, 0.0)))
    } else {
      norm3(cross3(f, (0.0, 1.0, 0.0)))
    }
    return (axis.0, axis.1, axis.2, 0.0)
  }
  let c = cross3(f, t)
  let qx = c.0
  let qy = c.1
  let qz = c.2
  let qw = 1.0 + d
  let inv = 1.0 / (qx * qx + qy * qy + qz * qz + qw * qw).sqrt()
  (qx * inv, qy * inv, qz * inv, qw * inv)
}

///|
fn quat_mul_ik(
  ax : Double,
  ay : Double,
  az : Double,
  aw : Double,
  bx : Double,
  by : Double,
  bz : Double,
  bw : Double,
) -> (Double, Double, Double, Double) {
  (
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  )
}

///|
/// Aim / LookAt constraint solving one or more weighted bone rotations toward a world target.
#derive(Eq, Debug)
pub(all) struct AimConfig {
  forward : (Double, Double, Double)
  weights : Array[Double]
}

///|
/// Rotates each bone direction in `positions` toward `target` using fractional weights.
///
/// Returns one delta world quaternion `(qx, qy, qz, qw)` per bone.
pub fn solve_aim_ik(
  positions : Array[(Double, Double, Double)],
  target : (Double, Double, Double),
  cfg : AimConfig,
) -> Array[(Double, Double, Double, Double)] {
  let out : Array[(Double, Double, Double, Double)] = []
  let fwd = norm3(cfg.forward)
  for i = 0; i < positions.length(); i = i + 1 {
    let w = if i < cfg.weights.length() { cfg.weights[i] } else { 0.0 }
    let cw = if w < 0.0 { 0.0 } else if w > 1.0 { 1.0 } else { w }
    let p = positions[i]
    let to_t = norm3((target.0 - p.0, target.1 - p.1, target.2 - p.2))
    if cw <= 1.0e-9 || (to_t.0 == 0.0 && to_t.1 == 0.0 && to_t.2 == 0.0) {
      out.push((0.0, 0.0, 0.0, 1.0))
      continue
    }
    let (qx, qy, qz, qw) = quat_from_arc(fwd, to_t)
    let mut sx = qx * cw
    let mut sy = qy * cw
    let mut sz = qz * cw
    let mut sw = 1.0 + cw * (qw - 1.0)
    let inv = 1.0 / (sx * sx + sy * sy + sz * sz + sw * sw).sqrt()
    sx *= inv
    sy *= inv
    sz *= inv
    sw *= inv
    let _ = quat_mul_ik(0.0, 0.0, 0.0, 1.0, sx, sy, sz, sw)
    out.push((sx, sy, sz, sw))
  }
  out
}
