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
/// Analytical two-bone IK for a root, two bone lengths and a target position.
///
/// The chain bends in the XY plane toward the target. Targets outside the reachable annulus are
/// clamped to the nearest reachable distance. Returns `(joint, end_effector)`, where `joint` is the
/// elbow position; `z` is preserved from `root`.
///
/// - `root` — anchor position of the first bone.
/// - `l1` — length of the first bone.
/// - `l2` — length of the second bone.
/// - `target` — desired end-effector position.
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
/// Forward And Backward Reaching Inverse Kinematics solver.
///
/// - `tol` — stop when the end effector is within this distance of the target.
#derive(Eq, Debug)
pub(all) struct FabrikSolver {
  tol : Double
}

///|
/// Creates a FABRIK solver.
///
/// - `tol` — convergence tolerance in rig units; defaults to `1.0e-5`.
pub fn FabrikSolver::new(tol~ : Double = 1.0e-5) -> FabrikSolver {
  { tol, }
}

///|
pub impl @spec.IkSolver for FabrikSolver with fn solve(
  self,
  joints,
  target,
  max_iter,
) {
  let n = joints.length()
  if n < 2 {
    return joints.copy()
  }
  let pts = joints.copy()
  let lengths : Array[Double] = []
  let mut total_len = 0.0
  for i = 0; i < n - 1; i = i + 1 {
    let l = dist3(pts[i], pts[i + 1])
    lengths.push(l)
    total_len += l
  }
  let origin = pts[0]
  if dist3(origin, target) >= total_len {
    for i = 0; i < n - 1; i = i + 1 {
      let d = dist3(pts[i], target)
      let r = if d > 1.0e-12 { lengths[i] / d } else { 0.0 }
      pts[i + 1] = (
        pts[i].0 + r * (target.0 - pts[i].0),
        pts[i].1 + r * (target.1 - pts[i].1),
        pts[i].2 + r * (target.2 - pts[i].2),
      )
    }
    return pts
  }

  for _it = 0; _it < max_iter; _it = _it + 1 {
    if dist3(pts[n - 1], target) <= self.tol {
      break
    }
    // Forward pass: pull end effector to target
    pts[n - 1] = target
    for i = n - 2; i >= 0; i = i - 1 {
      let d = dist3(pts[i + 1], pts[i])
      let r = if d > 1.0e-12 { lengths[i] / d } else { 0.0 }
      pts[i] = (
        pts[i + 1].0 + r * (pts[i].0 - pts[i + 1].0),
        pts[i + 1].1 + r * (pts[i].1 - pts[i + 1].1),
        pts[i + 1].2 + r * (pts[i].2 - pts[i + 1].2),
      )
    }
    // Backward pass: anchor root to origin
    pts[0] = origin
    for i = 0; i < n - 1; i = i + 1 {
      let d = dist3(pts[i], pts[i + 1])
      let r = if d > 1.0e-12 { lengths[i] / d } else { 0.0 }
      pts[i + 1] = (
        pts[i].0 + r * (pts[i + 1].0 - pts[i].0),
        pts[i].1 + r * (pts[i + 1].1 - pts[i].1),
        pts[i].2 + r * (pts[i + 1].2 - pts[i].2),
      )
    }
  }
  pts
}

///|
/// Cyclic Coordinate Descent solver.
///
/// - `tol` — stop when the end effector is within this distance of the target.
#derive(Eq, Debug)
pub(all) struct CcdSolver {
  tol : Double
}

///|
/// Creates a CCD solver.
///
/// - `tol` — convergence tolerance in rig units; defaults to `1.0e-4`.
pub fn CcdSolver::new(tol~ : Double = 1.0e-4) -> CcdSolver {
  { tol, }
}

///|
pub impl @spec.IkSolver for CcdSolver with fn solve(
  self,
  joints,
  target,
  max_iter,
) {
  let n = joints.length()
  if n < 2 {
    return joints.copy()
  }
  let pts = joints.copy()
  for _it = 0; _it < max_iter; _it = _it + 1 {
    if dist3(pts[n - 1], target) <= self.tol {
      break
    }
    for i = n - 2; i >= 0; i = i - 1 {
      let end = pts[n - 1]
      let ex = end.0 - pts[i].0
      let ey = end.1 - pts[i].1
      let tx = target.0 - pts[i].0
      let ty = target.1 - pts[i].1
      let a_end = @math.atan2(ey, ex)
      let a_tgt = @math.atan2(ty, tx)
      let ang = a_tgt - a_end
      let c = @math.cos(ang)
      let s = @math.sin(ang)
      for j = i + 1; j < n; j = j + 1 {
        let rx = pts[j].0 - pts[i].0
        let ry = pts[j].1 - pts[i].1
        pts[j] = (
          pts[i].0 + rx * c - ry * s,
          pts[i].1 + rx * s + ry * c,
          pts[j].2,
        )
      }
    }
  }
  pts
}
