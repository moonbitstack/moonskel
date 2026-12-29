///|
/// Per-joint angular constraint for iterative chain IK solvers.
#derive(Eq, Debug)
pub(all) enum JointLimit {
  Unconstrained
  /// Limits the outgoing segment to within `max_angle_rad` of the incoming segment direction.
  Cone(Double)
  /// Planar hinge limiting signed bend angle to `[min_rad, max_rad]` in the XY plane.
  Hinge(Double, Double)
}

///|
fn apply_limit(
  parent_dir : (Double, Double, Double),
  seg_dir : (Double, Double, Double),
  limit : JointLimit,
) -> (Double, Double, Double) {
  match limit {
    Unconstrained => seg_dir
    Cone(max_ang) => {
      let pd = norm3(parent_dir)
      let sd = norm3(seg_dir)
      if pd.0 == 0.0 && pd.1 == 0.0 && pd.2 == 0.0 {
        return sd
      }
      let c = clamp_unit(dot3(pd, sd))
      let ang = @math.acos(c)
      if ang <= max_ang {
        return sd
      }
      let perp = norm3((sd.0 - pd.0 * c, sd.1 - pd.1 * c, sd.2 - pd.2 * c))
      let cm = @math.cos(max_ang)
      let sm = @math.sin(max_ang)
      norm3(
        (
          pd.0 * cm + perp.0 * sm,
          pd.1 * cm + perp.1 * sm,
          pd.2 * cm + perp.2 * sm,
        ),
      )
    }
    Hinge(min_a, max_a) => {
      let base = @math.atan2(parent_dir.1, parent_dir.0)
      let cur = @math.atan2(seg_dir.1, seg_dir.0)
      let mut rel = cur - base
      while rel > @math.PI {
        rel -= 2.0 * @math.PI
      }
      while rel < -@math.PI {
        rel += 2.0 * @math.PI
      }
      let clamped = if rel < min_a {
        min_a
      } else if rel > max_a {
        max_a
      } else {
        rel
      }
      let a = base + clamped
      (@math.cos(a), @math.sin(a), 0.0)
    }
  }
}

///|
/// Forward And Backward Reaching Inverse Kinematics solver with optional joint limits.
#derive(Eq, Debug)
pub(all) struct FabrikSolver {
  tol : Double
  limits : Array[JointLimit]
}

///|
/// Creates a FABRIK solver.
///
/// - `tol` — convergence tolerance in rig units; defaults to `1.0e-5`.
/// - `limits` — optional per-joint angular limits; defaults to unconstrained.
pub fn FabrikSolver::new(
  tol~ : Double = 1.0e-5,
  limits~ : Array[JointLimit] = [],
) -> FabrikSolver {
  { tol, limits, }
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
    pts[0] = origin
    for i = 0; i < n - 1; i = i + 1 {
      let raw_dir = (
        pts[i + 1].0 - pts[i].0,
        pts[i + 1].1 - pts[i].1,
        pts[i + 1].2 - pts[i].2,
      )
      let dir = if i > 0 && i < self.limits.length() {
        let pdir = (
          pts[i].0 - pts[i - 1].0,
          pts[i].1 - pts[i - 1].1,
          pts[i].2 - pts[i - 1].2,
        )
        apply_limit(pdir, raw_dir, self.limits[i])
      } else {
        norm3(raw_dir)
      }
      pts[i + 1] = (
        pts[i].0 + dir.0 * lengths[i],
        pts[i].1 + dir.1 * lengths[i],
        pts[i].2 + dir.2 * lengths[i],
      )
    }
  }
  pts
}

///|
/// Cyclic Coordinate Descent solver with optional joint limits.
#derive(Eq, Debug)
pub(all) struct CcdSolver {
  tol : Double
  limits : Array[JointLimit]
}

///|
/// Creates a CCD solver.
///
/// - `tol` — convergence tolerance in rig units; defaults to `1.0e-4`.
/// - `limits` — optional per-joint angular limits; defaults to unconstrained.
pub fn CcdSolver::new(
  tol~ : Double = 1.0e-4,
  limits~ : Array[JointLimit] = [],
) -> CcdSolver {
  { tol, limits, }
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
      let mut ang = a_tgt - a_end
      if i > 0 && i < self.limits.length() {
        match self.limits[i] {
          Hinge(min_a, max_a) => {
            let pdir = (pts[i].0 - pts[i - 1].0, pts[i].1 - pts[i - 1].1)
            let base = @math.atan2(pdir.1, pdir.0)
            let seg = @math.atan2(
              pts[i + 1].1 - pts[i].1,
              pts[i + 1].0 - pts[i].0,
            )
            let mut next_rel = seg + ang - base
            while next_rel > @math.PI {
              next_rel -= 2.0 * @math.PI
            }
            while next_rel < -@math.PI {
              next_rel += 2.0 * @math.PI
            }
            let clamped = if next_rel < min_a {
              min_a
            } else if next_rel > max_a {
              max_a
            } else {
              next_rel
            }
            ang = base + clamped - seg
          }
          _ => ()
        }
      }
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
