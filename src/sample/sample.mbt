///|
fn clamp01(t : Double) -> Double {
  if t < 0.0 {
    0.0
  } else if t > 1.0 {
    1.0
  } else {
    t
  }
}

///|
fn quat_mul(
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
fn quat_conj(
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
) -> (Double, Double, Double, Double) {
  (-qx, -qy, -qz, qw)
}

///|
fn quat_rotate_vec(
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
  vx : Double,
  vy : Double,
  vz : Double,
) -> (Double, Double, Double) {
  let tx = 2.0 * (qy * vz - qz * vy)
  let ty = 2.0 * (qz * vx - qx * vz)
  let tz = 2.0 * (qx * vy - qy * vx)
  (
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  )
}

///|
fn quat_angle_diff(
  ax : Double,
  ay : Double,
  az : Double,
  aw : Double,
  bx : Double,
  by : Double,
  bz : Double,
  bw : Double,
) -> Double {
  let mut dot = ax * bx + ay * by + az * bz + aw * bw
  if dot < 0.0 {
    dot = -dot
  }
  if dot > 1.0 {
    dot = 1.0
  }
  2.0 * @math.acos(dot)
}

///|
/// Spherical linear interpolation between two rotation quaternions.
///
/// - `ax`, `ay`, `az`, `aw` — first unit quaternion.
/// - `bx`, `by`, `bz`, `bw` — second unit quaternion.
/// - `t` — blend factor, clamped to `[0, 1]`.
///
/// Returns the normalized interpolated quaternion `(x, y, z, w)`. Nearly parallel quaternions fall
/// back to normalized linear interpolation.
pub fn slerp(
  ax : Double,
  ay : Double,
  az : Double,
  aw : Double,
  bx : Double,
  by : Double,
  bz : Double,
  bw : Double,
  t : Double,
) -> (Double, Double, Double, Double) {
  let alpha = clamp01(t)
  let mut dot = ax * bx + ay * by + az * bz + aw * bw
  let mut tx = bx
  let mut ty = by
  let mut tz = bz
  let mut tw = bw
  if dot < 0.0 {
    dot = -dot
    tx = -tx
    ty = -ty
    tz = -tz
    tw = -tw
  }
  if dot > 0.9995 {
    let rx = ax + alpha * (tx - ax)
    let ry = ay + alpha * (ty - ay)
    let rz = az + alpha * (tz - az)
    let rw = aw + alpha * (tw - aw)
    let inv = 1.0 / (rx * rx + ry * ry + rz * rz + rw * rw).sqrt()
    return (rx * inv, ry * inv, rz * inv, rw * inv)
  }
  let theta0 = @math.acos(dot)
  let theta = theta0 * alpha
  let sin0 = @math.sin(theta0)
  let sin_t = @math.sin(theta)
  let s0 = @math.cos(theta) - dot * sin_t / sin0
  let s1 = sin_t / sin0
  (s0 * ax + s1 * tx, s0 * ay + s1 * ty, s0 * az + s1 * tz, s0 * aw + s1 * tw)
}

///|
/// Blends two transforms: translation and scale linearly, rotation by quaternion SLERP.
///
/// - `a` — transform at weight `0`.
/// - `b` — transform at weight `1`.
/// - `t` — blend factor, clamped to `[0, 1]`.
pub fn blend_transform(
  a : @spec.Transform,
  b : @spec.Transform,
  t : Double,
) -> @spec.Transform {
  let alpha = clamp01(t)
  let (qx, qy, qz, qw) = slerp(
    a.qx,
    a.qy,
    a.qz,
    a.qw,
    b.qx,
    b.qy,
    b.qz,
    b.qw,
    alpha,
  )
  {
    px: a.px + alpha * (b.px - a.px),
    py: a.py + alpha * (b.py - a.py),
    pz: a.pz + alpha * (b.pz - a.pz),
    qx,
    qy,
    qz,
    qw,
    sx: a.sx + alpha * (b.sx - a.sx),
    sy: a.sy + alpha * (b.sy - a.sy),
    sz: a.sz + alpha * (b.sz - a.sz),
  }
}

///|
/// Blends two poses transform by transform using `blend_transform`.
///
/// The result has as many locals as the shorter of the two poses; each local blends translation
/// linearly and rotation by SLERP with the same weight.
pub fn blend_poses(a : @spec.Pose, b : @spec.Pose, t : Double) -> @spec.Pose {
  let n = if a.locals.length() < b.locals.length() {
    a.locals.length()
  } else {
    b.locals.length()
  }
  let out : Array[@spec.Transform] = []
  for i = 0; i < n; i = i + 1 {
    out.push(blend_transform(a.locals[i], b.locals[i], t))
  }
  { locals: out, }
}

///|
/// Samples a clip at `time` seconds and returns a full local pose.
///
/// Every bone starts at its bind transform and is then driven by the two keyframes that bracket
/// `time` for that bone, mixed with `blend_transform`. Before the first keyframe the earliest one is
/// used; after the last keyframe the latest one is used.
pub fn sample_clip(
  skel : @spec.Skeleton,
  clip : @spec.Clip,
  time : Double,
) -> @spec.Pose {
  let locals : Array[@spec.Transform] = []
  for b in skel.bones {
    locals.push(b.local_bind)
  }
  for i = 0; i < skel.bones.length(); i = i + 1 {
    let mut prev : @spec.Keyframe? = None
    let mut next : @spec.Keyframe? = None
    for kf in clip.keyframes {
      if kf.bone_idx == i {
        if kf.time <= time {
          prev = Some(kf)
        } else if next is None {
          next = Some(kf)
        }
      }
    }
    match (prev, next) {
      (Some(p), Some(n)) => {
        let dt = n.time - p.time
        let alpha = if dt > 1.0e-12 { (time - p.time) / dt } else { 0.0 }
        locals[i] = blend_transform(p.local_xform, n.local_xform, alpha)
      }
      (Some(p), None) => locals[i] = p.local_xform
      (None, Some(n)) => locals[i] = n.local_xform
      (None, None) => ()
    }
  }
  { locals, }
}

///|
/// Extracted root-bone motion delta between two clip times.
#derive(Eq, Debug)
pub(all) struct RootMotion {
  dx : Double
  dy : Double
  dz : Double
  dyaw : Double
}

///|
fn quat_yaw(qx : Double, qy : Double, qz : Double, qw : Double) -> Double {
  @math.atan2(2.0 * (qw * qy + qx * qz), 1.0 - 2.0 * (qy * qy + qz * qz))
}

///|
fn wrap_angle(a : Double) -> Double {
  let mut r = a
  while r > @math.PI {
    r -= 2.0 * @math.PI
  }
  while r < -@math.PI {
    r += 2.0 * @math.PI
  }
  r
}

///|
/// Extracts root-bone translation and yaw delta from `t0` to `t1`, handling loop wrap-around.
pub fn extract_root_motion(
  skel : @spec.Skeleton,
  clip : @spec.Clip,
  t0 : Double,
  t1 : Double,
  looping~ : Bool = true,
) -> RootMotion {
  if skel.bones.length() == 0 || clip.duration <= 1.0e-12 {
    return { dx: 0.0, dy: 0.0, dz: 0.0, dyaw: 0.0, }
  }
  let p0 = sample_clip(skel, clip, t0).locals[0]
  if looping && t1 < t0 {
    let p_end = sample_clip(skel, clip, clip.duration).locals[0]
    let p_beg = sample_clip(skel, clip, 0.0).locals[0]
    let p1 = sample_clip(skel, clip, t1).locals[0]
    {
      dx: p_end.px - p0.px + (p1.px - p_beg.px),
      dy: p_end.py - p0.py + (p1.py - p_beg.py),
      dz: p_end.pz - p0.pz + (p1.pz - p_beg.pz),
      dyaw: wrap_angle(
        quat_yaw(p_end.qx, p_end.qy, p_end.qz, p_end.qw) -
        quat_yaw(p0.qx, p0.qy, p0.qz, p0.qw) +
        (
          quat_yaw(p1.qx, p1.qy, p1.qz, p1.qw) -
          quat_yaw(p_beg.qx, p_beg.qy, p_beg.qz, p_beg.qw)
        ),
      ),
    }
  } else {
    let p1 = sample_clip(skel, clip, t1).locals[0]
    {
      dx: p1.px - p0.px,
      dy: p1.py - p0.py,
      dz: p1.pz - p0.pz,
      dyaw: wrap_angle(
        quat_yaw(p1.qx, p1.qy, p1.qz, p1.qw) -
        quat_yaw(p0.qx, p0.qy, p0.qz, p0.qw),
      ),
    }
  }
}

///|
/// A minimal animation state machine that blends from the current state to a target state over time.
///
/// - `current` — active state name.
/// - `target` — state being blended to, if any.
/// - `blend_time` — duration of the active transition in seconds.
/// - `elapsed` — time spent in the active transition in seconds.
#derive(Eq, Debug)
pub(all) struct AnimStateMachine {
  mut current : String
  mut target : String?
  mut blend_time : Double
  mut elapsed : Double
}

///|
/// Creates a state machine resting in `initial` with a `0.2` second default blend time.
pub fn AnimStateMachine::new(initial : String) -> AnimStateMachine {
  { current: initial, target: None, blend_time: 0.2, elapsed: 0.0, }
}

///|
/// Starts a transition to `next_state` over `duration` seconds.
pub fn AnimStateMachine::transition(
  self : AnimStateMachine,
  next_state : String,
  duration : Double,
) -> Unit {
  if self.current != next_state {
    self.target = Some(next_state)
    self.blend_time = if duration > 1.0e-6 { duration } else { 1.0e-6 }
    self.elapsed = 0.0
  }
}

///|
/// Advances the active transition by `dt` seconds.
pub fn AnimStateMachine::step(self : AnimStateMachine, dt : Double) -> Double {
  match self.target {
    None => 0.0
    Some(tgt) => {
      self.elapsed += dt
      let w = self.elapsed / self.blend_time
      if w >= 1.0 {
        self.current = tgt
        self.target = None
        self.elapsed = 0.0
        1.0
      } else {
        w
      }
    }
  }
}
