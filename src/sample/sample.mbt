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
/// Blends two transforms: translation linearly and rotation by quaternion SLERP.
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
  }
}

///|
/// Computes world transforms for every bone from a skeleton and local pose transforms.
///
/// Bones are processed in skeleton order; a pose shorter than the skeleton falls back to the bone
/// bind transforms. Returns one world transform per bone.
pub fn forward_kinematics(
  skel : @spec.Skeleton,
  pose : @spec.Pose,
) -> Array[@spec.Transform] {
  let world : Array[@spec.Transform] = []
  for i = 0; i < skel.bones.length(); i = i + 1 {
    let bone = skel.bones[i]
    let loc = if i < pose.locals.length() {
      pose.locals[i]
    } else {
      bone.local_bind
    }
    if bone.parent < 0 || bone.parent >= i {
      world.push(loc)
    } else {
      let p = world[bone.parent]
      let (rx, ry, rz) = quat_rotate_vec(
        p.qx,
        p.qy,
        p.qz,
        p.qw,
        loc.px,
        loc.py,
        loc.pz,
      )
      let (qx, qy, qz, qw) = quat_mul(
        p.qx,
        p.qy,
        p.qz,
        p.qw,
        loc.qx,
        loc.qy,
        loc.qz,
        loc.qw,
      )
      world.push({
        px: p.px + rx,
        py: p.py + ry,
        pz: p.pz + rz,
        qx,
        qy,
        qz,
        qw,
      })
    }
  }
  world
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
/// Dual-Quaternion Skinning (DQS) using `moonmath.DualQuat`.
///
/// Builds a dual quaternion from the rotation and translation of `world_xform`, then transforms `pt`
/// with it. Returns the deformed vertex position.
pub fn dual_quat_skin_point(
  world_xform : @spec.Transform,
  pt : (Double, Double, Double),
) -> (Double, Double, Double) {
  let q = @moonmath.Quat::new(
    Float::from_double(world_xform.qx),
    Float::from_double(world_xform.qy),
    Float::from_double(world_xform.qz),
    Float::from_double(world_xform.qw),
  )
  let t = @moonmath.Vec3::new(
    Float::from_double(world_xform.px),
    Float::from_double(world_xform.py),
    Float::from_double(world_xform.pz),
  )
  let dq = @moonmath.DualQuat::from_rotation_translation(q, t)
  let p = @moonmath.Vec3::new(
    Float::from_double(pt.0),
    Float::from_double(pt.1),
    Float::from_double(pt.2),
  )
  let out = dq.transform_point(p)
  (out.x.to_double(), out.y.to_double(), out.z.to_double())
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
///
/// - `next_state` — state to blend to; ignored when it equals the current state.
/// - `duration` — blend time in seconds, clamped to at least `1.0e-6`.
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
///
/// Returns the blend weight in `[0, 1]`; reaching `1.0` promotes the target to `current` and clears
/// the transition. Returns `0.0` when no transition is active.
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
