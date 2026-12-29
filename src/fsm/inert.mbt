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
/// Quintic polynomial offset decay satisfying `p(0)=x0`, `p'(0)=v0`, `p(T)=p'(T)=p''(T)=0`.
pub fn quintic_decay(
  x0 : Double,
  v0 : Double,
  t : Double,
  dur : Double,
) -> Double {
  if dur <= 1.0e-12 || t >= dur {
    return 0.0
  }
  if t <= 0.0 {
    return x0
  }
  let s = t / dur
  let s2 = s * s
  let s3 = s2 * s
  let s4 = s3 * s
  let s5 = s4 * s
  let vt = v0 * dur
  // C2 quintic basis: x0*(1 - 10s^3 + 15s^4 - 6s^5) + vt*(s - 6s^3 + 8s^4 - 3s^5)
  x0 * (1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5) +
  vt * (s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5)
}

///|
fn axis_angle_to_quat(
  rx : Double,
  ry : Double,
  rz : Double,
) -> (Double, Double, Double, Double) {
  let ang = (rx * rx + ry * ry + rz * rz).sqrt()
  if ang <= 1.0e-12 {
    return (0.0, 0.0, 0.0, 1.0)
  }
  let half = ang * 0.5
  let s = @math.sin(half) / ang
  (rx * s, ry * s, rz * s, @math.cos(half))
}

///|
fn quat_to_rot_vec(
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
) -> (Double, Double, Double) {
  let mut x = qx
  let mut y = qy
  let mut z = qz
  let mut w = qw
  if w < 0.0 {
    x = -x
    y = -y
    z = -z
    w = -w
  }
  let vlen = (x * x + y * y + z * z).sqrt()
  if vlen <= 1.0e-12 {
    return (0.0, 0.0, 0.0)
  }
  let ang = 2.0 * @math.atan2(vlen, w)
  let s = ang / vlen
  (x * s, y * s, z * s)
}

///|
/// Per-bone inertialization offset state for single-pose Bollo transitions.
#derive(Eq, Debug)
pub(all) struct BoneOffset {
  px0 : Double
  py0 : Double
  pz0 : Double
  pvx : Double
  pvy : Double
  pvz : Double
  rx0 : Double
  ry0 : Double
  rz0 : Double
  rvx : Double
  rvy : Double
  rvz : Double
}

///|
/// Single-pose quintic polynomial inertializer eliminating dual-tree crossfade cost.
#derive(Eq, Debug)
pub(all) struct Inertializer {
  mut elapsed : Double
  mut duration : Double
  offsets : Array[BoneOffset]
}

///|
/// Creates an idle `Inertializer`.
pub fn Inertializer::new() -> Inertializer {
  { elapsed: 0.0, duration: 0.0, offsets: [], }
}

///|
/// Captures position and shortest-arc rotation offsets between `prev_pose` and `next_pose`.
///
/// Optional per-bone velocities can be provided; passing zero velocities gives smooth $C^1$
/// ease-out from rest.
pub fn Inertializer::capture(
  self : Inertializer,
  prev_pose : @spec.Pose,
  next_pose : @spec.Pose,
  duration : Double,
) -> Unit {
  self.elapsed = 0.0
  self.duration = if duration > 1.0e-6 { duration } else { 1.0e-6 }
  self.offsets.clear()
  let n = if prev_pose.locals.length() < next_pose.locals.length() {
    prev_pose.locals.length()
  } else {
    next_pose.locals.length()
  }
  for i = 0; i < n; i = i + 1 {
    let a = prev_pose.locals[i]
    let b = next_pose.locals[i]
    // delta_q = a * conj(b)
    let (dqx, dqy, dqz, dqw) = quat_mul(
      a.qx,
      a.qy,
      a.qz,
      a.qw,
      -b.qx,
      -b.qy,
      -b.qz,
      b.qw,
    )
    let (rx0, ry0, rz0) = quat_to_rot_vec(dqx, dqy, dqz, dqw)
    self.offsets.push({
      px0: a.px - b.px,
      py0: a.py - b.py,
      pz0: a.pz - b.pz,
      pvx: 0.0,
      pvy: 0.0,
      pvz: 0.0,
      rx0,
      ry0,
      rz0,
      rvx: 0.0,
      rvy: 0.0,
      rvz: 0.0,
    })
  }
}

///|
/// Advances the inertializer timer by `dt` seconds.
pub fn Inertializer::step(self : Inertializer, dt : Double) -> Unit {
  if self.is_active() {
    self.elapsed += dt
  }
}

///|
/// Returns `true` while an inertialized transition is still decaying.
pub fn Inertializer::is_active(self : Inertializer) -> Bool {
  self.duration > 0.0 && self.elapsed < self.duration
}

///|
/// Applies the decaying inertialization offsets onto a single target `pose`.
pub fn Inertializer::apply(
  self : Inertializer,
  pose : @spec.Pose,
) -> @spec.Pose {
  if !self.is_active() || self.offsets.length() == 0 {
    return pose
  }
  let locals : Array[@spec.Transform] = []
  let t = self.elapsed
  let d = self.duration
  for i = 0; i < pose.locals.length(); i = i + 1 {
    let b = pose.locals[i]
    if i >= self.offsets.length() {
      locals.push(b)
      continue
    }
    let o = self.offsets[i]
    let px = b.px + quintic_decay(o.px0, o.pvx, t, d)
    let py = b.py + quintic_decay(o.py0, o.pvy, t, d)
    let pz = b.pz + quintic_decay(o.pz0, o.pvz, t, d)
    let rx = quintic_decay(o.rx0, o.rvx, t, d)
    let ry = quintic_decay(o.ry0, o.rvy, t, d)
    let rz = quintic_decay(o.rz0, o.rvz, t, d)
    let (ox, oy, oz, ow) = axis_angle_to_quat(rx, ry, rz)
    let (qx, qy, qz, qw) = quat_mul(ox, oy, oz, ow, b.qx, b.qy, b.qz, b.qw)
    locals.push({ px, py, pz, qx, qy, qz, qw, sx: b.sx, sy: b.sy, sz: b.sz, })
  }
  { locals, }
}
