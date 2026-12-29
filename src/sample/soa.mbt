///|
/// Packed 48-bit smallest-three unit quaternion stored inside a `UInt64`.
///
/// Layout: bits `[47:46]` hold the omitted largest-magnitude component index, and three 15-bit
/// signed-biased values occupy bits `[45:31]`, `[30:16]`, `[15:1]`.
pub fn pack_quat48(
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
) -> UInt64 {
  let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt()
  let inv = if norm > 1.0e-12 { 1.0 / norm } else { 1.0 }
  let c = [qx * inv, qy * inv, qz * inv, qw * inv]
  let mut largest = 0
  let mut max_abs = c[0].abs()
  for i = 1; i < 4; i = i + 1 {
    let a = c[i].abs()
    if a > max_abs {
      max_abs = a
      largest = i
    }
  }
  let sign = if c[largest] < 0.0 { -1.0 } else { 1.0 }
  let max_val = 0.7071067811865476
  let mut bits : UInt64 = largest.to_uint64() << 46
  let mut slot = 0
  for i = 0; i < 4; i = i + 1 {
    if i != largest {
      let v = c[i] * sign / max_val
      let clamped = if v < -1.0 { -1.0 } else if v > 1.0 { 1.0 } else { v }
      let q = ((clamped * 0.5 + 0.5) * 32767.0 + 0.5).to_int().to_uint64()
      let shift = 31 - slot * 15
      bits = bits | ((q & 0x7FFFUL) << shift)
      slot += 1
    }
  }
  bits
}

///|
/// Unpacks a 48-bit smallest-three quaternion back into `(x, y, z, w)`.
pub fn unpack_quat48(packed : UInt64) -> (Double, Double, Double, Double) {
  let largest = ((packed >> 46) & 0x3UL).to_int()
  let max_val = 0.7071067811865476
  let vals = [0.0, 0.0, 0.0, 0.0]
  let mut sum_sq = 0.0
  let mut slot = 0
  for i = 0; i < 4; i = i + 1 {
    if i != largest {
      let shift = 31 - slot * 15
      let q = ((packed >> shift) & 0x7FFFUL).to_double()
      let v = (q / 32767.0 * 2.0 - 1.0) * max_val
      vals[i] = v
      sum_sq += v * v
      slot += 1
    }
  }
  let rem = 1.0 - sum_sq
  vals[largest] = if rem > 0.0 { rem.sqrt() } else { 0.0 }
  (vals[0], vals[1], vals[2], vals[3])
}

///|
/// Time-coherent keyframe cursor for $O(1)$ amortized `SoaClip` sampling.
#derive(Eq, Debug)
pub(all) struct SamplingCursor {
  indices : Array[Int32]
  mut last_time : Double
}

///|
/// Creates a fresh cursor for a skeleton with `bone_count` bones.
pub fn SamplingCursor::new(bone_count : Int32) -> SamplingCursor {
  let indices : Array[Int32] = []
  for _i = 0; _i < bone_count; _i = _i + 1 {
    indices.push(0)
  }
  { indices, last_time: -1.0, }
}

///|
/// Structure-of-arrays compressed animation clip with 48-bit smallest-three quaternions.
#derive(Eq, Debug)
pub(all) struct SoaClip {
  name : String
  duration : Double
  bone_count : Int32
  times : Array[Array[Double]]
  pos_x : Array[Array[Double]]
  pos_y : Array[Array[Double]]
  pos_z : Array[Array[Double]]
  rot48 : Array[Array[UInt64]]
  scale_x : Array[Array[Double]]
  scale_y : Array[Array[Double]]
  scale_z : Array[Array[Double]]
}

///|
/// Compresses a `Clip` into a `SoaClip` using 48-bit quaternion packing and keyframe culling.
pub fn SoaClip::compress(
  skel : @spec.Skeleton,
  clip : @spec.Clip,
  cfg~ : @spec.CompressConfig = @spec.CompressConfig::default(),
) -> SoaClip {
  let n = skel.bones.length()
  let times : Array[Array[Double]] = []
  let pos_x : Array[Array[Double]] = []
  let pos_y : Array[Array[Double]] = []
  let pos_z : Array[Array[Double]] = []
  let rot48 : Array[Array[UInt64]] = []
  let scale_x : Array[Array[Double]] = []
  let scale_y : Array[Array[Double]] = []
  let scale_z : Array[Array[Double]] = []
  for b = 0; b < n; b = b + 1 {
    let raw : Array[@spec.Keyframe] = []
    for kf in clip.keyframes {
      if kf.bone_idx == b {
        raw.push(kf)
      }
    }
    let kept : Array[@spec.Keyframe] = []
    for i = 0; i < raw.length(); i = i + 1 {
      if i == 0 || i == raw.length() - 1 {
        kept.push(raw[i])
      } else {
        let prev = kept[kept.length() - 1]
        let cur = raw[i]
        let nxt = raw[i + 1]
        let span = nxt.time - prev.time
        let alpha = if span > 1.0e-12 {
          (cur.time - prev.time) / span
        } else {
          0.0
        }
        let est = blend_transform(prev.local_xform, nxt.local_xform, alpha)
        let dx = cur.local_xform.px - est.px
        let dy = cur.local_xform.py - est.py
        let dz = cur.local_xform.pz - est.pz
        let perr = (dx * dx + dy * dy + dz * dz).sqrt()
        let rerr = quat_angle_diff(
          cur.local_xform.qx,
          cur.local_xform.qy,
          cur.local_xform.qz,
          cur.local_xform.qw,
          est.qx,
          est.qy,
          est.qz,
          est.qw,
        )
        let dsx = (cur.local_xform.sx - est.sx).abs()
        let dsy = (cur.local_xform.sy - est.sy).abs()
        let dsz = (cur.local_xform.sz - est.sz).abs()
        let serr = if dsx > dsy {
          if dsx > dsz {
            dsx
          } else {
            dsz
          }
        } else if dsy > dsz {
          dsy
        } else {
          dsz
        }
        if perr > cfg.pos_tol || rerr > cfg.rot_tol || serr > cfg.scale_tol {
          kept.push(cur)
        }
      }
    }
    let ts : Array[Double] = []
    let px : Array[Double] = []
    let py : Array[Double] = []
    let pz : Array[Double] = []
    let r : Array[UInt64] = []
    let sx : Array[Double] = []
    let sy : Array[Double] = []
    let sz : Array[Double] = []
    for kf in kept {
      let x = kf.local_xform
      ts.push(kf.time)
      px.push(x.px)
      py.push(x.py)
      pz.push(x.pz)
      r.push(pack_quat48(x.qx, x.qy, x.qz, x.qw))
      sx.push(x.sx)
      sy.push(x.sy)
      sz.push(x.sz)
    }
    times.push(ts)
    pos_x.push(px)
    pos_y.push(py)
    pos_z.push(pz)
    rot48.push(r)
    scale_x.push(sx)
    scale_y.push(sy)
    scale_z.push(sz)
  }
  {
    name: clip.name,
    duration: clip.duration,
    bone_count: n,
    times,
    pos_x,
    pos_y,
    pos_z,
    rot48,
    scale_x,
    scale_y,
    scale_z,
  }
}

///|
/// Estimated packed byte size of this `SoaClip` (48-bit quaternions + float32 TRS channels + times).
pub fn SoaClip::byte_size(self : SoaClip) -> Int32 {
  let mut keys = 0
  for ts in self.times {
    keys += ts.length()
  }
  keys * 34
}

///|
/// Samples this `SoaClip` at `time` using a time-coherent `SamplingCursor`.
pub fn SoaClip::sample_cursor(
  self : SoaClip,
  skel : @spec.Skeleton,
  cursor : SamplingCursor,
  time : Double,
) -> @spec.Pose {
  let locals : Array[@spec.Transform] = []
  let reset = time < cursor.last_time
  cursor.last_time = time
  for b = 0; b < skel.bones.length(); b = b + 1 {
    if b >= self.times.length() || self.times[b].length() == 0 {
      locals.push(skel.bones[b].local_bind)
      continue
    }
    let ts = self.times[b]
    let m = ts.length()
    if b >= cursor.indices.length() {
      locals.push(skel.bones[b].local_bind)
      continue
    }
    let mut idx = if reset || cursor.indices[b] >= m {
      0
    } else {
      cursor.indices[b]
    }
    while idx + 1 < m && ts[idx + 1] <= time {
      idx += 1
    }
    cursor.indices[b] = idx
    if time <= ts[0] || m == 1 {
      let (qx, qy, qz, qw) = unpack_quat48(self.rot48[b][0])
      locals.push({
        px: self.pos_x[b][0],
        py: self.pos_y[b][0],
        pz: self.pos_z[b][0],
        qx,
        qy,
        qz,
        qw,
        sx: self.scale_x[b][0],
        sy: self.scale_y[b][0],
        sz: self.scale_z[b][0],
      })
    } else if idx + 1 >= m {
      let last = m - 1
      let (qx, qy, qz, qw) = unpack_quat48(self.rot48[b][last])
      locals.push({
        px: self.pos_x[b][last],
        py: self.pos_y[b][last],
        pz: self.pos_z[b][last],
        qx,
        qy,
        qz,
        qw,
        sx: self.scale_x[b][last],
        sy: self.scale_y[b][last],
        sz: self.scale_z[b][last],
      })
    } else {
      let dt = ts[idx + 1] - ts[idx]
      let alpha = if dt > 1.0e-12 { (time - ts[idx]) / dt } else { 0.0 }
      let (ax, ay, az, aw) = unpack_quat48(self.rot48[b][idx])
      let (bx, by, bz, bw) = unpack_quat48(self.rot48[b][idx + 1])
      let (qx, qy, qz, qw) = slerp(ax, ay, az, aw, bx, by, bz, bw, alpha)
      locals.push({
        px: self.pos_x[b][idx] +
        alpha * (self.pos_x[b][idx + 1] - self.pos_x[b][idx]),
        py: self.pos_y[b][idx] +
        alpha * (self.pos_y[b][idx + 1] - self.pos_y[b][idx]),
        pz: self.pos_z[b][idx] +
        alpha * (self.pos_z[b][idx + 1] - self.pos_z[b][idx]),
        qx,
        qy,
        qz,
        qw,
        sx: self.scale_x[b][idx] +
        alpha * (self.scale_x[b][idx + 1] - self.scale_x[b][idx]),
        sy: self.scale_y[b][idx] +
        alpha * (self.scale_y[b][idx + 1] - self.scale_y[b][idx]),
        sz: self.scale_z[b][idx] +
        alpha * (self.scale_z[b][idx + 1] - self.scale_z[b][idx]),
      })
    }
  }
  { locals, }
}
