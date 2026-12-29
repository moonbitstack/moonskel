///|
/// Computes world transforms for every bone from a skeleton and local pose transforms.
///
/// Bones are processed in skeleton order; a pose shorter than the skeleton falls back to the bone
/// bind transforms. Non-uniform scale is propagated from parent to child.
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
        loc.px * p.sx,
        loc.py * p.sy,
        loc.pz * p.sz,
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
        sx: p.sx * loc.sx,
        sy: p.sy * loc.sy,
        sz: p.sz * loc.sz,
      })
    }
  }
  world
}

///|
/// Dual-Quaternion Skinning (DQS) using `@moonmath.DualQuat`.
///
/// Builds a dual quaternion from the rotation and translation of `world_xform`, then transforms `pt`
/// with it. Returns the deformed vertex position.
pub fn dual_quat_skin_point(
  world_xform : @spec.Transform,
  pt : (Double, Double, Double),
) -> (Double, Double, Double) {
  let dq = world_xform.to_dual_quat()
  let p = @moonmath.Vec3::new(
    Float::from_double(pt.0),
    Float::from_double(pt.1),
    Float::from_double(pt.2),
  )
  let out = dq.transform_point(p)
  (out.x.to_double(), out.y.to_double(), out.z.to_double())
}

///|
/// Dual-mode skinning palette holding both LBS matrices and hemisphere-aligned dual quaternions.
#derive(Eq, Debug)
pub(all) struct SkinPalette {
  lbs : Array[@moonmath.Mat4]
  dqs : Array[@moonmath.DualQuat]
}

///|
/// Computes inverse-bind skinning matrices and hemisphere-aligned dual quaternions for every bone.
///
/// When `inv_bind` is empty or shorter than `world`, identity matrices are used for missing entries.
/// Each dual quaternion's sign is flipped when its real-part dot product with its parent is
/// negative, preventing volume-collapsing candy-wrapper artifacts under blending.
pub fn SkinPalette::compute(
  skel : @spec.Skeleton,
  world : Array[@spec.Transform],
  inv_bind : Array[@moonmath.Mat4],
) -> SkinPalette {
  let lbs : Array[@moonmath.Mat4] = []
  let dqs : Array[@moonmath.DualQuat] = []
  let n = if world.length() < skel.bones.length() {
    world.length()
  } else {
    skel.bones.length()
  }
  for i = 0; i < n; i = i + 1 {
    let ib = if i < inv_bind.length() {
      inv_bind[i]
    } else {
      @moonmath.Mat4::identity()
    }
    let skin_mat = world[i].to_mat4() * ib
    lbs.push(skin_mat)
    let raw_dq = match @moonmath.DualQuat::from_mat4(skin_mat) {
      Some(d) => d.normalize()
      None => world[i].to_dual_quat().normalize()
    }
    let p = skel.bones[i].parent
    let aligned = if p >= 0 && p < i {
      if raw_dq.real.dot(dqs[p].real) < 0.0 {
        -raw_dq
      } else {
        raw_dq
      }
    } else {
      raw_dq
    }
    dqs.push(aligned)
  }
  { lbs, dqs, }
}

///|
/// Skins a rest-space vertex using hemisphere-aligned weighted dual-quaternion blending.
pub fn SkinPalette::skin_point_dqs(
  self : SkinPalette,
  pt : (Double, Double, Double),
  indices : Array[Int32],
  weights : Array[Double],
) -> (Double, Double, Double) {
  let n = if indices.length() < weights.length() {
    indices.length()
  } else {
    weights.length()
  }
  if n == 0 {
    return pt
  }
  let ref_idx = indices[0]
  if ref_idx < 0 || ref_idx >= self.dqs.length() {
    return pt
  }
  let ref_q = self.dqs[ref_idx].real
  let mut rx = 0.0F
  let mut ry = 0.0F
  let mut rz = 0.0F
  let mut rw = 0.0F
  let mut dx = 0.0F
  let mut dy = 0.0F
  let mut dz = 0.0F
  let mut dw = 0.0F
  for i = 0; i < n; i = i + 1 {
    let idx = indices[i]
    if idx >= 0 && idx < self.dqs.length() {
      let mut dq = self.dqs[idx]
      let mut w = Float::from_double(weights[i])
      if dq.real.dot(ref_q) < 0.0 {
        w = -w
      }
      dq = dq.scale(w)
      rx += dq.real.x
      ry += dq.real.y
      rz += dq.real.z
      rw += dq.real.w
      dx += dq.dual.x
      dy += dq.dual.y
      dz += dq.dual.z
      dw += dq.dual.w
    }
  }
  let blended = @moonmath.DualQuat::new(
    @moonmath.Quat::new(rx, ry, rz, rw),
    @moonmath.Quat::new(dx, dy, dz, dw),
  ).normalize()
  let out = blended.transform_point(
    @moonmath.Vec3::new(
      Float::from_double(pt.0),
      Float::from_double(pt.1),
      Float::from_double(pt.2),
    ),
  )
  (out.x.to_double(), out.y.to_double(), out.z.to_double())
}

///|
/// Skins a rest-space vertex using linear blend skinning (LBS) matrices.
pub fn SkinPalette::skin_point_lbs(
  self : SkinPalette,
  pt : (Double, Double, Double),
  indices : Array[Int32],
  weights : Array[Double],
) -> (Double, Double, Double) {
  let n = if indices.length() < weights.length() {
    indices.length()
  } else {
    weights.length()
  }
  if n == 0 {
    return pt
  }
  let p = @moonmath.Vec3::new(
    Float::from_double(pt.0),
    Float::from_double(pt.1),
    Float::from_double(pt.2),
  )
  let mut ox = 0.0
  let mut oy = 0.0
  let mut oz = 0.0
  for i = 0; i < n; i = i + 1 {
    let idx = indices[i]
    if idx >= 0 && idx < self.lbs.length() {
      let w = weights[i]
      let v = self.lbs[idx].transform_point(p)
      ox += w * v.x.to_double()
      oy += w * v.y.to_double()
      oz += w * v.z.to_double()
    }
  }
  (ox, oy, oz)
}
