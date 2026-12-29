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
/// Blends two transforms: translation and scale linearly, rotation by quaternion SLERP.
pub fn blend_transform(
  a : @spec.Transform,
  b : @spec.Transform,
  t : Double,
) -> @spec.Transform {
  @sample.blend_transform(a, b, t)
}

///|
/// Blends two poses transform by transform using `blend_transform`.
pub fn blend_poses(a : @spec.Pose, b : @spec.Pose, t : Double) -> @spec.Pose {
  @sample.blend_poses(a, b, t)
}

///|
/// Computes an additive delta pose relative to `reference`: `pose - reference`.
///
/// Translation is subtracted, rotation is `pose * inv(reference)`, and scale is divided.
pub fn additive_diff(pose : @spec.Pose, reference : @spec.Pose) -> @spec.Pose {
  let n = if pose.locals.length() < reference.locals.length() {
    pose.locals.length()
  } else {
    reference.locals.length()
  }
  let locals : Array[@spec.Transform] = []
  for i = 0; i < n; i = i + 1 {
    let p = pose.locals[i]
    let r = reference.locals[i]
    let (qx, qy, qz, qw) = quat_mul(
      p.qx,
      p.qy,
      p.qz,
      p.qw,
      -r.qx,
      -r.qy,
      -r.qz,
      r.qw,
    )
    locals.push({
      px: p.px - r.px,
      py: p.py - r.py,
      pz: p.pz - r.pz,
      qx,
      qy,
      qz,
      qw,
      sx: if r.sx.abs() > 1.0e-12 {
        p.sx / r.sx
      } else {
        1.0
      },
      sy: if r.sy.abs() > 1.0e-12 {
        p.sy / r.sy
      } else {
        1.0
      },
      sz: if r.sz.abs() > 1.0e-12 {
        p.sz / r.sz
      } else {
        1.0
      },
    })
  }
  { locals, }
}

///|
/// Applies a weighted additive delta pose onto `base`.
///
/// When `weight` is `0.0`, the result equals `base`.
pub fn additive_apply(
  base : @spec.Pose,
  delta : @spec.Pose,
  weight : Double,
) -> @spec.Pose {
  let w = clamp01(weight)
  let n = base.locals.length()
  let locals : Array[@spec.Transform] = []
  for i = 0; i < n; i = i + 1 {
    let b = base.locals[i]
    if i >= delta.locals.length() || w == 0.0 {
      locals.push(b)
      continue
    }
    let d = delta.locals[i]
    let (dqx, dqy, dqz, dqw) = @sample.slerp(
      0.0,
      0.0,
      0.0,
      1.0,
      d.qx,
      d.qy,
      d.qz,
      d.qw,
      w,
    )
    let (qx, qy, qz, qw) = quat_mul(dqx, dqy, dqz, dqw, b.qx, b.qy, b.qz, b.qw)
    locals.push({
      px: b.px + w * d.px,
      py: b.py + w * d.py,
      pz: b.pz + w * d.pz,
      qx,
      qy,
      qz,
      qw,
      sx: b.sx * (1.0 + w * (d.sx - 1.0)),
      sy: b.sy * (1.0 + w * (d.sy - 1.0)),
      sz: b.sz * (1.0 + w * (d.sz - 1.0)),
    })
  }
  { locals, }
}

///|
/// Blends `overlay` onto `base` per bone using `mask` scaled by global `weight`.
///
/// Bones with mask weight `0.0` stay identical to `base`.
pub fn layered_blend(
  base : @spec.Pose,
  overlay : @spec.Pose,
  mask : @spec.BoneMask,
  weight : Double,
) -> @spec.Pose {
  let gw = clamp01(weight)
  let n = if base.locals.length() < overlay.locals.length() {
    base.locals.length()
  } else {
    overlay.locals.length()
  }
  let locals : Array[@spec.Transform] = []
  for i = 0; i < n; i = i + 1 {
    let w = gw * mask.weight_of(i)
    if w <= 0.0 {
      locals.push(base.locals[i])
    } else if w >= 1.0 {
      locals.push(overlay.locals[i])
    } else {
      locals.push(blend_transform(base.locals[i], overlay.locals[i], w))
    }
  }
  { locals, }
}

///|
/// Reusable layered blend descriptor pairing an overlay clip with a `BoneMask`.
#derive(Eq, Debug)
pub(all) struct LayeredBlend {
  mask : @spec.BoneMask
  weight : Double
}

///|
/// Evaluates this layered blend descriptor over `base` and `overlay`.
pub fn LayeredBlend::apply(
  self : LayeredBlend,
  base : @spec.Pose,
  overlay : @spec.Pose,
) -> @spec.Pose {
  layered_blend(base, overlay, self.mask, self.weight)
}

///|
/// Composable animation blend tree with an open `Custom(&@spec.BlendNode)` escape hatch.
pub(all) enum BlendTree {
  PoseLeaf(@spec.Pose)
  ClipLeaf(@spec.Clip, Double)
  Blend(BlendTree, BlendTree, Double)
  Additive(BlendTree, BlendTree, Double)
  Layered(BlendTree, BlendTree, @spec.BoneMask, Double)
  Custom(&@spec.BlendNode)
}

///|
/// Evaluates a `BlendTree` recursively into a local `Pose` for `skel` at `time` seconds.
pub fn BlendTree::eval(
  self : BlendTree,
  skel : @spec.Skeleton,
  time : Double,
) -> @spec.Pose {
  match self {
    PoseLeaf(p) => p
    ClipLeaf(clip, speed) => {
      let t = if clip.duration > 1.0e-12 {
        let raw = time * speed
        let mut w = raw - (raw / clip.duration).floor() * clip.duration
        if w < 0.0 {
          w += clip.duration
        }
        w
      } else {
        0.0
      }
      @sample.sample_clip(skel, clip, t)
    }
    Blend(a, b, w) => blend_poses(a.eval(skel, time), b.eval(skel, time), w)
    Additive(base, delta, w) =>
      additive_apply(base.eval(skel, time), delta.eval(skel, time), w)
    Layered(base, over, mask, w) =>
      layered_blend(base.eval(skel, time), over.eval(skel, time), mask, w)
    Custom(node) => node.evaluate(skel, time)
  }
}
