///|
/// Canonical humanoid bone slots used for cross-proportion animation retargeting.
#derive(Eq, Debug)
pub(all) enum HumanoidBone {
  Hips
  Spine
  Chest
  Neck
  Head
  LeftShoulder
  LeftUpperArm
  LeftLowerArm
  LeftHand
  RightShoulder
  RightUpperArm
  RightLowerArm
  RightHand
  LeftUpperLeg
  LeftLowerLeg
  LeftFoot
  RightUpperLeg
  RightLowerLeg
  RightFoot
}

///|
/// Mapping from canonical `HumanoidBone` slots to bone indices in a concrete skeleton.
#derive(Eq, Debug)
pub(all) struct HumanoidMap {
  slots : Array[HumanoidBone]
  indices : Array[Int32]
}

///|
/// Creates an empty humanoid bone mapping.
pub fn HumanoidMap::new() -> HumanoidMap {
  { slots: [], indices: [], }
}

///|
/// Binds a canonical slot to a bone index in the skeleton.
pub fn HumanoidMap::bind(
  self : HumanoidMap,
  slot : HumanoidBone,
  bone_idx : Int32,
) -> Unit {
  for i = 0; i < self.slots.length(); i = i + 1 {
    if self.slots[i] == slot {
      self.indices[i] = bone_idx
      return
    }
  }
  self.slots.push(slot)
  self.indices.push(bone_idx)
}

///|
/// Looks up the bone index assigned to `slot`, or returns `None`.
pub fn HumanoidMap::get(self : HumanoidMap, slot : HumanoidBone) -> Int32? {
  for i = 0; i < self.slots.length(); i = i + 1 {
    if self.slots[i] == slot {
      return Some(self.indices[i])
    }
  }
  None
}

///|
/// Retargets a single local pose from a source humanoid rig to a target humanoid rig.
///
/// Aligns rest-pose world orientations via quaternion deltas and scales root/hips translation by
/// the ratio of target hip height to source hip height.
pub fn retarget_pose(
  src_skel : @spec.Skeleton,
  src_map : HumanoidMap,
  src_pose : @spec.Pose,
  dst_skel : @spec.Skeleton,
  dst_map : HumanoidMap,
) -> @spec.Pose {
  let src_bind = forward_kinematics(src_skel, @spec.Pose::bind(src_skel))
  let dst_bind = forward_kinematics(dst_skel, @spec.Pose::bind(dst_skel))
  let src_world = forward_kinematics(src_skel, src_pose)
  let dst_locals = @spec.Pose::bind(dst_skel).locals

  let height_ratio = match
    (src_map.get(HumanoidBone::Hips), dst_map.get(HumanoidBone::Hips)) {
    (Some(sh), Some(dh)) => {
      let sy = if sh >= 0 && sh < src_bind.length() {
        src_bind[sh].py
      } else {
        1.0
      }
      let dy = if dh >= 0 && dh < dst_bind.length() {
        dst_bind[dh].py
      } else {
        1.0
      }
      if sy.abs() > 1.0e-6 {
        dy / sy
      } else {
        1.0
      }
    }
    _ => 1.0
  }

  let dst_world = dst_bind.copy()
  for k = 0; k < src_map.slots.length(); k = k + 1 {
    let slot = src_map.slots[k]
    let si = src_map.indices[k]
    match dst_map.get(slot) {
      None => ()
      Some(di) => {
        if si < 0 ||
          si >= src_world.length() ||
          di < 0 ||
          di >= dst_skel.bones.length() {
          continue
        }
        let sb = src_bind[si]
        let sw = src_world[si]
        let db = dst_bind[di]
        // delta = sw * conj(sb)
        let (scx, scy, scz, scw) = quat_conj(sb.qx, sb.qy, sb.qz, sb.qw)
        let (dx, dy, dz, dw) = quat_mul(
          sw.qx,
          sw.qy,
          sw.qz,
          sw.qw,
          scx,
          scy,
          scz,
          scw,
        )
        // new target world rot = delta * db
        let (twx, twy, twz, tw_w) = quat_mul(
          dx,
          dy,
          dz,
          dw,
          db.qx,
          db.qy,
          db.qz,
          db.qw,
        )
        let dp = dst_skel.bones[di].parent
        let (lx, ly, lz, lw) = if dp >= 0 && dp < dst_world.length() {
          let pw = dst_world[dp]
          let (pcx, pcy, pcz, pcw) = quat_conj(pw.qx, pw.qy, pw.qz, pw.qw)
          quat_mul(pcx, pcy, pcz, pcw, twx, twy, twz, tw_w)
        } else {
          (twx, twy, twz, tw_w)
        }
        let (px, py, pz) = if slot == HumanoidBone::Hips {
          (
            db.px + (sw.px - sb.px) * height_ratio,
            db.py + (sw.py - sb.py) * height_ratio,
            db.pz + (sw.pz - sb.pz) * height_ratio,
          )
        } else {
          (dst_locals[di].px, dst_locals[di].py, dst_locals[di].pz)
        }
        dst_locals[di] = {
          px,
          py,
          pz,
          qx: lx,
          qy: ly,
          qz: lz,
          qw: lw,
          sx: dst_locals[di].sx,
          sy: dst_locals[di].sy,
          sz: dst_locals[di].sz,
        }
        dst_world[di] = {
          px: dst_world[di].px,
          py: dst_world[di].py,
          pz: dst_world[di].pz,
          qx: twx,
          qy: twy,
          qz: twz,
          qw: tw_w,
          sx: dst_world[di].sx,
          sy: dst_world[di].sy,
          sz: dst_world[di].sz,
        }
      }
    }
  }
  { locals: dst_locals, }
}

///|
/// Retargets an entire `Clip` from a source humanoid rig to a target humanoid rig by sampling at
/// every keyframe timestamp.
pub fn retarget_clip(
  src_skel : @spec.Skeleton,
  src_map : HumanoidMap,
  clip : @spec.Clip,
  dst_skel : @spec.Skeleton,
  dst_map : HumanoidMap,
) -> @spec.Clip {
  let times : Array[Double] = []
  for kf in clip.keyframes {
    let mut seen = false
    for t in times {
      if (t - kf.time).abs() <= 1.0e-9 {
        seen = true
        break
      }
    }
    if !seen {
      times.push(kf.time)
    }
  }
  let out_keys : Array[@spec.Keyframe] = []
  for t in times {
    let sp = sample_clip(src_skel, clip, t)
    let dp = retarget_pose(src_skel, src_map, sp, dst_skel, dst_map)
    for di = 0; di < dp.locals.length(); di = di + 1 {
      out_keys.push({ time: t, bone_idx: di, local_xform: dp.locals[di], })
    }
  }
  { name: clip.name, duration: clip.duration, keyframes: out_keys, }
}
