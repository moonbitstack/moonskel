///|
let upper_len : Double = 72.0

///|
let fore_len : Double = 66.0

///|
let hand_len : Double = 26.0

///|
fn z_quat(deg : Double) -> (Double, Double, Double, Double) {
  let half = deg * @math.PI / 360.0
  (0.0, 0.0, @math.sin(half), @math.cos(half))
}

///|
fn z_xform(px : Double, py : Double, deg : Double) -> @spec.Transform {
  let (qx, qy, qz, qw) = z_quat(deg)
  @spec.Transform::from_pos_rot(px, py, 0.0, qx, qy, qz, qw)
}

///|
fn arm_skeleton() -> @spec.Skeleton {
  @spec.Skeleton::new([
    { name: "root", parent: -1, local_bind: @spec.Transform::identity(), },
    { name: "upper", parent: 0, local_bind: @spec.Transform::identity(), },
    {
      name: "fore",
      parent: 1,
      local_bind: @spec.Transform::from_pos(upper_len, 0.0, 0.0),
    },
    {
      name: "hand",
      parent: 2,
      local_bind: @spec.Transform::from_pos(fore_len, 0.0, 0.0),
    },
  ])
}

///|
fn arm_pose(a1 : Double, a2 : Double, a3 : Double) -> @spec.Pose {
  {
    locals: [
      @spec.Transform::identity(),
      z_xform(0.0, 0.0, a1),
      z_xform(upper_len, 0.0, a2),
      z_xform(fore_len, 0.0, a3),
    ],
  }
}

///|
fn worlds_json(world : Array[@spec.Transform]) -> String {
  let rows : Array[String] = []
  for w in world {
    rows.push(
      "[" +
      w.px.to_string() +
      "," +
      w.py.to_string() +
      "," +
      w.qx.to_string() +
      "," +
      w.qy.to_string() +
      "," +
      w.qz.to_string() +
      "," +
      w.qw.to_string() +
      "]",
    )
  }
  "[" + rows.join(",") + "]"
}

///|
fn points_json(pts : Array[(Double, Double)]) -> String {
  let rows : Array[String] = []
  for p in pts {
    rows.push("[" + p.0.to_string() + "," + p.1.to_string() + "]")
  }
  "[" + rows.join(",") + "]"
}

///|
/// Two-bone analytical IK in the shoulder frame. Returns `[[elbow_x, elbow_y], [wrist_x, wrist_y]]`.
#export_name("ik_two_bone")
pub fn ik_two_bone(
  l1 : Double,
  l2 : Double,
  tx : Double,
  ty : Double,
) -> String {
  let (j, e) = @d2.two_bone_ik_2d(l1, l2, tx, ty)
  points_json([j, e])
}

///|
/// Iterative chain IK for four joints in the XY plane. `kind` 0 selects FABRIK and 1 selects CCD.
/// Returns `[[x0, y0], [x1, y1], [x2, y2], [x3, y3]]`.
#export_name("ik_chain")
pub fn ik_chain(
  kind : Int32,
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
  cx : Double,
  cy : Double,
  dx : Double,
  dy : Double,
  tx : Double,
  ty : Double,
  max_iter : Int32,
) -> String {
  let joints = [(ax, ay, 0.0), (bx, by, 0.0), (cx, cy, 0.0), (dx, dy, 0.0)]
  let target = (tx, ty, 0.0)
  let solved = if kind == 0 {
    let solver = @ik.FabrikSolver::new()
    @moonskel.solve_ik(solver, joints, target, max_iter~)
  } else {
    let solver = @ik.CcdSolver::new()
    @moonskel.solve_ik(solver, joints, target, max_iter~)
  }
  let pts : Array[(Double, Double)] = []
  for p in solved {
    pts.push((p.0, p.1))
  }
  points_json(pts)
}

///|
/// Blends the rest and reach arm poses by `weight`, runs forward kinematics and returns one
/// `[px, py, qx, qy, qz, qw]` row per bone.
#export_name("blend_worlds")
pub fn blend_worlds(weight : Double) -> String {
  let skel = arm_skeleton()
  let rest = arm_pose(60.0, 28.0, 6.0)
  let reach = arm_pose(-56.0, -34.0, -10.0)
  let pose = @sample.blend_poses(rest, reach, weight)
  let world = @sample.forward_kinematics(skel, pose)
  worlds_json(world)
}

///|
/// Samples the wave clip at `time` seconds, runs forward kinematics and returns one
/// `[px, py, qx, qy, qz, qw]` row per bone.
#export_name("sample_clip_worlds")
pub fn sample_clip_worlds(time : Double) -> String {
  let skel = arm_skeleton()
  let clip : @spec.Clip = {
    name: "wave",
    duration: 1.0,
    keyframes: [
      { time: 0.0, bone_idx: 1, local_xform: z_xform(0.0, 0.0, 60.0), },
      { time: 0.0, bone_idx: 2, local_xform: z_xform(upper_len, 0.0, 28.0), },
      { time: 0.0, bone_idx: 3, local_xform: z_xform(fore_len, 0.0, 6.0), },
      { time: 0.5, bone_idx: 1, local_xform: z_xform(0.0, 0.0, -56.0), },
      { time: 0.5, bone_idx: 2, local_xform: z_xform(upper_len, 0.0, -34.0), },
      { time: 0.5, bone_idx: 3, local_xform: z_xform(fore_len, 0.0, -10.0), },
      { time: 1.0, bone_idx: 1, local_xform: z_xform(0.0, 0.0, 60.0), },
      { time: 1.0, bone_idx: 2, local_xform: z_xform(upper_len, 0.0, 28.0), },
      { time: 1.0, bone_idx: 3, local_xform: z_xform(fore_len, 0.0, 6.0), },
    ],
  }
  let pose = @sample.sample_clip(skel, clip, time)
  let world = @sample.forward_kinematics(skel, pose)
  worlds_json(world)
}

///|
/// Dual-quaternion skinning of one rest vertex `(vx, vy, vz)` by a world transform.
/// Returns `[x, y, z]`.
#export_name("skin_point")
pub fn skin_point(
  px : Double,
  py : Double,
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
  vx : Double,
  vy : Double,
  vz : Double,
) -> String {
  let world = @spec.Transform::from_pos_rot(px, py, 0.0, qx, qy, qz, qw)
  let (x, y, z) = @moonskel.dual_quat_skin_point(world, (vx, vy, vz))
  "[" + x.to_string() + "," + y.to_string() + "," + z.to_string() + "]"
}

///|
/// Bone lengths of the paper arm rig: `[upper, fore, hand]`.
#export_name("arm_lengths")
pub fn arm_lengths() -> String {
  "[" +
  upper_len.to_string() +
  "," +
  fore_len.to_string() +
  "," +
  hand_len.to_string() +
  "]"
}
