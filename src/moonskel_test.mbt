///|
fn approx_eq(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "forward kinematics and dual-quat skinning" {
  let root : @spec.Bone = {
    name: "root",
    parent: -1,
    local_bind: @spec.Transform::from_pos(1.0, 2.0, 0.0),
  }
  let child : @spec.Bone = {
    name: "child",
    parent: 0,
    local_bind: @spec.Transform::from_pos(3.0, 0.0, 0.0),
  }
  let skel = @spec.Skeleton::new([root, child])
  let pose : @spec.Pose = { locals: [root.local_bind, child.local_bind], }
  let world = @moonskel.forward_kinematics(skel, pose)
  assert_true(approx_eq(world[1].px, 4.0, 1.0e-6))
  assert_true(approx_eq(world[1].py, 2.0, 1.0e-6))

  let skinned = @moonskel.dual_quat_skin_point(world[1], (0.5, 0.0, 0.0))
  assert_true(approx_eq(skinned.0, 4.5, 1.0e-5))
  assert_true(approx_eq(skinned.1, 2.0, 1.0e-5))
}

///|
test "two-bone ik matches python analytical reference and fabrik/ccd converge" {
  let (j, e) = @moonskel.two_bone_ik_2d(3.0, 4.0, 5.0, 0.0)
  assert_true(approx_eq(j.0, 1.8, 1.0e-4))
  assert_true(approx_eq(j.1, -2.4, 1.0e-4))
  assert_true(approx_eq(e.0, 5.0, 1.0e-4))
  assert_true(approx_eq(e.1, 0.0, 1.0e-4))

  let chain = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (4.0, 0.0, 0.0)]
  let fabrik = @ik.FabrikSolver::new()
  let res_f = @moonskel.solve_ik(fabrik, chain, (2.5, 1.5, 0.0), max_iter=30)
  let ef = res_f[2]
  assert_true(approx_eq(ef.0, 2.5, 1.0e-3))
  assert_true(approx_eq(ef.1, 1.5, 1.0e-3))

  let ccd = @ik.CcdSolver::new()
  let res_c = @moonskel.solve_ik(ccd, chain, (2.5, 1.5, 0.0), max_iter=40)
  let ec = res_c[2]
  assert_true(approx_eq(ec.0, 2.5, 1.0e-2))
  assert_true(approx_eq(ec.1, 1.5, 1.0e-2))
}

///|
test "clip sampling, blend state machine and 2d fk" {
  let b0 : @spec.Bone = {
    name: "root",
    parent: -1,
    local_bind: @spec.Transform::identity(),
  }
  let skel = @spec.Skeleton::new([b0])
  let clip : @spec.Clip = {
    name: "walk",
    duration: 1.0,
    keyframes: [
      {
        time: 0.0,
        bone_idx: 0,
        local_xform: @spec.Transform::from_pos(0.0, 0.0, 0.0),
      },
      {
        time: 1.0,
        bone_idx: 0,
        local_xform: @spec.Transform::from_pos(2.0, 0.0, 0.0),
      },
    ],
  }
  let pose = @sample.sample_clip(skel, clip, 0.5)
  assert_true(approx_eq(pose.locals[0].px, 1.0, 1.0e-6))

  let sm = @sample.AnimStateMachine::new("idle")
  sm.transition("run", 0.4)
  let w = sm.step(0.2)
  assert_true(approx_eq(w, 0.5, 1.0e-6))
  let _ = sm.step(0.2)
  assert_eq(sm.current, "run")

  let tips = @d2.fk_2d([
    { name: "a", parent: -1, length: 2.0, angle_rad: 0.0, },
    { name: "b", parent: 0, length: 1.0, angle_rad: 0.0, },
  ])
  assert_true(approx_eq(tips[1].0, 3.0, 1.0e-6))
}
