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
    @d2.Bone2D::simple("a", -1, 2.0, 0.0),
    @d2.Bone2D::simple("b", 0, 1.0, 0.0),
  ])
  assert_true(approx_eq(tips[1].0, 3.0, 1.0e-6))
}

///|
struct TestFlatGround {
  left_h : Double
  right_h : Double
}

///|
impl @spec.GroundCast for TestFlatGround with fn cast_down(
  self,
  x,
  _y,
  _z,
  _max_dist,
) {
  let h = if x < 0.0 { self.left_h } else { self.right_h }
  Some({ height: h, nx: 0.0, ny: 1.0, nz: 0.0, })
}

///|
struct TestCustomNode {
  offset_y : Double
}

///|
impl @spec.BlendNode for TestCustomNode with fn evaluate(self, skel, _time) {
  let locals : Array[@spec.Transform] = []
  for b in skel.bones {
    locals.push(
      @spec.Transform::from_pos(
        b.local_bind.px,
        b.local_bind.py + self.offset_y,
        b.local_bind.pz,
      ),
    )
  }
  { locals, }
}

///|
test "spec topology validation, alias indexing and knob configs" {
  let ok = Ok(
    @spec.Skeleton::try_new([
      { name: "root", parent: -1, local_bind: @spec.Transform::identity(), },
      {
        name: "child",
        parent: 0,
        local_bind: @spec.Transform::from_pos(1.0, 0.0, 0.0),
      },
    ]),
  ) catch {
    e => Err(e)
  }
  match ok {
    Ok(s) => {
      assert_eq(s.length(), 2)
      assert_eq(s[1].name, "child")
      assert_eq(s.find("child"), Some(1))
    }
    Err(_) => fail("expected valid skeleton")
  }
  let bad = Ok(
    @spec.Skeleton::try_new([
      { name: "bad", parent: 0, local_bind: @spec.Transform::identity(), },
    ]),
  ) catch {
    e => Err(e)
  }
  match bad {
    Ok(_) => fail("expected InvalidTopology error")
    Err(e) => assert_eq(e.kind(), @spec.SkelErrorKind::Refused)
  }
  let ik_cfg = @spec.IkConfig::resolve(
    @spec.IkConfig::realtime(),
    max_iter=Some(32),
  )
  assert_eq(ik_cfg.max_iter, 32)
  let sp_cfg = @spec.SpringConfig::resolve(
    @spec.SpringConfig::soft(),
    drag=Some(0.8),
  )
  assert_true(approx_eq(sp_cfg.drag, 0.8, 1.0e-9))
  let cp_cfg = @spec.CompressConfig::resolve(
    @spec.CompressConfig::high(),
    rot_tol=Some(0.001),
  )
  assert_true(approx_eq(cp_cfg.rot_tol, 0.001, 1.0e-9))
}

///|
test "soa clip 48-bit compression, sampling cursor and looping root motion" {
  let skel = @spec.Skeleton::new([
    { name: "root", parent: -1, local_bind: @spec.Transform::identity(), },
  ])
  let kfs : Array[@spec.Keyframe] = []
  for i = 0; i <= 10; i = i + 1 {
    let t = i.to_double() * 0.1
    let half = t * 0.5
    kfs.push({
      time: t,
      bone_idx: 0,
      local_xform: @spec.Transform::from_pos_rot(
        t * 2.0,
        0.0,
        0.0,
        0.0,
        @math.sin(half),
        0.0,
        @math.cos(half),
      ),
    })
  }
  let clip : @spec.Clip = { name: "run", duration: 1.0, keyframes: kfs, }
  let soa = @sample.SoaClip::compress(skel, clip)
  let cursor = @sample.SamplingCursor::new(1)
  let p_soa = soa.sample_cursor(skel, cursor, 0.55)
  let p_ref = @sample.sample_clip(skel, clip, 0.55)
  assert_true(approx_eq(p_soa.locals[0].px, p_ref.locals[0].px, 5.0e-3))
  assert_true(approx_eq(p_soa.locals[0].qy, p_ref.locals[0].qy, 5.0e-3))
  // Wrap-around root motion from 0.9 to 0.1 should be +0.4, not -1.6
  let rm = @sample.extract_root_motion(skel, clip, 0.9, 0.1, looping=true)
  assert_true(approx_eq(rm.dx, 0.4, 1.0e-6))
}

///|
test "skin palette dual-quat hemisphere alignment preserves twist radius" {
  let skel = @spec.Skeleton::new([
    { name: "root", parent: -1, local_bind: @spec.Transform::identity(), },
    { name: "twist", parent: 0, local_bind: @spec.Transform::identity(), },
  ])
  let pose : @spec.Pose = {
    locals: [
      @spec.Transform::identity(),
      @spec.Transform::from_pos_rot(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    ],
  }
  let world = @sample.forward_kinematics(skel, pose)
  let pal = @sample.SkinPalette::compute(skel, world, [])
  assert_true(pal.dqs[0].real.dot(pal.dqs[1].real) >= 0.0)
  // Mid-twist vertex at radius 1.0 along +Y keeps radius ~1.0 with DQS
  let p_dqs = pal.skin_point_dqs((0.0, 1.0, 0.0), [0, 1], [0.5, 0.5])
  let r_dqs = (p_dqs.1 * p_dqs.1 + p_dqs.2 * p_dqs.2).sqrt()
  assert_true(approx_eq(r_dqs, 1.0, 1.0e-4))
}

///|
test "additive blend, bone mask, custom node and delaunay 2d blend space" {
  let skel = @spec.Skeleton::new([
    { name: "hips", parent: -1, local_bind: @spec.Transform::identity(), },
    {
      name: "spine",
      parent: 0,
      local_bind: @spec.Transform::from_pos(0.0, 1.0, 0.0),
    },
  ])
  let base : @spec.Pose = {
    locals: [
      @spec.Transform::from_pos(1.0, 0.0, 0.0),
      @spec.Transform::from_pos(0.0, 1.0, 0.0),
    ],
  }
  let over : @spec.Pose = {
    locals: [
      @spec.Transform::from_pos(9.0, 0.0, 0.0),
      @spec.Transform::from_pos(0.0, 5.0, 0.0),
    ],
  }
  let mask = @spec.BoneMask::subtree(skel, 1)
  let lay = @blend.layered_blend(base, over, mask, 1.0)
  assert_true(approx_eq(lay.locals[0].px, 1.0, 1.0e-9))
  assert_true(approx_eq(lay.locals[1].py, 5.0, 1.0e-9))

  let diff = @blend.additive_diff(over, base)
  let zero_add = @blend.additive_apply(base, diff, 0.0)
  assert_true(approx_eq(zero_add.locals[0].px, base.locals[0].px, 1.0e-12))

  let custom = @blend.BlendTree::Custom(TestCustomNode::{ offset_y: 3.0, })
  let cp = custom.eval(skel, 0.0)
  assert_true(approx_eq(cp.locals[1].py, 4.0, 1.0e-9))

  let make_clip = (name : String, x : Double) => {
    (
      {
        name,
        duration: 1.0,
        keyframes: [
          {
            time: 0.0,
            bone_idx: 0,
            local_xform: @spec.Transform::from_pos(x, 0.0, 0.0),
          },
        ],
      } : @spec.Clip)
  }
  let bs = @blend.DelaunayBlendSpace::new([
    { x: 0.0, y: 0.0, clip: make_clip("idle", 0.0), },
    { x: 1.0, y: 0.0, clip: make_clip("right", 1.0), },
    { x: 0.0, y: 1.0, clip: make_clip("fwd", 2.0), },
    { x: -1.0, y: 0.0, clip: make_clip("left", 3.0), },
  ])
  let w_vertex = bs.weights(1.0, 0.0)
  assert_true(approx_eq(w_vertex[1], 1.0, 1.0e-9))
  let w_mid = bs.weights(0.25, 0.25)
  let mut sum = 0.0
  for w in w_mid {
    assert_true(w >= 0.0)
    sum += w
  }
  assert_true(approx_eq(sum, 1.0, 1.0e-6))
}

///|
test "anim fsm notifies, sync group and quintic inertializer" {
  let fsm = @fsm.AnimFsm::new(
    "walk",
    [
      {
        name: "walk",
        duration: 1.0,
        looping: true,
        sync_group: Some("gait"),
        notifies: [{ time: 0.5, name: "step", }],
      },
      {
        name: "run",
        duration: 0.8,
        looping: true,
        sync_group: Some("gait"),
        notifies: [],
      },
    ],
    [
      {
        from: "walk",
        to: "run",
        blend_time: 0.2,
        cond: @fsm.Cond::FloatGt("speed", 2.0),
      },
    ],
  )
  let ev1 = fsm.step(1.2)
  assert_eq(ev1.length(), 1)
  assert_eq(ev1[0], "step")
  fsm.set_param("speed", @fsm.ParamValue::Float(3.5))
  let _ = fsm.step(0.1)
  assert_true(fsm.transition_weight() > 0.0)
  let _ = fsm.step(0.2)
  assert_eq(fsm.current, "run")

  let prev : @spec.Pose = {
    locals: [@spec.Transform::from_pos(0.0, 0.0, 0.0)],
  }
  let next : @spec.Pose = {
    locals: [@spec.Transform::from_pos(4.0, 0.0, 0.0)],
  }
  let inert = @fsm.Inertializer::new()
  inert.capture(prev, next, 0.5)
  let p0 = inert.apply(next)
  assert_true(approx_eq(p0.locals[0].px, 0.0, 1.0e-9))
  inert.step(0.5)
  let p_end = inert.apply(next)
  assert_true(approx_eq(p_end.locals[0].px, 4.0, 1.0e-9))
}

///|
test "3d pole two-bone ik, aim ik, foot plant and spring collision" {
  let (knee, ankle) = @ik.solve_two_bone_pole(
    (0.0, 1.0, 0.0),
    0.5,
    0.5,
    (0.0, 0.3, 0.0),
    (0.0, 0.65, 1.0),
  )
  assert_true(knee.2 > 0.0)
  assert_true(approx_eq(ankle.1, 0.3, 1.0e-4))

  let aims = @ik.solve_aim_ik([(0.0, 0.0, 0.0)], (1.0, 0.0, 0.0), {
    forward: (0.0, 0.0, 1.0),
    weights: [1.0],
  })
  assert_true(aims[0].1.abs() > 0.5)

  let fp = @ik.FootPlantSolver::new()
  let res = fp.solve(
    TestFlatGround::{ left_h: 0.2, right_h: 0.0, },
    (-0.15, 0.9, 0.0),
    (-0.15, 0.08, 0.0),
    (-0.15, 0.5, 1.0),
    (0.15, 0.9, 0.0),
    (0.15, 0.08, 0.0),
    (0.15, 0.5, 1.0),
  )
  assert_true(res.left.ankle.1 > res.right.ankle.1)

  let world = @spring.SpringWorld::new()
  world.colliders.push(
    @spring.SpringCollider::Sphere({ cx: 0.0, cy: 0.0, cz: 0.0, radius: 0.5, }),
  )
  world.chains.push(
    @spring.SpringChain::new([
      @spring.SpringNode::new(0.0, 1.0, 0.0, 0.1, 0.5, 0.0, -1.0, 0.0),
      @spring.SpringNode::new(0.0, 0.2, 0.0, 0.1, 0.5, 0.0, -1.0, 0.0),
    ]),
  )
  world.step(0.016, (0.0, 0.0, 0.0))
  let tip = world.chains[0].nodes[1]
  let d = (tip.px * tip.px + tip.py * tip.py + tip.pz * tip.pz).sqrt()
  assert_true(d >= 0.6 - 1.0e-6)
}

///|
test "retargeting, 2d weighted mesh ffd and dragonbones json loader" {
  let src_skel = @spec.Skeleton::new([
    {
      name: "hips",
      parent: -1,
      local_bind: @spec.Transform::from_pos(0.0, 1.0, 0.0),
    },
  ])
  let dst_skel = @spec.Skeleton::new([
    {
      name: "hips",
      parent: -1,
      local_bind: @spec.Transform::from_pos(0.0, 0.5, 0.0),
    },
  ])
  let sm = @sample.HumanoidMap::new()
  sm.bind(@sample.HumanoidBone::Hips, 0)
  let dm = @sample.HumanoidMap::new()
  dm.bind(@sample.HumanoidBone::Hips, 0)
  let sp : @spec.Pose = { locals: [@spec.Transform::from_pos(1.0, 1.0, 0.0)], }
  let dp = @sample.retarget_pose(src_skel, sm, sp, dst_skel, dm)
  assert_true(approx_eq(dp.locals[0].px, 0.5, 1.0e-6))

  let mesh : @d2.Mesh2D = {
    rest_verts: [(0.0, 0.0), (1.0, 0.0)],
    triangles: [],
    weights: [
      { bone_indices: [0], weights: [1.0], },
      { bone_indices: [0], weights: [1.0], },
    ],
  }
  let deformed = mesh.deform([@d2.Affine2D::from_pose(2.0, 3.0, 0.0)], ffd_deltas=[
    (0.5, 0.0),
    (0.0, 1.0),
  ])
  assert_true(approx_eq(deformed[0].0, 2.5, 1.0e-9))
  assert_true(approx_eq(deformed[1].1, 4.0, 1.0e-9))

  let db_json = "{\"armature\":[{\"name\":\"hero\",\"bone\":[{\"name\":\"root\",\"length\":10}],\"slot\":[{\"name\":\"body\",\"parent\":\"root\",\"z\":1}],\"skin\":[{\"slot\":[{\"display\":[{\"type\":\"mesh\",\"vertices\":[0,0,1,0,0,1],\"triangles\":[0,1,2],\"weights\":[1,0,1.0]}]}]}]}]}"
  let rig = Ok(@d2.load_dragonbones_json(db_json)) catch { e => Err(e) }
  match rig {
    Ok(r) => {
      assert_eq(r.name, "hero")
      assert_eq(r.bones.length(), 1)
      assert_eq(r.slots.length(), 1)
      assert_eq(r.meshes.length(), 1)
    }
    Err(_) => fail("expected DragonBones JSON to parse")
  }
}
