---
name: moonskel
description: "Use when rigging 2D or 3D skeletal animation in MoonBit with moonskel: building skeletons and poses, sampling clips with quaternion SLERP, blending poses, dual-quaternion skinning, or solving two-bone, FABRIK, CCD and planar IK."
---

# moonskel

Add the module with `moon add moonbitstack/moonskel`. Import `moonbitstack/moonskel` (alias `@moonskel`) and the packages you need: `moonskel/spec` (`@spec`), `moonskel/sample` (`@sample`), `moonskel/ik` (`@ik`), `moonskel/d2` (`@d2`).

## Sample a clip and skin a vertex

Define bones parent-before-child with `parent: -1` for a root. A `Pose` holds one local transform per bone; `forward_kinematics` turns it into world transforms, and `dual_quat_skin_point` carries a rest vertex through one world bone.

```moonbit
test "moonskel: sample and skin" {
  let bones : Array[@spec.Bone] = [
    { name: "root", parent: -1, local_bind: @spec.Transform::from_pos(1.0, 2.0, 0.0) },
    { name: "arm", parent: 0, local_bind: @spec.Transform::from_pos(3.0, 0.0, 0.0) },
  ]
  let skel = @spec.Skeleton::new(bones)
  let pose : @spec.Pose = { locals: [bones[0].local_bind, bones[1].local_bind] }
  let world = @moonskel.forward_kinematics(skel, pose)
  let (x, y, _) = @moonskel.dual_quat_skin_point(world[1], (0.5, 0.0, 0.0))
  assert_true((x - 4.5).abs() < 1.0e-4 && (y - 2.0).abs() < 1.0e-4)
}
```

A `Clip` keyframes bones by index and time; `@sample.sample_clip` blurs the two keyframes around the playhead with SLERP, and `@sample.blend_poses(a, b, w)` mixes two poses. `@sample.AnimStateMachine` reports the blend weight for a timed state change.

## Reach a target

`@moonskel.two_bone_ik_2d(l1, l2, tx, ty)` returns `(joint, end_effector)` relative to the origin and clamps unreachable targets. For longer chains, `@moonskel.solve_ik` accepts a `FabrikSolver` or `CcdSolver`; the root stays anchored and bone lengths between joints are preserved.

```moonbit
test "moonskel: reach" {
  let (joint, end) = @moonskel.two_bone_ik_2d(3.0, 4.0, 5.0, 0.0)
  assert_true((joint.0 - 1.8).abs() < 1.0e-4 && (end.0 - 5.0).abs() < 1.0e-4)
  let chain = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (4.0, 0.0, 0.0)]
  let fabrik = @moonskel.solve_ik(@ik.FabrikSolver::new(), chain, (2.5, 1.5, 0.0), max_iter=30)
  let ccd = @moonskel.solve_ik(@ik.CcdSolver::new(), chain, (2.5, 1.5, 0.0), max_iter=40)
  assert_true((fabrik[2].0 - 2.5).abs() < 1.0e-3)
  assert_true((ccd[2].0 - 2.5).abs() < 1.0e-2)
}
```

## Rules that avoid surprises

- Keep bones in parent-before-child order; a parent index must be smaller than the child index.
- `Bone2D.angle_rad` is in radians; `@d2.fk_2d` returns one tip per bone, and `@d2.two_bone_ik_2d` is rooted at the origin.
- `blend_poses` produces as many locals as the shorter pose; missing pose entries fall back to the bone bind transforms.
- `solve_ik` takes 3D joints `(x, y, z)`. For planar rigs pass `z = 0.0` or use the `d2` package.
