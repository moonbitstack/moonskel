<p align="center"><img src="docs/assets/logo.svg" width="116" height="116" alt="moonskel"></p>

# moonskel

Skeletal animation in pure MoonBit: skeletons and poses, quaternion SLERP clip sampling, pose blending, dual-quaternion skinning, two-bone, FABRIK and CCD inverse kinematics, and planar 2D bones.

<p align="center">
  <a href="https://moonbitstack.github.io/moonskel/"><b>Home</b></a> ·
  <a href="https://moonbitstack.github.io/moonskel/guide.html"><b>Guide</b></a> ·
  <a href="https://moonbitstack.github.io/moonskel/api.html"><b>API reference</b></a> ·
  <a href="https://moonbitstack.github.io/moonskel/demo.html"><b>Live lab</b></a> ·
  <a href="https://mooncakes.io/docs/moonbitstack/moonskel"><b>mooncakes</b></a>
</p>

## What it does

- **Pose** — stores bones as flat parent-before-child arrays and composes local poses into world transforms with `forward_kinematics`.
- **Sample** — blends the keyframes around a playhead with quaternion SLERP in `sample_clip`; `slerp` and `blend_transform` are exported too.
- **Blend** — mixes two poses by weight with `blend_poses` and fades between states with `AnimStateMachine`.
- **Skin** — carries rest vertices through a bone world transform with `dual_quat_skin_point`, built on `moonmath.DualQuat`.
- **Reach** — solves two-bone targets analytically, and longer chains with the FABRIK or CCD `IkSolver`, or planar rigs with `d2`.

## Packages

| Package | Contents |
|:--|:--|
| `moonskel` | Facade: `solve_ik`, `forward_kinematics`, `dual_quat_skin_point`, `two_bone_ik_2d`. |
| `moonskel/spec` | `Transform`, `Bone`, `Skeleton`, `Keyframe`, `Clip`, `Pose`, open `IkSolver` trait. |
| `moonskel/sample` | `slerp`, `blend_transform`, `blend_poses`, `sample_clip`, `forward_kinematics`, `dual_quat_skin_point`, `AnimStateMachine`. |
| `moonskel/ik` | `solve_two_bone_ik`, `FabrikSolver`, `CcdSolver`. |
| `moonskel/d2` | `Bone2D`, `fk_2d`, `two_bone_ik_2d`. |
| `moonskel/laws` | Five proof laws checked with `moon prove src/laws`. |

## Quick start

```sh
moon add moonbitstack/moonskel
```

```moonbit
test "readme quick start" {
  let (joint, end) = @moonskel.two_bone_ik_2d(3.0, 4.0, 5.0, 0.0)
  assert_true((joint.0 - 1.8).abs() < 1.0e-4)
  assert_true((end.0 - 5.0).abs() < 1.0e-4)
}
```

## Sample, blend and reach

```moonbit
test "readme blend and reach" {
  let a : @spec.Pose = { locals: [@spec.Transform::from_pos(0.0, 0.0, 0.0)] }
  let b : @spec.Pose = { locals: [@spec.Transform::from_pos(4.0, 0.0, 0.0)] }
  let mid = @sample.blend_poses(a, b, 0.25)
  assert_true((mid.locals[0].px - 1.0).abs() < 1.0e-6)

  let chain = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (4.0, 0.0, 0.0)]
  let solved = @moonskel.solve_ik(@ik.FabrikSolver::new(), chain, (2.5, 1.5, 0.0), max_iter=30)
  assert_true((solved[2].0 - 2.5).abs() < 1.0e-3)
}
```

## Site

The papercraft edition lives in `docs/`: the home page poses a paper puppet with the library compiled to JavaScript, the guide walks every package, the lab lets you drag a target through all three IK solvers and slide a blend weight, and the API reference lists every public item.

## Conformance

CI verifies all targets on `ubuntu-26.04`, `macos-26`, and `windows-2025`, and runs a parallel `conformance` job covering `moon prove src/laws` formal invariants, `scripts/verify_skel_ref.py`, `moon test` conformance suite. An `e2e` job also exercises the rendered user-facing interface.
