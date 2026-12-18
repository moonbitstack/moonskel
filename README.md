<p align="center"><img src="docs/assets/logo.svg" width="116" height="116" alt="moonskel"></p>

# moonskel

2D and 3D skeletal animation, quaternion SLERP clip sampling, Dual-Quaternion Skinning (`moonmath.DualQuat`), blend state machines, and Two-Bone/FABRIK/CCD inverse kinematics in pure MoonBit.

## Packages

- `spec` — `Transform`, `Bone`, `Skeleton`, `Clip`, `Pose`, and open `IkSolver` trait.
- `sample` — `forward_kinematics`, `slerp`, `sample_clip`, `blend_poses`, `dual_quat_skin_point`, and `AnimStateMachine`.
- `ik` — `solve_two_bone_ik`, `FabrikSolver`, and `CcdSolver`.
- `d2` — `Bone2D`, `fk_2d`, and `two_bone_ik_2d`.

## Quick Start

```moonbit
test "readme quick start" {
  let (_, e) = @moonskel.two_bone_ik_2d(3.0, 4.0, 5.0, 0.0)
  assert_true((e.0 - 5.0).abs() < 1.0e-4)
}
```

## Conformance

- FK/IK dual-quaternion skinning, FABRIK/CCD convergence, and clip blending laws proved in `src/laws` (`moon prove src/laws`) and checked via `scripts/verify_skel_ref.py`.
