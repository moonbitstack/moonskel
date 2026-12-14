---
name: moonskel
description: Use when building skeletal rigs, FK/SLERP clip sampling, DualQuat skinning, or Two-Bone/FABRIK/CCD inverse kinematics in MoonBit with moonskel.
---

# moonskel

## Core Workflow

1. Define a `@spec.Skeleton` and sample `@spec.Clip` or `@spec.Pose` via `@sample.forward_kinematics`.
2. Skin vertices using `@moonskel.dual_quat_skin_point`.
3. Solve inverse kinematics with `@moonskel.two_bone_ik_2d` or `@moonskel.solve_ik` (`@ik.FabrikSolver` / `@ik.CcdSolver`).
