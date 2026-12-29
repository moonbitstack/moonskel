// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
test "skel law invariants" {
  assert_true(@laws.law_parent_precedes_child(-1, 0))
  assert_true(@laws.law_parent_precedes_child(0, 3))
  assert_true(@laws.law_blend_weight_clamped(0))
  assert_true(@laws.law_blend_weight_clamped(1000))
  assert_true(@laws.law_two_bone_reach_bound(3, 4, 7))
  assert_true(@laws.law_bone_count_positive(1))
  assert_true(@laws.law_chain_length_conserved(3, 5, 8))
  assert_true(@laws.law_barycentric_sum_one(300, 400))
  assert_true(@laws.law_dual_quat_hemisphere_aligned(-750))
  assert_true(@laws.law_inert_boundary_zero(42))
  assert_true(@laws.law_inert_end_converged(120, -35))
  assert_true(@laws.law_spring_sphere_nonpenetration(3, 2, 5))
  assert_true(@laws.law_root_motion_wrap_nonneg(80, 100, 20))
  assert_true(@laws.law_mask_weight_bounded(500, 800))
}
