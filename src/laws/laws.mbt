///|
/// Law: a child bone index is strictly greater than its parent index (or a root uses `-1`).
///
/// - `parent` — parent bone index, `-1` for a root.
/// - `child` — child bone index.
pub fn law_parent_precedes_child(
  parent : Int32,
  child : Int32,
) -> Bool where {
  proof_require: parent < child && parent >= -1 && child >= 0,
  proof_ensure: res => res == true,
} {
  parent < child
}

///|
/// Law: a blend weight scaled to thousandths stays inside its valid range.
///
/// - `w` — blend weight in thousandths, between `0` and `1000`.
pub fn law_blend_weight_clamped(
  w : Int32,
) -> Bool where {
  proof_require: w >= 0 && w <= 1000,
  proof_ensure: res => res == true,
} {
  w >= 0 && w <= 1000
}

///|
/// Law: a reachable two-bone target is no farther than the sum of both bone lengths.
///
/// - `l1` — length of the first bone.
/// - `l2` — length of the second bone.
/// - `dist` — distance from the root to the target, in whole units.
pub fn law_two_bone_reach_bound(
  l1 : Int32,
  l2 : Int32,
  dist : Int32,
) -> Bool where {
  proof_require: l1 > 0 && l2 > 0 && dist >= 0 && dist <= l1 + l2,
  proof_ensure: res => res == true,
} {
  dist <= l1 + l2
}

///|
/// Law: a skeleton always contains at least one bone.
///
/// - `n` — bone count.
pub fn law_bone_count_positive(
  n : Int32,
) -> Bool where {
  proof_require: n >= 1,
  proof_ensure: res => res == true,
} {
  n >= 1
}

///|
/// Law: a chain total equals the sum of its two segment lengths and is at least each segment.
///
/// - `seg1` — first segment length.
/// - `seg2` — second segment length.
/// - `total` — combined chain length, required to equal `seg1 + seg2`.
pub fn law_chain_length_conserved(
  seg1 : Int32,
  seg2 : Int32,
  total : Int32,
) -> Bool where {
  proof_require: seg1 >= 0 && seg2 >= 0 && total == seg1 + seg2,
  proof_ensure: res => res == true,
} {
  total >= seg1 && total >= seg2
}

///|
/// Law: interior triangle barycentric coordinates sum to unity (`1000` in milli-units).
pub fn law_barycentric_sum_one(
  v : Int32,
  w : Int32,
) -> Bool where {
  proof_require: v >= 0 && w >= 0 && v + w <= 1000,
  proof_ensure: res => res == true,
} {
  let u = 1000 - v - w
  u >= 0 && u + v + w == 1000
}

///|
/// Law: flipping a dual quaternion sign when `dot < 0` guarantees non-negative hemisphere alignment.
pub fn law_dual_quat_hemisphere_aligned(
  dot : Int32,
) -> Bool where {
  proof_require: dot >= -1000 && dot <= 1000,
  proof_ensure: res => res == true,
} {
  let aligned = if dot < 0 { -dot } else { dot }
  aligned >= 0
}

///|
/// Law: quintic inertializer offset at `t == 0` equals the captured initial offset `x0`.
pub fn law_inert_boundary_zero(
  x0 : Int32,
) -> Bool where {
  proof_require: x0 >= -10000 && x0 <= 10000,
  proof_ensure: res => res == true,
} {
  let s = 0
  let out = x0 * (1 - s)
  out == x0
}

///|
/// Law: quintic inertializer offset at `t == duration` (`s == 1`) decays exactly to zero.
pub fn law_inert_end_converged(
  x0 : Int32,
  vt : Int32,
) -> Bool where {
  proof_require: x0 >= -1000 && x0 <= 1000 && vt >= -1000 && vt <= 1000,
  proof_ensure: res => res == true,
} {
  let pos_basis = 1 - 10 + 15 - 6
  let vel_basis = 1 - 6 + 8 - 3
  x0 * pos_basis + vt * vel_basis == 0
}

///|
/// Law: after sphere collision push-out, the center distance is at least `r_bone + r_sphere`.
pub fn law_spring_sphere_nonpenetration(
  dist : Int32,
  r_bone : Int32,
  r_sphere : Int32,
) -> Bool where {
  proof_require: r_bone >= 0 &&
  r_sphere >= 0 &&
  dist >= 0 &&
  r_bone <= 10000 &&
  r_sphere <= 10000,
  proof_ensure: res => res == true,
} {
  let min_d = r_bone + r_sphere
  let pushed = if dist < min_d { min_d } else { dist }
  pushed >= min_d
}

///|
/// Law: looping root-motion wrap delta stays non-negative for monotonic forward progress.
pub fn law_root_motion_wrap_nonneg(
  p0 : Int32,
  p_end : Int32,
  p1 : Int32,
) -> Bool where {
  proof_require: p0 >= 0 &&
  p_end >= p0 &&
  p1 >= 0 &&
  p_end <= 10000 &&
  p1 <= 10000,
  proof_ensure: res => res == true,
} {
  let delta = p_end - p0 + p1
  delta >= 0
}

///|
/// Law: bone mask weight clamping keeps effective layered blend weight inside `[0, 1000]`.
pub fn law_mask_weight_bounded(
  global_w : Int32,
  mask_w : Int32,
) -> Bool where {
  proof_require: global_w >= 0 &&
  global_w <= 1000 &&
  mask_w >= 0 &&
  mask_w <= 1000,
  proof_ensure: res => res == true,
} {
  let prod = global_w * mask_w / 1000
  prod >= 0 && prod <= 1000
}
