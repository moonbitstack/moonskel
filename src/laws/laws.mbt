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
