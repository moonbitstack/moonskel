///|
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
pub fn law_blend_weight_clamped(
  w : Int32,
) -> Bool where {
  proof_require: w >= 0 && w <= 1000,
  proof_ensure: res => res == true,
} {
  w >= 0 && w <= 1000
}

///|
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
pub fn law_bone_count_positive(
  n : Int32,
) -> Bool where {
  proof_require: n >= 1,
  proof_ensure: res => res == true,
} {
  n >= 1
}

///|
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
