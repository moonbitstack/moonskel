///|
/// Solves inverse kinematics for a joint chain with any `IkSolver` implementation.
///
/// - `solver` — iterative solver used to solve the chain.
/// - `joints` — joint positions, root first, with fixed bone lengths between neighbours.
/// - `target` — desired end-effector position.
/// - `max_iter` — iteration budget; defaults to `20`.
pub fn solve_ik(
  solver : &@spec.IkSolver,
  joints : Array[(Double, Double, Double)],
  target : (Double, Double, Double),
  max_iter~ : Int32 = 20,
) -> Array[(Double, Double, Double)] {
  solver.solve(joints, target, max_iter)
}

///|
/// Computes world transforms for every bone from a skeleton and a local pose.
///
/// Bones are processed in skeleton order; missing pose entries fall back to the bone bind transform.
/// Returns one world transform per bone.
pub fn forward_kinematics(
  skel : @spec.Skeleton,
  pose : @spec.Pose,
) -> Array[@spec.Transform] {
  @sample.forward_kinematics(skel, pose)
}

///|
/// Skins one rest vertex with a bone world transform using a dual quaternion built from `moonmath.DualQuat`.
///
/// - `world_xform` — world transform of the skinning bone.
/// - `pt` — rest-pose vertex position.
///
/// Returns the deformed vertex position.
pub fn dual_quat_skin_point(
  world_xform : @spec.Transform,
  pt : (Double, Double, Double),
) -> (Double, Double, Double) {
  @sample.dual_quat_skin_point(world_xform, pt)
}

///|
/// Convenience wrapper around `@d2.two_bone_ik_2d` with the root at the origin.
///
/// - `l1` — length of the first bone.
/// - `l2` — length of the second bone.
/// - `tx` — target x coordinate.
/// - `ty` — target y coordinate.
///
/// Returns `(joint, end_effector)`; unreachable targets are clamped to the reach boundary.
pub fn two_bone_ik_2d(
  l1 : Double,
  l2 : Double,
  tx : Double,
  ty : Double,
) -> ((Double, Double), (Double, Double)) {
  @d2.two_bone_ik_2d(l1, l2, tx, ty)
}
