///|
pub fn solve_ik(
  solver : &@spec.IkSolver,
  joints : Array[(Double, Double, Double)],
  target : (Double, Double, Double),
  max_iter~ : Int32 = 20,
) -> Array[(Double, Double, Double)] {
  solver.solve(joints, target, max_iter)
}

///|
pub fn forward_kinematics(
  skel : @spec.Skeleton,
  pose : @spec.Pose,
) -> Array[@spec.Transform] {
  @sample.forward_kinematics(skel, pose)
}

///|
pub fn dual_quat_skin_point(
  world_xform : @spec.Transform,
  pt : (Double, Double, Double),
) -> (Double, Double, Double) {
  @sample.dual_quat_skin_point(world_xform, pt)
}

///|
pub fn two_bone_ik_2d(
  l1 : Double,
  l2 : Double,
  tx : Double,
  ty : Double,
) -> ((Double, Double), (Double, Double)) {
  @d2.two_bone_ik_2d(l1, l2, tx, ty)
}
