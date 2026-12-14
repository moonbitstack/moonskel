///|
fn main {
  let (j, e) = @moonskel.two_bone_ik_2d(3.0, 4.0, 5.0, 0.0)
  println(
    "2-bone IK joint=(" +
    j.0.to_string() +
    "," +
    j.1.to_string() +
    ") end=(" +
    e.0.to_string() +
    "," +
    e.1.to_string() +
    ")",
  )
  let fabrik = @ik.FabrikSolver::new()
  let pts = @moonskel.solve_ik(
    fabrik,
    [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (4.0, 0.0, 0.0)],
    (2.5, 1.5, 0.0),
    max_iter=30,
  )
  let tip = pts[2]
  println("FABRIK tip=(" + tip.0.to_string() + "," + tip.1.to_string() + ")")
}
