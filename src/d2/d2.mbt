///|
#derive(Eq, Debug)
pub(all) struct Bone2D {
  name : String
  parent : Int32
  length : Double
  angle_rad : Double
}

///|
pub fn fk_2d(bones : Array[Bone2D]) -> Array[(Double, Double)] {
  let tips : Array[(Double, Double)] = []
  let world_ang : Array[Double] = []
  for i = 0; i < bones.length(); i = i + 1 {
    let b = bones[i]
    let (bx, by, pang) = if b.parent < 0 || b.parent >= i {
      (0.0, 0.0, 0.0)
    } else {
      (tips[b.parent].0, tips[b.parent].1, world_ang[b.parent])
    }
    let ang = pang + b.angle_rad
    world_ang.push(ang)
    tips.push((bx + b.length * @math.cos(ang), by + b.length * @math.sin(ang)))
  }
  tips
}

///|
pub fn two_bone_ik_2d(
  l1 : Double,
  l2 : Double,
  tx : Double,
  ty : Double,
) -> ((Double, Double), (Double, Double)) {
  let (j, e) = @ik.solve_two_bone_ik((0.0, 0.0, 0.0), l1, l2, (tx, ty, 0.0))
  ((j.0, j.1), (e.0, e.1))
}
