///|
/// Configuration for slope- and step-adaptive foot-planting IK.
#derive(Eq, Debug)
pub(all) struct FootConfig {
  thigh_len : Double
  shin_len : Double
  foot_height : Double
  ray_above : Double
  ray_max_dist : Double
  max_pelvis_drop : Double
}

///|
/// Default human-scale foot-planting configuration.
pub fn FootConfig::default() -> FootConfig {
  {
    thigh_len: 0.45,
    shin_len: 0.45,
    foot_height: 0.08,
    ray_above: 0.6,
    ray_max_dist: 1.5,
    max_pelvis_drop: 0.35,
  }
}

///|
/// Solved foot-planting output for one leg.
#derive(Eq, Debug)
pub(all) struct LegIkResult {
  hip : (Double, Double, Double)
  knee : (Double, Double, Double)
  ankle : (Double, Double, Double)
  ground_normal : (Double, Double, Double)
  hit : Bool
}

///|
/// Full bipedal foot-planting result with pelvis drop and left/right leg targets.
#derive(Eq, Debug)
pub(all) struct FootPlantResult {
  pelvis_drop : Double
  left : LegIkResult
  right : LegIkResult
}

///|
/// Foot-planting IK solver decoupled from physics via the open `@spec.GroundCast` trait.
#derive(Eq, Debug)
pub(all) struct FootPlantSolver {
  cfg : FootConfig
}

///|
/// Creates a `FootPlantSolver` using `cfg`.
pub fn FootPlantSolver::new(
  cfg~ : FootConfig = FootConfig::default(),
) -> FootPlantSolver {
  { cfg, }
}

///|
/// Solves bipedal ground adaptation given hip positions, nominal ankle targets and knee poles.
pub fn FootPlantSolver::solve(
  self : FootPlantSolver,
  ground : &@spec.GroundCast,
  left_hip : (Double, Double, Double),
  left_foot : (Double, Double, Double),
  left_pole : (Double, Double, Double),
  right_hip : (Double, Double, Double),
  right_foot : (Double, Double, Double),
  right_pole : (Double, Double, Double),
) -> FootPlantResult {
  let lh = ground.cast_down(
    left_foot.0,
    left_foot.1 + self.cfg.ray_above,
    left_foot.2,
    self.cfg.ray_max_dist,
  )
  let rh = ground.cast_down(
    right_foot.0,
    right_foot.1 + self.cfg.ray_above,
    right_foot.2,
    self.cfg.ray_max_dist,
  )
  let l_delta = match lh {
    Some(h) => h.height + self.cfg.foot_height - left_foot.1
    None => 0.0
  }
  let r_delta = match rh {
    Some(h) => h.height + self.cfg.foot_height - right_foot.1
    None => 0.0
  }
  let lowest = if l_delta < r_delta { l_delta } else { r_delta }
  let drop = if lowest < 0.0 {
    if -lowest > self.cfg.max_pelvis_drop {
      -self.cfg.max_pelvis_drop
    } else {
      lowest
    }
  } else {
    0.0
  }

  let lhip = (left_hip.0, left_hip.1 + drop, left_hip.2)
  let rhip = (right_hip.0, right_hip.1 + drop, right_hip.2)
  let l_tgt = (left_foot.0, left_foot.1 + l_delta, left_foot.2)
  let r_tgt = (right_foot.0, right_foot.1 + r_delta, right_foot.2)
  let (l_knee, l_ankle) = solve_two_bone_pole(
    lhip,
    self.cfg.thigh_len,
    self.cfg.shin_len,
    l_tgt,
    left_pole,
  )
  let (r_knee, r_ankle) = solve_two_bone_pole(
    rhip,
    self.cfg.thigh_len,
    self.cfg.shin_len,
    r_tgt,
    right_pole,
  )
  let l_norm = match lh {
    Some(h) => (h.nx, h.ny, h.nz)
    None => (0.0, 1.0, 0.0)
  }
  let r_norm = match rh {
    Some(h) => (h.nx, h.ny, h.nz)
    None => (0.0, 1.0, 0.0)
  }
  {
    pelvis_drop: drop,
    left: {
      hip: lhip,
      knee: l_knee,
      ankle: l_ankle,
      ground_normal: l_norm,
      hit: lh is Some(_),
    },
    right: {
      hip: rhip,
      knee: r_knee,
      ankle: r_ankle,
      ground_normal: r_norm,
      hit: rh is Some(_),
    },
  }
}
