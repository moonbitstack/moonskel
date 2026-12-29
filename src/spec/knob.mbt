///|
/// Configuration parameters for iterative and analytic IK solvers.
#derive(Eq, Debug)
pub(all) struct IkConfig {
  tol : Double
  max_iter : Int32
  soft_lock : Double
}

///|
/// Default balanced IK configuration.
pub fn IkConfig::default() -> IkConfig {
  { tol: 1.0e-5, max_iter: 20, soft_lock: 0.995, }
}

///|
/// High-precision IK preset suitable for offline baking and close-up hands.
pub fn IkConfig::high() -> IkConfig {
  { tol: 1.0e-7, max_iter: 64, soft_lock: 0.998, }
}

///|
/// Fast IK preset suitable for distant characters and mobile targets.
pub fn IkConfig::realtime() -> IkConfig {
  { tol: 1.0e-3, max_iter: 10, soft_lock: 0.99, }
}

///|
/// Three-layer configuration resolution: base preset, optional explicit overrides.
pub fn IkConfig::resolve(
  base : IkConfig,
  tol~ : Double? = None,
  max_iter~ : Int32? = None,
  soft_lock~ : Double? = None,
) -> IkConfig {
  let t = match tol {
    Some(v) => if v > 0.0 { v } else { base.tol }
    None => base.tol
  }
  let m = match max_iter {
    Some(v) => if v >= 1 { v } else { base.max_iter }
    None => base.max_iter
  }
  let s = match soft_lock {
    Some(v) => if v < 0.5 { 0.5 } else if v > 1.0 { 1.0 } else { v }
    None => base.soft_lock
  }
  { tol: t, max_iter: m, soft_lock: s, }
}

///|
/// Configuration parameters for Verlet spring-bone secondary dynamics.
#derive(Eq, Debug)
pub(all) struct SpringConfig {
  stiffness : Double
  drag : Double
  gravity_y : Double
  substeps : Int32
}

///|
/// Default balanced spring-bone configuration aligned with `VRMC_springBone-1.0`.
pub fn SpringConfig::default() -> SpringConfig {
  { stiffness: 0.25, drag: 0.4, gravity_y: -9.81, substeps: 2, }
}

///|
/// Stiff preset for tails, antennas and heavy cloth hems.
pub fn SpringConfig::stiff() -> SpringConfig {
  { stiffness: 0.65, drag: 0.5, gravity_y: -9.81, substeps: 3, }
}

///|
/// Soft flowing preset for long hair strands and light scarves.
pub fn SpringConfig::soft() -> SpringConfig {
  { stiffness: 0.12, drag: 0.25, gravity_y: -6.0, substeps: 2, }
}

///|
/// Three-layer configuration resolution for spring-bone simulation.
pub fn SpringConfig::resolve(
  base : SpringConfig,
  stiffness~ : Double? = None,
  drag~ : Double? = None,
  gravity_y~ : Double? = None,
  substeps~ : Int32? = None,
) -> SpringConfig {
  let k = match stiffness {
    Some(v) => if v < 0.0 { 0.0 } else if v > 1.0 { 1.0 } else { v }
    None => base.stiffness
  }
  let d = match drag {
    Some(v) => if v < 0.0 { 0.0 } else if v > 1.0 { 1.0 } else { v }
    None => base.drag
  }
  let g = match gravity_y {
    Some(v) => v
    None => base.gravity_y
  }
  let n = match substeps {
    Some(v) => if v >= 1 { v } else { base.substeps }
    None => base.substeps
  }
  { stiffness: k, drag: d, gravity_y: g, substeps: n, }
}

///|
/// Configuration parameters for `SoaClip` quantization and keyframe reduction.
#derive(Eq, Debug)
pub(all) struct CompressConfig {
  pos_tol : Double
  rot_tol : Double
  scale_tol : Double
}

///|
/// Default compression tolerance matching `ozz-animation` medium quality.
pub fn CompressConfig::default() -> CompressConfig {
  { pos_tol: 1.0e-3, rot_tol: 2.0e-3, scale_tol: 1.0e-3, }
}

///|
/// High-fidelity compression preset with minimal error.
pub fn CompressConfig::high() -> CompressConfig {
  { pos_tol: 1.0e-4, rot_tol: 5.0e-4, scale_tol: 1.0e-4, }
}

///|
/// Aggressive compression preset for memory-constrained builds.
pub fn CompressConfig::compact() -> CompressConfig {
  { pos_tol: 5.0e-3, rot_tol: 1.0e-2, scale_tol: 5.0e-3, }
}

///|
/// Three-layer configuration resolution for clip compression.
pub fn CompressConfig::resolve(
  base : CompressConfig,
  pos_tol~ : Double? = None,
  rot_tol~ : Double? = None,
  scale_tol~ : Double? = None,
) -> CompressConfig {
  let pt = match pos_tol {
    Some(v) => if v >= 0.0 { v } else { base.pos_tol }
    None => base.pos_tol
  }
  let rt = match rot_tol {
    Some(v) => if v >= 0.0 { v } else { base.rot_tol }
    None => base.rot_tol
  }
  let st = match scale_tol {
    Some(v) => if v >= 0.0 { v } else { base.scale_tol }
    None => base.scale_tol
  }
  { pos_tol: pt, rot_tol: rt, scale_tol: st, }
}
