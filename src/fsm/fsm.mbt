///|
/// Typed parameter value stored on an `AnimFsm` blackboard.
#derive(Eq, Debug)
pub(all) enum ParamValue {
  Bool(Bool)
  Int(Int32)
  Float(Double)
}

///|
/// Guard condition evaluated against the `AnimFsm` parameter blackboard.
#derive(Eq, Debug)
pub(all) enum Cond {
  BoolEq(String, Bool)
  FloatGt(String, Double)
  FloatLt(String, Double)
  IntEq(String, Int32)
  And(Cond, Cond)
  Not(Cond)
}

///|
/// Keyframe notification event fired when a state's playback crosses `time`.
#derive(Eq, Debug)
pub(all) struct AnimNotify {
  time : Double
  name : String
}

///|
/// Shared normalized playback phase group so locomotion states align footfalls on transition.
#derive(Eq, Debug)
pub(all) struct SyncGroup {
  name : String
  mut phase : Double
}

///|
/// Creates a new sync group starting at phase `0.0`.
pub fn SyncGroup::new(name : String) -> SyncGroup {
  { name, phase: 0.0, }
}

///|
/// State definition inside an `AnimFsm`.
#derive(Eq, Debug)
pub(all) struct StateDef {
  name : String
  duration : Double
  looping : Bool
  sync_group : String?
  notifies : Array[AnimNotify]
}

///|
/// Conditional transition rule between two states.
#derive(Eq, Debug)
pub(all) struct TransitionDef {
  from : String
  to : String
  blend_time : Double
  cond : Cond
}

///|
/// Active transition record for interruptible blending.
#derive(Eq, Debug)
pub(all) struct ActiveTransition {
  to : String
  blend_time : Double
  mut elapsed : Double
}

///|
/// Parameter-driven animation state machine with `SyncGroup` phase alignment and `AnimNotify`.
#derive(Debug)
pub(all) struct AnimFsm {
  states : Array[StateDef]
  transitions : Array[TransitionDef]
  param_names : Array[String]
  param_values : Array[ParamValue]
  sync_groups : Array[SyncGroup]
  mut current : String
  mut state_time : Double
  mut active : ActiveTransition?
}

///|
/// Creates an `AnimFsm` resting in `initial`.
pub fn AnimFsm::new(
  initial : String,
  states : Array[StateDef],
  transitions : Array[TransitionDef],
) -> AnimFsm {
  let sync_groups : Array[SyncGroup] = []
  for s in states {
    match s.sync_group {
      None => ()
      Some(gname) => {
        let mut found = false
        for g in sync_groups {
          if g.name == gname {
            found = true
            break
          }
        }
        if !found {
          sync_groups.push(SyncGroup::new(gname))
        }
      }
    }
  }
  {
    states,
    transitions,
    param_names: [],
    param_values: [],
    sync_groups,
    current: initial,
    state_time: 0.0,
    active: None,
  }
}

///|
/// Sets a named parameter on the FSM blackboard.
pub fn AnimFsm::set_param(
  self : AnimFsm,
  name : String,
  value : ParamValue,
) -> Unit {
  for i = 0; i < self.param_names.length(); i = i + 1 {
    if self.param_names[i] == name {
      self.param_values[i] = value
      return
    }
  }
  self.param_names.push(name)
  self.param_values.push(value)
}

///|
/// Reads a named parameter from the FSM blackboard, or returns `None`.
pub fn AnimFsm::get_param(self : AnimFsm, name : String) -> ParamValue? {
  for i = 0; i < self.param_names.length(); i = i + 1 {
    if self.param_names[i] == name {
      return Some(self.param_values[i])
    }
  }
  None
}

///|
fn AnimFsm::eval_cond(self : AnimFsm, cond : Cond) -> Bool {
  match cond {
    BoolEq(k, v) =>
      match self.get_param(k) {
        Some(ParamValue::Bool(b)) => b == v
        _ => false
      }
    FloatGt(k, v) =>
      match self.get_param(k) {
        Some(ParamValue::Float(f)) => f > v
        _ => false
      }
    FloatLt(k, v) =>
      match self.get_param(k) {
        Some(ParamValue::Float(f)) => f < v
        _ => false
      }
    IntEq(k, v) =>
      match self.get_param(k) {
        Some(ParamValue::Int(n)) => n == v
        _ => false
      }
    And(a, b) => self.eval_cond(a) && self.eval_cond(b)
    Not(a) => !self.eval_cond(a)
  }
}

///|
fn AnimFsm::find_state(self : AnimFsm, name : String) -> StateDef? {
  for s in self.states {
    if s.name == name {
      return Some(s)
    }
  }
  None
}

///|
fn AnimFsm::sync_phase(self : AnimFsm, name : String) -> Double {
  for g in self.sync_groups {
    if g.name == name {
      return g.phase
    }
  }
  0.0
}

///|
fn AnimFsm::set_sync_phase(
  self : AnimFsm,
  name : String,
  phase : Double,
) -> Unit {
  for g in self.sync_groups {
    if g.name == name {
      g.phase = phase
      return
    }
  }
}

///|
/// Advances the FSM by `dt` seconds and returns all `AnimNotify` event names crossed during the step.
pub fn AnimFsm::step(self : AnimFsm, dt : Double) -> Array[String] {
  let fired : Array[String] = []
  let prev_t = self.state_time
  let mut next_t = prev_t + dt

  match self.find_state(self.current) {
    None => self.state_time = next_t
    Some(st) => {
      let dur = if st.duration > 1.0e-12 { st.duration } else { 1.0e-12 }
      if st.looping {
        // Count wraps so large dt never drops or duplicates notify events
        let mut cursor = prev_t
        let mut rem = dt
        while rem > 0.0 {
          let to_end = dur - cursor
          let seg_end = if rem < to_end { cursor + rem } else { dur }
          for n in st.notifies {
            if n.time > cursor && n.time <= seg_end {
              fired.push(n.name)
            }
          }
          if rem >= to_end {
            rem -= to_end
            cursor = 0.0
            // Handle notifies anchored exactly at 0.0 on wrap
            for n in st.notifies {
              if n.time == 0.0 {
                fired.push(n.name)
              }
            }
          } else {
            cursor = seg_end
            rem = 0.0
          }
        }
        next_t = cursor
      } else {
        if next_t > dur {
          next_t = dur
        }
        for n in st.notifies {
          if n.time > prev_t && n.time <= next_t {
            fired.push(n.name)
          }
        }
      }
      self.state_time = next_t
      match st.sync_group {
        Some(gname) => self.set_sync_phase(gname, next_t / dur)
        None => ()
      }
    }
  }

  // Evaluate transition rules
  if self.active is None {
    for tr in self.transitions {
      if tr.from == self.current && self.eval_cond(tr.cond) {
        let bt = if tr.blend_time > 1.0e-6 { tr.blend_time } else { 1.0e-6 }
        self.active = Some({ to: tr.to, blend_time: bt, elapsed: 0.0, })
        break
      }
    }
  }

  // Advance active transition
  match self.active {
    None => ()
    Some(tr) => {
      tr.elapsed += dt
      if tr.elapsed >= tr.blend_time {
        let dst_name = tr.to
        let prev_group = match self.find_state(self.current) {
          Some(s) => s.sync_group
          None => None
        }
        self.current = dst_name
        self.active = None
        // Align phase if both states belong to the same SyncGroup
        match (self.find_state(dst_name), prev_group) {
          (Some(dst), Some(pg)) =>
            match dst.sync_group {
              Some(dg) =>
                if dg == pg && dst.duration > 1.0e-12 {
                  self.state_time = self.sync_phase(dg) * dst.duration
                } else {
                  self.state_time = 0.0
                }
              None => self.state_time = 0.0
            }
          _ => self.state_time = 0.0
        }
      }
    }
  }
  fired
}

///|
/// Returns the current transition blend weight in `[0, 1]`, or `0.0` when idle.
pub fn AnimFsm::transition_weight(self : AnimFsm) -> Double {
  match self.active {
    None => 0.0
    Some(tr) => {
      let w = tr.elapsed / tr.blend_time
      if w < 0.0 {
        0.0
      } else if w > 1.0 {
        1.0
      } else {
        w
      }
    }
  }
}
