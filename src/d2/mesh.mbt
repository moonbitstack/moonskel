///|
/// Up-to-4 bone linear skinning influence for a single 2D mesh vertex.
#derive(Eq, Debug)
pub(all) struct VertexWeight2D {
  bone_indices : Array[Int32]
  weights : Array[Double]
}

///|
/// Planar affine bone transform `(tx, ty, cos_a, sin_a)` for 2D mesh skinning.
#derive(Eq, Debug)
pub(all) struct Affine2D {
  tx : Double
  ty : Double
  c : Double
  s : Double
}

///|
/// Creates an `Affine2D` from position `(tx, ty)` and rotation angle `angle_rad`.
pub fn Affine2D::from_pose(
  tx : Double,
  ty : Double,
  angle_rad : Double,
) -> Affine2D {
  { tx, ty, c: @math.cos(angle_rad), s: @math.sin(angle_rad), }
}

///|
/// Transforms a 2D point by this affine transform.
pub fn Affine2D::apply(
  self : Affine2D,
  x : Double,
  y : Double,
) -> (Double, Double) {
  (self.tx + x * self.c - y * self.s, self.ty + x * self.s + y * self.c)
}

///|
/// Weighted 2D polygon mesh supporting up to 4 bone influences per vertex and FFD deltas.
#derive(Eq, Debug)
pub(all) struct Mesh2D {
  rest_verts : Array[(Double, Double)]
  triangles : Array[(Int32, Int32, Int32)]
  weights : Array[VertexWeight2D]
}

///|
/// Deforms all mesh vertices using `bone_world` transforms and optional free-form deformation deltas.
pub fn Mesh2D::deform(
  self : Mesh2D,
  bone_world : Array[Affine2D],
  ffd_deltas~ : Array[(Double, Double)] = [],
) -> Array[(Double, Double)] {
  let out : Array[(Double, Double)] = []
  for i = 0; i < self.rest_verts.length(); i = i + 1 {
    let base = self.rest_verts[i]
    let (fx, fy) = if i < ffd_deltas.length() {
      (base.0 + ffd_deltas[i].0, base.1 + ffd_deltas[i].1)
    } else {
      base
    }
    if i >= self.weights.length() || self.weights[i].bone_indices.length() == 0 {
      out.push((fx, fy))
      continue
    }
    let vw = self.weights[i]
    let n = if vw.bone_indices.length() < vw.weights.length() {
      vw.bone_indices.length()
    } else {
      vw.weights.length()
    }
    let limit = if n < 4 { n } else { 4 }
    let mut ox = 0.0
    let mut oy = 0.0
    let mut wsum = 0.0
    for k = 0; k < limit; k = k + 1 {
      let bi = vw.bone_indices[k]
      let w = vw.weights[k]
      if bi >= 0 && bi < bone_world.length() && w > 0.0 {
        let p = bone_world[bi].apply(fx, fy)
        ox += p.0 * w
        oy += p.1 * w
        wsum += w
      }
    }
    if wsum > 1.0e-12 {
      out.push((ox / wsum, oy / wsum))
    } else {
      out.push((fx, fy))
    }
  }
  out
}

///|
/// Imported `DragonBones` 5.5 armature definition.
#derive(Eq, Debug)
pub(all) struct DragonBonesRig {
  name : String
  bones : Array[Bone2D]
  slots : Array[Slot2D]
  meshes : Array[Mesh2D]
}

///|
fn json_double(
  obj : Map[String, Json],
  key : String,
  fallback : Double,
) -> Double {
  match obj.get(key) {
    Some(Json::Number(n, ..)) => n
    _ => fallback
  }
}

///|
fn json_string(
  obj : Map[String, Json],
  key : String,
  fallback : String,
) -> String {
  match obj.get(key) {
    Some(Json::String(s)) => s
    _ => fallback
  }
}

///|
fn json_int(obj : Map[String, Json], key : String, fallback : Int32) -> Int32 {
  match obj.get(key) {
    Some(Json::Number(n, ..)) => n.to_int()
    _ => fallback
  }
}

///|
/// Parses a `DragonBones` JSON document into a `DragonBonesRig`.
///
/// Raises `@spec.SkelError::ParseError` when the JSON is malformed or missing `armature`.
pub fn load_dragonbones_json(
  text : String,
) -> DragonBonesRig raise @spec.SkelError {
  let root = @moonjson.loads(text, flavor=@moonjson.strict) catch {
    err => raise @spec.SkelError::ParseError(err.message())
  }
  let top = match root {
    Json::Object(m) => m
    _ => raise @spec.SkelError::ParseError("expected JSON object at root")
  }
  let arm_arr = match top.get("armature") {
    Some(Json::Array(arr)) => arr
    _ => raise @spec.SkelError::ParseError("missing armature array")
  }
  if arm_arr.length() == 0 {
    raise @spec.SkelError::ParseError("armature array is empty")
  }
  let arm = match arm_arr[0] {
    Json::Object(m) => m
    _ => raise @spec.SkelError::ParseError("armature entry must be an object")
  }
  let rig_name = json_string(arm, "name", "armature")
  let bone_names : Array[String] = []
  let bones : Array[Bone2D] = []
  match arm.get("bone") {
    Some(Json::Array(b_arr)) =>
      for item in b_arr {
        match item {
          Json::Object(bm) => {
            let bname = json_string(bm, "name", "")
            let pname = json_string(bm, "parent", "")
            let mut pidx = -1
            if pname != "" {
              for i = 0; i < bone_names.length(); i = i + 1 {
                if bone_names[i] == pname {
                  pidx = i
                  break
                }
              }
            }
            let length = json_double(bm, "length", 0.0)
            let mut ang = 0.0
            let mut sx = 1.0
            let mut sy = 1.0
            match bm.get("transform") {
              Some(Json::Object(tm)) => {
                ang = json_double(tm, "skX", 0.0) * @math.PI / 180.0
                sx = json_double(tm, "scX", 1.0)
                sy = json_double(tm, "scY", 1.0)
              }
              _ => ()
            }
            bone_names.push(bname)
            bones.push({
              name: bname,
              parent: pidx,
              length,
              angle_rad: ang,
              sx,
              sy,
              shear_x: 0.0,
              shear_y: 0.0,
            })
          }
          _ => ()
        }
      }
    _ => ()
  }
  let slots : Array[Slot2D] = []
  match arm.get("slot") {
    Some(Json::Array(s_arr)) =>
      for i = 0; i < s_arr.length(); i = i + 1 {
        match s_arr[i] {
          Json::Object(sm) => {
            let sname = json_string(sm, "name", "")
            let pname = json_string(sm, "parent", "")
            let mut bidx = -1
            for k = 0; k < bone_names.length(); k = k + 1 {
              if bone_names[k] == pname {
                bidx = k
                break
              }
            }
            let z = json_int(sm, "z", i)
            slots.push({
              name: sname,
              bone_idx: bidx,
              draw_order: z,
              attachment: None,
            })
          }
          _ => ()
        }
      }
    _ => ()
  }
  let meshes : Array[Mesh2D] = []
  match arm.get("skin") {
    Some(Json::Array(sk_arr)) =>
      for sk in sk_arr {
        match sk {
          Json::Object(skm) =>
            match skm.get("slot") {
              Some(Json::Array(ss)) =>
                for sl in ss {
                  match sl {
                    Json::Object(slm) =>
                      match slm.get("display") {
                        Some(Json::Array(ds)) =>
                          for d in ds {
                            match d {
                              Json::Object(dm) =>
                                if json_string(dm, "type", "") == "mesh" {
                                  let verts : Array[(Double, Double)] = []
                                  match dm.get("vertices") {
                                    Some(Json::Array(vs)) => {
                                      let mut vi = 0
                                      while vi + 1 < vs.length() {
                                        match (vs[vi], vs[vi + 1]) {
                                          (
                                            Json::Number(x, ..),
                                            Json::Number(y, ..),
                                          ) => verts.push((x, y))
                                          _ => ()
                                        }
                                        vi += 2
                                      }
                                    }
                                    _ => ()
                                  }
                                  let tris : Array[(Int32, Int32, Int32)] = []
                                  match dm.get("triangles") {
                                    Some(Json::Array(ts)) => {
                                      let mut ti = 0
                                      while ti + 2 < ts.length() {
                                        match (ts[ti], ts[ti + 1], ts[ti + 2]) {
                                          (
                                            Json::Number(a, ..),
                                            Json::Number(b, ..),
                                            Json::Number(c, ..),
                                          ) =>
                                            tris.push(
                                              (
                                                a.to_int(),
                                                b.to_int(),
                                                c.to_int(),
                                              ),
                                            )
                                          _ => ()
                                        }
                                        ti += 3
                                      }
                                    }
                                    _ => ()
                                  }
                                  let vws : Array[VertexWeight2D] = []
                                  match dm.get("weights") {
                                    Some(Json::Array(ws)) => {
                                      let mut wi = 0
                                      while wi < ws.length() {
                                        let cnt = match ws[wi] {
                                          Json::Number(n, ..) => n.to_int()
                                          _ => 0
                                        }
                                        wi += 1
                                        let bis : Array[Int32] = []
                                        let bws : Array[Double] = []
                                        for _k = 0; _k < cnt; _k = _k + 1 {
                                          if wi + 1 < ws.length() {
                                            match (ws[wi], ws[wi + 1]) {
                                              (
                                                Json::Number(bi, ..),
                                                Json::Number(bw, ..),
                                              ) => {
                                                bis.push(bi.to_int())
                                                bws.push(bw)
                                              }
                                              _ => ()
                                            }
                                            wi += 2
                                          }
                                        }
                                        vws.push({
                                          bone_indices: bis,
                                          weights: bws,
                                        })
                                      }
                                    }
                                    _ => ()
                                  }
                                  meshes.push({
                                    rest_verts: verts,
                                    triangles: tris,
                                    weights: vws,
                                  })
                                }
                              _ => ()
                            }
                          }
                        _ => ()
                      }
                    _ => ()
                  }
                }
              _ => ()
            }
          _ => ()
        }
      }
    _ => ()
  }
  { name: rig_name, bones, slots, meshes, }
}
