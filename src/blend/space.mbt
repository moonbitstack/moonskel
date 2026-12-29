///|
/// Sample point along a one-dimensional blend axis.
#derive(Eq, Debug)
pub(all) struct BlendPoint1D {
  pos : Double
  clip : @spec.Clip
}

///|
/// One-dimensional blend space interpolating between adjacent sorted clips by a scalar parameter.
#derive(Eq, Debug)
pub(all) struct BlendSpace1D {
  points : Array[BlendPoint1D]
}

///|
/// Creates a 1D blend space sorted by ascending `pos`.
pub fn BlendSpace1D::new(points : Array[BlendPoint1D]) -> BlendSpace1D {
  let sorted = points.copy()
  sorted.sort_by((a, b) => a.pos.compare(b.pos))
  { points: sorted, }
}

///|
/// Evaluates the 1D blend space at parameter `x` and clip time `time`.
pub fn BlendSpace1D::sample(
  self : BlendSpace1D,
  skel : @spec.Skeleton,
  x : Double,
  time : Double,
) -> @spec.Pose {
  let n = self.points.length()
  if n == 0 {
    return @spec.Pose::bind(skel)
  }
  if n == 1 || x <= self.points[0].pos {
    return @sample.sample_clip(skel, self.points[0].clip, time)
  }
  if x >= self.points[n - 1].pos {
    return @sample.sample_clip(skel, self.points[n - 1].clip, time)
  }
  for i = 0; i < n - 1; i = i + 1 {
    let a = self.points[i]
    let b = self.points[i + 1]
    if x >= a.pos && x <= b.pos {
      let span = b.pos - a.pos
      let alpha = if span > 1.0e-12 { (x - a.pos) / span } else { 0.0 }
      let pa = @sample.sample_clip(skel, a.clip, time)
      let pb = @sample.sample_clip(skel, b.clip, time)
      return blend_poses(pa, pb, alpha)
    }
  }
  @sample.sample_clip(skel, self.points[n - 1].clip, time)
}

///|
/// Sample point on a 2D locomotion blend plane (for example `(velocity_x, velocity_y)`).
#derive(Eq, Debug)
pub(all) struct BlendPoint2D {
  x : Double
  y : Double
  clip : @spec.Clip
}

///|
/// Triangle index triple inside a `DelaunayBlendSpace`.
#derive(Eq, Debug)
pub(all) struct Triangle2D {
  a : Int32
  b : Int32
  c : Int32
}

///|
/// Computes barycentric coordinates `(u, v, w)` for point `(px, py)` relative to triangle `(a, b, c)`.
///
/// The coordinates satisfy `u + v + w == 1.0`; the point lies inside or on the triangle when all
/// three values are non-negative.
pub fn barycentric_2d(
  px : Double,
  py : Double,
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
  cx : Double,
  cy : Double,
) -> (Double, Double, Double) {
  let v0x = bx - ax
  let v0y = by - ay
  let v1x = cx - ax
  let v1y = cy - ay
  let denom = v0x * v1y - v1x * v0y
  if denom.abs() <= 1.0e-12 {
    return (-1.0, -1.0, -1.0)
  }
  let v2x = px - ax
  let v2y = py - ay
  let v = (v2x * v1y - v1x * v2y) / denom
  let w = (v0x * v2y - v2x * v0y) / denom
  let u = 1.0 - v - w
  (u, v, w)
}

///|
fn in_circumcircle(
  px : Double,
  py : Double,
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
  cx : Double,
  cy : Double,
) -> Bool {
  let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
  if d.abs() <= 1.0e-12 {
    return false
  }
  let a2 = ax * ax + ay * ay
  let b2 = bx * bx + by * by
  let c2 = cx * cx + cy * cy
  let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
  let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
  let r2 = (ax - ux) * (ax - ux) + (ay - uy) * (ay - uy)
  let p2 = (px - ux) * (px - ux) + (py - uy) * (py - uy)
  p2 <= r2 + 1.0e-10
}

///|
fn edge_eq(e1 : (Int32, Int32), e2 : (Int32, Int32)) -> Bool {
  (e1.0 == e2.0 && e1.1 == e2.1) || (e1.0 == e2.1 && e1.1 == e2.0)
}

///|
/// Two-dimensional Delaunay-triangulated blend space for omnidirectional locomotion blending.
#derive(Eq, Debug)
pub(all) struct DelaunayBlendSpace {
  points : Array[BlendPoint2D]
  triangles : Array[Triangle2D]
}

///|
/// Builds a `DelaunayBlendSpace` using Bowyer-Watson triangulation over `points`.
pub fn DelaunayBlendSpace::new(
  points : Array[BlendPoint2D],
) -> DelaunayBlendSpace {
  let n = points.length()
  if n < 3 {
    return { points: points.copy(), triangles: [], }
  }
  let mut min_x = points[0].x
  let mut max_x = points[0].x
  let mut min_y = points[0].y
  let mut max_y = points[0].y
  for p in points {
    if p.x < min_x {
      min_x = p.x
    }
    if p.x > max_x {
      max_x = p.x
    }
    if p.y < min_y {
      min_y = p.y
    }
    if p.y > max_y {
      max_y = p.y
    }
  }
  let dx = max_x - min_x
  let dy = max_y - min_y
  let dmax = if dx > dy { dx } else { dy }
  let delta = if dmax > 1.0e-6 { dmax * 10.0 } else { 10.0 }
  let mx = (min_x + max_x) * 0.5
  let my = (min_y + max_y) * 0.5

  let xs : Array[Double] = []
  let ys : Array[Double] = []
  for p in points {
    xs.push(p.x)
    ys.push(p.y)
  }
  let s0 = n
  let s1 = n + 1
  let s2 = n + 2
  xs.push(mx - 2.0 * delta)
  ys.push(my - delta)
  xs.push(mx)
  ys.push(my + 2.0 * delta)
  xs.push(mx + 2.0 * delta)
  ys.push(my - delta)

  let mut tris : Array[Triangle2D] = [{ a: s0, b: s1, c: s2, }]
  for i = 0; i < n; i = i + 1 {
    let px = xs[i]
    let py = ys[i]
    let bad : Array[Triangle2D] = []
    let kept : Array[Triangle2D] = []
    for t in tris {
      if in_circumcircle(
          px,
          py,
          xs[t.a],
          ys[t.a],
          xs[t.b],
          ys[t.b],
          xs[t.c],
          ys[t.c],
        ) {
        bad.push(t)
      } else {
        kept.push(t)
      }
    }
    let edges : Array[(Int32, Int32)] = []
    for t in bad {
      edges.push((t.a, t.b))
      edges.push((t.b, t.c))
      edges.push((t.c, t.a))
    }
    for j = 0; j < edges.length(); j = j + 1 {
      let mut shared = false
      for k = 0; k < edges.length(); k = k + 1 {
        if j != k && edge_eq(edges[j], edges[k]) {
          shared = true
          break
        }
      }
      if !shared {
        kept.push({ a: edges[j].0, b: edges[j].1, c: i, })
      }
    }
    tris = kept
  }

  let final_tris : Array[Triangle2D] = []
  for t in tris {
    if t.a < n && t.b < n && t.c < n {
      final_tris.push(t)
    }
  }
  { points: points.copy(), triangles: final_tris, }
}

///|
/// Computes normalized non-negative blend weights for parameter `(x, y)`.
///
/// Inside a Delaunay triangle exact barycentric coordinates are returned; outside the convex hull
/// weights smoothly fall back to the nearest sample point.
pub fn DelaunayBlendSpace::weights(
  self : DelaunayBlendSpace,
  x : Double,
  y : Double,
) -> Array[Double] {
  let n = self.points.length()
  let out : Array[Double] = []
  for _i = 0; _i < n; _i = _i + 1 {
    out.push(0.0)
  }
  if n == 0 {
    return out
  }
  if n == 1 {
    out[0] = 1.0
    return out
  }
  // Exact vertex hit check
  for i = 0; i < n; i = i + 1 {
    let dx = x - self.points[i].x
    let dy = y - self.points[i].y
    if dx * dx + dy * dy <= 1.0e-12 {
      out[i] = 1.0
      return out
    }
  }
  // Search Delaunay triangles
  let eps = 1.0e-7
  for t in self.triangles {
    let a = self.points[t.a]
    let b = self.points[t.b]
    let c = self.points[t.c]
    let (u, v, w) = barycentric_2d(x, y, a.x, a.y, b.x, b.y, c.x, c.y)
    if u >= -eps && v >= -eps && w >= -eps {
      let cu = if u < 0.0 { 0.0 } else { u }
      let cv = if v < 0.0 { 0.0 } else { v }
      let cw = if w < 0.0 { 0.0 } else { w }
      let sum = cu + cv + cw
      let inv = if sum > 1.0e-12 { 1.0 / sum } else { 1.0 }
      out[t.a] = cu * inv
      out[t.b] = cv * inv
      out[t.c] = cw * inv
      return out
    }
  }
  // Outside convex hull: inverse-distance fallback to nearest point
  let mut best_i = 0
  let mut best_d2 = 1.0e30
  for i = 0; i < n; i = i + 1 {
    let dx = x - self.points[i].x
    let dy = y - self.points[i].y
    let d2 = dx * dx + dy * dy
    if d2 < best_d2 {
      best_d2 = d2
      best_i = i
    }
  }
  out[best_i] = 1.0
  out
}

///|
/// Samples the 2D Delaunay blend space at `(x, y)` and clip time `time`.
pub fn DelaunayBlendSpace::sample(
  self : DelaunayBlendSpace,
  skel : @spec.Skeleton,
  x : Double,
  y : Double,
  time : Double,
) -> @spec.Pose {
  let ws = self.weights(x, y)
  let mut acc : @spec.Pose? = None
  let mut acc_w = 0.0
  for i = 0; i < ws.length(); i = i + 1 {
    let w = ws[i]
    if w <= 1.0e-9 {
      continue
    }
    let p = @sample.sample_clip(skel, self.points[i].clip, time)
    match acc {
      None => {
        acc = Some(p)
        acc_w = w
      }
      Some(prev) => {
        let total = acc_w + w
        acc = Some(blend_poses(prev, p, w / total))
        acc_w = total
      }
    }
  }
  match acc {
    Some(p) => p
    None => @spec.Pose::bind(skel)
  }
}
