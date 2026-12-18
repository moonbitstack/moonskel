/* Papercraft rig painters. All joint positions come from the compiled MoonBit engine;
   this file only turns numbers into cut-cardstock sleeves, brass brads and gloves. */

const INK = "#4a2c22";
const CREAM = "#fbf6ea";

export function qAngle(qx, qy, qz, qw) {
  return 2 * Math.atan2(qz, qw);
}

export function localPoint(svg, clientX, clientY) {
  const pt = svg.createSVGPoint();
  pt.x = clientX;
  pt.y = clientY;
  const ctm = svg.getScreenCTM();
  if (!ctm) return { x: 0, y: 0 };
  const p = pt.matrixTransform(ctm.inverse());
  return { x: p.x, y: p.y };
}

export function clampToDisc(p, cx, cy, radius) {
  const dx = p.x - cx;
  const dy = p.y - cy;
  const d = Math.hypot(dx, dy);
  if (d <= radius || d === 0) return p;
  const k = radius / d;
  return { x: cx + dx * k, y: cy + dy * k };
}

/** worlds: rows [px, py, qx, qy, qz, qw] from forward_kinematics.
 *  Returns shoulder, elbow, wrist and hand-tip points in the rig's XY frame plus the origin offset. */
export function armFromWorlds(worlds, handLen, ox = 0, oy = 0, scale = 1) {
  const p = (row) => ({ x: ox + worlds[row][0] * scale, y: oy + worlds[row][1] * scale });
  const shoulder = p(1);
  const elbow = p(2);
  const wrist = p(3);
  const a3 = qAngle(worlds[3][2], worlds[3][3], worlds[3][4], worlds[3][5]);
  const reach = handLen * scale;
  const tip = { x: wrist.x + Math.cos(a3) * reach, y: wrist.y + Math.sin(a3) * reach };
  return { pts: [shoulder, elbow, wrist, tip], angles: worlds.slice(1, 4).map((w) => qAngle(w[2], w[3], w[4], w[5])) };
}

function brad(x, y, r, active = false) {
  let s = "";
  if (active) {
    s += `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="${(r + 6).toFixed(1)}" fill="none" stroke="${INK}" stroke-width="1.3" stroke-dasharray="3 3" opacity=".7"/>`;
  }
  s += `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="${r}" fill="#d9a441" stroke="${INK}" stroke-width="1.8"/>`;
  s += `<circle cx="${(x - r * 0.3).toFixed(1)}" cy="${(y - r * 0.32).toFixed(1)}" r="${(r * 0.28).toFixed(1)}" fill="${CREAM}" fill-opacity=".85"/>`;
  s += `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="${(r * 0.24).toFixed(1)}" fill="${INK}"/>`;
  return s;
}

export function handMarkSvg(tip, prev, kind) {
  const ang = Math.atan2(tip.y - prev.y, tip.x - prev.x);
  const deg = (ang * 180) / Math.PI;
  if (kind === "glove") {
    return `<g transform="translate(${tip.x.toFixed(1)} ${tip.y.toFixed(1)}) rotate(${deg.toFixed(1)})">
      <rect x="0" y="-9" width="12" height="18" rx="2.5" fill="${CREAM}" stroke="${INK}" stroke-width="2"/>
      <path d="M12 -8 C21 -10 30 -7 31 -1 C32 6 23 10 12 8 Z" fill="#f2c9a0" stroke="${INK}" stroke-width="2" stroke-linejoin="round"/>
      <path d="M16 -2 L25 -1 M16 3 L24 4" stroke="#8c5a40" stroke-width="1.3" stroke-linecap="round"/>
    </g>`;
  }
  if (kind === "star") {
    return `<g transform="translate(${tip.x.toFixed(1)} ${tip.y.toFixed(1)}) rotate(${deg.toFixed(1)})">
      <path d="M0 -13 L4 -4 L13 0 L4 4 L0 13 L-4 4 L-13 0 L-4 -4 Z" fill="#e9bf62" stroke="${INK}" stroke-width="2" stroke-linejoin="round"/>
      <circle r="2.4" fill="#b04f2f" stroke="${INK}" stroke-width="1"/>
    </g>`;
  }
  if (kind === "dot") return brad(tip.x, tip.y, 6.5);
  return "";
}

/** Draws a paper sleeve arm: outlined cardstock strips, stitched stripes, brass brads and a hand. */
export function limbSvg(pts, opts = {}) {
  const widths = opts.widths || pts.slice(1).map(() => 20);
  const colors = opts.colors || ["#d9a441", "#b04f2f", "#2f7c80"];
  const bradR = opts.bradR || 6.6;
  let s = "";
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    const w = widths[Math.min(i, widths.length - 1)];
    const col = colors[Math.min(i, colors.length - 1)];
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    if (len < 0.5) continue;
    const ux = (b.x - a.x) / len;
    const uy = (b.y - a.y) / len;
    const t0 = 0.14;
    const t1 = 0.86;
    const x0 = a.x + (b.x - a.x) * t0;
    const y0 = a.y + (b.y - a.y) * t0;
    const x1 = a.x + (b.x - a.x) * t1;
    const y1 = a.y + (b.y - a.y) * t1;
    s += `<line x1="${a.x.toFixed(1)}" y1="${a.y.toFixed(1)}" x2="${b.x.toFixed(1)}" y2="${b.y.toFixed(1)}" stroke="${INK}" stroke-width="${(w + 4.6).toFixed(1)}" stroke-linecap="round"/>`;
    s += `<line x1="${a.x.toFixed(1)}" y1="${a.y.toFixed(1)}" x2="${b.x.toFixed(1)}" y2="${b.y.toFixed(1)}" stroke="${col}" stroke-width="${w.toFixed(1)}" stroke-linecap="round"/>`;
    s += `<line x1="${x0.toFixed(1)}" y1="${y0.toFixed(1)}" x2="${x1.toFixed(1)}" y2="${y1.toFixed(1)}" stroke="${CREAM}" stroke-opacity=".5" stroke-width="${Math.max(1.6, w * 0.13).toFixed(1)}" stroke-linecap="round" stroke-dasharray="4 5"/>`;
    s += `<line x1="${(x0 + uy * w * 0.22).toFixed(1)}" y1="${(y0 - ux * w * 0.22).toFixed(1)}" x2="${(x1 + uy * w * 0.22).toFixed(1)}" y2="${(y1 - ux * w * 0.22).toFixed(1)}" stroke="${CREAM}" stroke-opacity=".26" stroke-width="${Math.max(1.2, w * 0.08).toFixed(1)}" stroke-linecap="round"/>`;
  }
  if (opts.brads !== false) {
    for (let i = 1; i < pts.length - 1; i++) {
      s += brad(pts[i].x, pts[i].y, Math.min(bradR, widths[Math.min(i, widths.length - 1)] * 0.42), opts.activeBrad === i);
    }
  }
  if (opts.hand) s += handMarkSvg(pts[pts.length - 1], pts[pts.length - 2], opts.hand);
  return s;
}

/** One outlined cardstock strip with a stitched cream highlight, as cut for the pop-up plates. */
export function stripSvg(a, b, w, color, opts = {}) {
  const len = Math.hypot(b.x - a.x, b.y - a.y);
  if (len < 0.01) return "";
  const t0 = 0.2;
  const t1 = 0.8;
  let s = `<line x1="${a.x.toFixed(1)}" y1="${a.y.toFixed(1)}" x2="${b.x.toFixed(1)}" y2="${b.y.toFixed(1)}" stroke="${INK}" stroke-width="${(w + 3.4).toFixed(1)}" stroke-linecap="round"/>`;
  s += `<line x1="${a.x.toFixed(1)}" y1="${a.y.toFixed(1)}" x2="${b.x.toFixed(1)}" y2="${b.y.toFixed(1)}" stroke="${color}" stroke-width="${w.toFixed(1)}" stroke-linecap="round"/>`;
  if (opts.stripe !== false) {
    s += `<line x1="${(a.x + (b.x - a.x) * t0).toFixed(1)}" y1="${(a.y + (b.y - a.y) * t0).toFixed(1)}" x2="${(a.x + (b.x - a.x) * t1).toFixed(1)}" y2="${(a.y + (b.y - a.y) * t1).toFixed(1)}" stroke="${CREAM}" stroke-opacity="${opts.stripeOpacity ?? 0.5}" stroke-width="${Math.max(1.4, w * 0.14).toFixed(1)}" stroke-linecap="round" stroke-dasharray="${opts.dash || "3 4"}"/>`;
  }
  return s;
}

export function starSvg(tip, prev, fill = CREAM) {
  const ang = (Math.atan2(tip.y - prev.y, tip.x - prev.x) * 180) / Math.PI;
  return `<g transform="translate(${tip.x.toFixed(1)} ${tip.y.toFixed(1)}) rotate(${ang.toFixed(1)})"><path d="M0 -11 L3 -3 L11 0 L3 3 L0 11 L-3 3 L-11 0 L-3 -3 Z" fill="${fill}" stroke="${INK}" stroke-width="1.8" stroke-linejoin="round"/><circle r="2.2" fill="#b04f2f" stroke="${INK}" stroke-width="1"/></g>`;
}

export function pinwheelSvg(x, y, color = "#b04f2f") {
  return `<g class="pinwheel" transform="translate(${x.toFixed(1)} ${y.toFixed(1)})"><circle r="25" fill="transparent"/><circle r="16" fill="none" stroke="${INK}" stroke-opacity=".7" stroke-width="1.5" stroke-dasharray="3 3"/><g transform="rotate(18)"><path d="M0 -12 L3 -3 L12 0 L3 3 L0 12 L-3 3 L-12 0 L-3 -3 Z" fill="${color}" stroke="${INK}" stroke-width="1.8" stroke-linejoin="round"/></g><circle r="2.6" fill="${CREAM}"/></g>`;
}

/** A pinned chain of cardstock bones: strips between every pair of points, a brass brad at each joint
 *  and an optional paper star at the tip. */
export function chainSvg(pts, widths, color, opts = {}) {
  let s = "";
  for (let i = 0; i < pts.length - 1; i++) {
    s += stripSvg(pts[i], pts[i + 1], widths[Math.min(i, widths.length - 1)], color, {
      dash: i % 2 ? "4 4" : "2 5",
      stripeOpacity: opts.stripeOpacity ?? 0.55,
    });
  }
  if (opts.baseBrad !== false) s += brad(pts[0].x, pts[0].y, opts.baseR || 7.2);
  for (let i = 1; i < pts.length; i++) {
    s += brad(pts[i].x, pts[i].y, i === pts.length - 1 ? opts.tipR || 6.2 : 5.6);
  }
  if (opts.tip === "star") s += starSvg(pts[pts.length - 1], pts[pts.length - 2], opts.tipColor || CREAM);
  return s;
}

export { brad as bradSvg };
