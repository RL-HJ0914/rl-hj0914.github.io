/*
 * Simulation behind the 3D hero animation. No DOM and no rendering here.
 *
 * Terrain: scattered stones of many kinds (rocks, stumps, narrow beams, thin
 * plates, tilted slabs, tall pillars, thin walls, sunken blocks). Every stone
 * is a convex polygon with a top plane (height plus two slopes).
 * A hidden chain of reachable stones is laid first, then clutter is added
 * around it, so a way through always exists but has to be found.
 *
 * Planning: on every front-foot landing a small tree search (sampled
 * children, beam-pruned, fixed depth) picks the next footholds. Each foot
 * finds its own support, so the two feet of a pair can stand on different
 * stones. The first step of the best path is committed and the search is
 * re-rooted.
 *
 * Robot: Raibo2 leg geometry (joint offsets and limits from its URDF) with an
 * analytic three-joint leg solution. The bounding gait is driven only by the
 * committed foothold list, so stance feet never slide.
 *
 * Frame: x forward, y left, z up. Units: metres, seconds, radians.
 */

export const ROBOT = {
  haa: { x: 0.3474, y: 0.1015, z: 0.0435 },   // hip abduction joint in the torso frame (front left)
  hipY: 0.09453,                               // abduction joint -> hip flexion joint, sideways
  thigh: 0.32,
  shank: 0.30404,
  limits: [[-1.5708, 1.5708], [-2.428, 3.185], [-2.6417, -0.41469]]
};

const L1 = ROBOT.thigh;
const L2 = ROBOT.shank;
const HIP_SPAN = 2 * ROBOT.haa.x;
const HIP_Y = ROBOT.haa.y + ROBOT.hipY;        // sideways distance of a foot at rest from the body centre line
const legLength = (knee) => Math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * Math.cos(knee));
const REACH = legLength(ROBOT.limits[2][1]);   // straightest leg the knee limit allows
const FOLD = legLength(ROBOT.limits[2][0]) + 0.01;

const STANCE_H = 0.42;     // hip height over the foothold at mid-stance
const SWEEP = 0.15;        // half of the hip travel while a foot pair is down
const LEAD = 0.03;         // right legs touch down slightly after left legs
const SPEED = 2.5;         // travel speed along the path, m/s
const HOP_G = 14;          // hop height follows from the time in the air, as if under about this much gravity
const VIEW_TAN = 0.3;      // the scene is watched from the robot's right, from this slope above level
const STEP_MIN = 0.78;
const STEP_MAX = 1.5;
const STEP_NOM = 1.1;
const UP_MAX = 0.5;
const DOWN_MAX = 0.62;
const UNEVEN_MAX = 0.2;    // largest height difference between the two feet of a pair
const SLOPE_MAX = 0.42;    // steepest surface a foot may use (rise over run)
const TURN_MAX = 0.65;     // largest heading away from straight ahead
const TURN_STEP = 1.0;     // largest heading change in one step
const BODY_CLEAR = 0.3;    // stones under the body in flight must stay this far below the hip line
const FOOT_MARGIN = 0.04;  // a foot stays this far inside the edge of its stone
const SNAP = 0.12;         // a foot may shift this far to find support
const TRACKS = [2 * HIP_Y, 0.3, 0.22];   // foot spacing, widest first
const DEPTH = 4;           // search depth in steps
const BEAM = 4;            // nodes expanded per level
const KIDS = 4;            // children kept per expanded node
const FIELD = [-2.5, 3.7]; // sideways extent of the stone field

const REACH_SAFE = REACH - 0.03;
/* how far the hips may rise by the end of stance: the leg must still reach the foot, with room for the hips swinging out in a turn */
const RISE_BUDGET = Math.sqrt(REACH_SAFE ** 2 - (SWEEP + LEAD + 0.09) ** 2 - 0.14 ** 2) - STANCE_H;

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const lerp = (a, b, u) => a + (b - a) * u;
const smooth = (u) => u * u * (3 - 2 * u);
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

const makeRandom = (seed) => {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
};

/* --------------------------------------------------------------- leg */
/* Joint angles that put the foot at p (torso axes, relative to the abduction joint). side: +1 left, -1 right. */
export const legIK = (px, py, pz, side) => {
  const d = ROBOT.hipY;
  const drop = Math.sqrt(Math.max(py * py + pz * pz - d * d, 1e-6));
  const q1 = clamp(wrap(Math.atan2(pz, py) - Math.atan2(-drop, side * d)), -1.1, 1.1);
  const raw = Math.hypot(px, drop);
  const dist = clamp(raw, FOLD, REACH - 0.002);
  const q3 = -Math.acos(clamp((dist * dist - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1));
  const q2 = Math.atan2(-px, drop) + Math.acos(clamp((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -1, 1));
  return { q: [q1, q2, q3], stretched: raw > dist + 1e-9, folded: raw < dist - 1e-9 };
};

/* Joint positions for given angles, relative to the abduction joint. */
export const legFK = (q, side) => {
  const c = Math.cos(q[0]);
  const s = Math.sin(q[0]);
  const turn = (x, y, z) => ({ x, y: y * c - z * s, z: y * s + z * c });
  const kx = -L1 * Math.sin(q[1]);
  const kz = -L1 * Math.cos(q[1]);
  const fx = kx - L2 * Math.sin(q[1] + q[2]);
  const fz = kz - L2 * Math.cos(q[1] + q[2]);
  const y = side * ROBOT.hipY;
  return { hip: turn(0, y, 0), knee: turn(kx, y, kz), foot: turn(fx, y, fz) };
};

/* ------------------------------------------------------------ shapes */
const hull = (pts) => {
  const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [];
  for (const q of p) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop();
    lower.push(q);
  }
  const upper = [];
  for (let i = p.length - 1; i >= 0; i -= 1) {
    const q = p[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop();
    upper.push(q);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);        // counter-clockwise
};

export function createSim(seed = 20270214) {
  const randTerrain = makeRandom(seed);
  const randSearch = makeRandom(seed ^ 0x9e3779b9);
  const tr = (lo, hi) => lo + (hi - lo) * randTerrain();
  const sr = (lo, hi) => lo + (hi - lo) * randSearch();

  /* ------------------------------------------------------------ stones */
  const stones = [];
  const grid = new Map();
  const CELL = 0.5;
  let stoneId = 0;
  let version = 0;
  const cellKey = (ix, iy) => (ix + 8192) * 16384 + (iy + 8192);

  const rock = (radius) => {
    const n = 5 + Math.floor(tr(0, 4));
    const pts = [];
    for (let i = 0; i < n; i += 1) {
      const a = ((i + tr(-0.3, 0.3)) / n) * Math.PI * 2;
      const r = radius * tr(0.72, 1.08);
      pts.push([r * Math.cos(a), r * Math.sin(a)]);
    }
    return pts;
  };
  const round = (radius) => {
    const pts = [];
    for (let i = 0; i < 12; i += 1) pts.push([radius * Math.cos((i / 12) * Math.PI * 2), radius * Math.sin((i / 12) * Math.PI * 2)]);
    return pts;
  };
  const rect = (a, b) => [[-a, -b], [a, -b], [a, b], [-a, b]];

  /* A stone before it is placed: outline in world coordinates plus its top plane. */
  const shape = (local, cx, cy, yaw, z, extra = {}) => {
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    return { pts: hull(local.map(([x, y]) => [cx + x * c - y * s, cy + x * s + y * c])), z, sx: 0, sy: 0, thick: 0, post: false, keep: false, ...extra };
  };

  const finish = (spec) => {
    const n = spec.pts.length;
    let cx = 0;
    let cy = 0;
    spec.pts.forEach(([x, y]) => { cx += x / n; cy += y / n; });
    const edges = spec.pts.map(([x, y], i) => {
      const [qx, qy] = spec.pts[(i + 1) % n];
      const len = Math.hypot(qx - x, qy - y) || 1;
      return { nx: -(qy - y) / len, ny: (qx - x) / len, px: x, py: y };     // normal points inwards
    });
    const r = Math.max(...spec.pts.map(([x, y]) => Math.hypot(x - cx, y - cy)));
    return { ...spec, cx, cy, r, edges, slope: Math.hypot(spec.sx, spec.sy) };
  };

  const depthIn = (stone, x, y) => {
    let least = Infinity;
    for (const e of stone.edges) least = Math.min(least, e.nx * (x - e.px) + e.ny * (y - e.py));
    return least;
  };
  const inside = (stone, x, y, margin) => Math.hypot(x - stone.cx, y - stone.cy) <= stone.r && depthIn(stone, x, y) >= margin;
  const topZ = (stone, x, y) => stone.z + stone.sx * (x - stone.cx) + stone.sy * (y - stone.cy);

  /* Closest point that is `margin` inside the stone, or null if the stone is too small for that. */
  const snapInto = (stone, x, y, margin) => {
    for (let pass = 0; pass < 6; pass += 1) {
      for (const e of stone.edges) {
        const d = e.nx * (x - e.px) + e.ny * (y - e.py);
        if (d < margin) { x += e.nx * (margin - d); y += e.ny * (margin - d); }
      }
    }
    return depthIn(stone, x, y) >= margin - 1e-4 ? [x, y] : null;
  };

  /* True if the two outlines are at least `gap` apart. */
  const apart = (a, b, gap) => {
    if (Math.hypot(a.cx - b.cx, a.cy - b.cy) > a.r + b.r + gap) return true;
    const splits = (p, q) => p.edges.some((e) => q.pts.every(([x, y]) => e.nx * (x - e.px) + e.ny * (y - e.py) <= -gap));
    return splits(a, b) || splits(b, a);
  };

  const cellsOf = (stone) => {
    const keys = [];
    const pad = 0.02;
    for (let ix = Math.floor((stone.cx - stone.r - pad) / CELL); ix <= Math.floor((stone.cx + stone.r + pad) / CELL); ix += 1) {
      for (let iy = Math.floor((stone.cy - stone.r - pad) / CELL); iy <= Math.floor((stone.cy + stone.r + pad) / CELL); iy += 1) keys.push(cellKey(ix, iy));
    }
    return keys;
  };
  const addStone = (spec) => {
    const stone = spec.edges ? spec : finish(spec);
    stone.id = stoneId += 1;
    stone.cells = cellsOf(stone);
    stone.cells.forEach((key) => {
      if (!grid.has(key)) grid.set(key, []);
      grid.get(key).push(stone);
    });
    stones.push(stone);
    version += 1;
    return stone;
  };
  const removeStone = (stone) => {
    stone.cells.forEach((key) => {
      const list = grid.get(key);
      list.splice(list.indexOf(stone), 1);
      if (!list.length) grid.delete(key);
    });
    stones.splice(stones.indexOf(stone), 1);
    version += 1;
  };
  const cellAt = (x, y) => grid.get(cellKey(Math.floor(x / CELL), Math.floor(y / CELL))) || [];

  const stoneAt = (x, y) => {
    let hit = null;
    let top = -Infinity;
    for (const stone of cellAt(x, y)) {
      if (!inside(stone, x, y, 0)) continue;
      const z = topZ(stone, x, y);
      if (z > top) { top = z; hit = stone; }
    }
    return hit;
  };
  const topAt = (x, y) => {
    const stone = stoneAt(x, y);
    return stone ? topZ(stone, x, y) : -Infinity;
  };
  const isFree = (candidate, gap) => {
    const seen = new Set();
    for (const key of cellsOf({ cx: candidate.cx, cy: candidate.cy, r: candidate.r + gap + 0.02 })) {
      for (const stone of grid.get(key) || []) {
        if (seen.has(stone)) continue;
        seen.add(stone);
        if (!apart(candidate, stone, gap)) return false;
      }
    }
    return true;
  };

  /* ------------------------------------------------------------- nodes */
  /* Where one foot can stand near (x, y): the point itself, or the nearest supported point within reach. */
  const support = (x, y) => {
    let best = null;
    const seen = new Set();
    for (let ix = -1; ix <= 1; ix += 1) {
      for (let iy = -1; iy <= 1; iy += 1) {
        for (const stone of cellAt(x + ix * SNAP, y + iy * SNAP)) {
          if (seen.has(stone)) continue;
          seen.add(stone);
          let px = x;
          let py = y;
          if (!inside(stone, x, y, FOOT_MARGIN)) {
            if (Math.hypot(x - stone.cx, y - stone.cy) > stone.r + SNAP) continue;
            const p = snapInto(stone, x, y, FOOT_MARGIN);
            if (!p) continue;
            [px, py] = p;
          }
          const moved = Math.hypot(px - x, py - y);
          if (moved > SNAP) continue;
          if (!best || moved < best.moved - 1e-9) best = { x: px, y: py, z: topZ(stone, px, py), stone, moved };
        }
      }
    }
    return best && stoneAt(best.x, best.y) === best.stone ? best : null;
  };

  /* Hop height of a step. Normally what the time in the air gives; `high` is the taller jump used to clear something. */
  const hopFor = (span, dz, high = false) => {
    const w = (SWEEP + LEAD) / span;
    const airborne = (span / SPEED) ** 2 * HOP_G / (2 * Math.PI ** 2);
    const tall = 0.2 + 0.13 * (span - STEP_NOM) - 0.25 * Math.abs(dz);   // flat, long strides hop highest
    const want = clamp(high ? tall : Math.min(airborne, tall), 0.06, 0.25);
    const cap = (RISE_BUDGET - Math.abs(dz) * smooth(w)) / Math.sin(Math.PI * w) ** 2;
    return Math.min(want, cap);
  };

  /* Hip-line point at fraction u of the step into `node` (straight-line version of the real path). */
  const lineAt = (node, u) => ({
    x: lerp(node.from.x, node.x, u),
    y: lerp(node.from.y, node.y, u),
    z: lerp(node.from.z, node.z, smooth(u)) + STANCE_H + node.hop * Math.sin(Math.PI * u) ** 2
  });

  /* Hip-line height when the hips are `s` along the step into `child` (negative: still on the step before). */
  const lineZ = (parent, child, s) => (s >= 0 ? lineAt(child, Math.min(1, s / child.span)).z : lineAt(parent, clamp(1 + s / parent.span, 0, 1)).z);

  /*
   * True if no stone reaches up to the body or the tucked legs during the step parent -> child.
   * Every stone under the swept strip is compared with the lowest the body gets while it is above that stone.
   */
  const flightClear = (parent, child) => {
    const ax = Math.cos(child.h);
    const ay = Math.sin(child.h);
    const half = HIP_Y + 0.07;
    const x0 = parent.x - ax * HIP_SPAN;
    const y0 = parent.y - ay * HIP_SPAN;
    const pad = half + 0.05;
    const seen = new Set();
    /* stones a foot stands on during this step: where the front feet leave and land, and where the hind feet still are */
    const own = new Set([...parent.feet.map((f) => f.stone), ...child.feet.map((f) => f.stone), ...(parent.back || [])]);
    for (let ix = Math.floor((Math.min(x0, child.x) - pad) / CELL); ix <= Math.floor((Math.max(x0, child.x) + pad) / CELL); ix += 1) {
      for (let iy = Math.floor((Math.min(y0, child.y) - pad) / CELL); iy <= Math.floor((Math.max(y0, child.y) + pad) / CELL); iy += 1) {
        for (const stone of grid.get(cellKey(ix, iy)) || []) {
          if (seen.has(stone)) continue;
          seen.add(stone);
          let lo = Infinity;
          let hi = -Infinity;
          let left = -Infinity;
          let right = Infinity;
          let top = -Infinity;
          for (const [x, y] of stone.pts) {
            const along = (x - parent.x) * ax + (y - parent.y) * ay;
            const side = -(x - parent.x) * ay + (y - parent.y) * ax;
            lo = Math.min(lo, along);
            hi = Math.max(hi, along);
            left = Math.max(left, side);
            right = Math.min(right, side);
            top = Math.max(top, topZ(stone, x, y));
          }
          if (left < -half || right > half) continue;
          const need = own.has(stone) ? 0.13 : BODY_CLEAR;
          const first = Math.max(lo, 0);
          const last = Math.min(hi + HIP_SPAN, child.span);
          for (let i = 0; i <= 6 && first <= last; i += 1) {
            const front = lerp(first, last, i / 6);
            const zf = lineZ(parent, child, front);
            const zh = lineZ(parent, child, front - HIP_SPAN);
            const from = Math.max(lo, front - HIP_SPAN);
            const to = Math.min(hi, front);
            if (from > to) continue;
            const lowest = Math.min(lerp(zh, zf, (from - front + HIP_SPAN) / HIP_SPAN), lerp(zh, zf, (to - front + HIP_SPAN) / HIP_SPAN));
            if (top > lowest - need) return false;
          }
        }
      }
    }
    return true;
  };

  /* True if nothing tall stands right behind the feet, where the shanks and knees are during stance. */
  const legRoom = (parent, feet, h) => {
    const ax = Math.cos(h);
    const ay = Math.sin(h);
    for (let side = 0; side < 2; side += 1) {          // the swing foot must be able to lift over what lies on its way
      const a = parent.feet[side];
      const b = feet[side];
      const limit = Math.max(a.z, b.z) + 0.16;
      for (let i = 1; i < 12; i += 1) {
        if (topAt(lerp(a.x, b.x, i / 12), lerp(a.y, b.y, i / 12)) > limit) return false;
      }
    }
    for (const foot of feet) {
      for (let d = 0.07; d < 0.36; d += 0.07) {
        if (topAt(foot.x - ax * d, foot.y - ay * d) > foot.z + 0.7 * d + 0.02) return false;
      }
    }
    return true;
  };

  /* Try to make a child of `parent` centred at (x, y). Returns {node}, {reject} or {} (out of range). */
  const tryStep = (parent, x, y) => {
    const dx = x - parent.x;
    const dy = y - parent.y;
    const span = Math.hypot(dx, dy);
    const h = Math.atan2(dy, dx);
    if (span < STEP_MIN || span > STEP_MAX) return {};
    if (Math.abs(h) > TURN_MAX || Math.abs(wrap(h - parent.h)) > TURN_STEP) return {};
    const nx = -Math.sin(h);
    const ny = Math.cos(h);
    let feet = null;
    for (const track of TRACKS) {
      const left = support(x + nx * track / 2, y + ny * track / 2);
      const right = left && support(x - nx * track / 2, y - ny * track / 2);
      if (!right) continue;
      const across = (left.x - right.x) * nx + (left.y - right.y) * ny;
      if (across < 0.15) continue;
      feet = [left, right];
      break;
    }
    if (!feet) {
      const under = stoneAt(x, y);
      return { reject: { x, y, z: under ? topZ(under, x, y) : parent.z - 0.25, why: under ? "edge" : "gap" } };
    }
    const z = (feet[0].z + feet[1].z) / 2;
    if (feet.some((f) => f.stone.slope > SLOPE_MAX)) return { reject: { x, y, z, why: "slope" } };
    if (Math.abs(feet[0].z - feet[1].z) > UNEVEN_MAX) return { reject: { x, y, z, why: "uneven" } };
    const dz = z - parent.z;
    if (dz > UP_MAX || dz < -DOWN_MAX) return { reject: { x, y, z, why: "height" } };
    const hop = hopFor(span, dz);
    if (hop < 0.05) return { reject: { x, y, z, why: "reach" } };
    const gapWidth = Math.hypot(feet[0].x - feet[1].x, feet[0].y - feet[1].y);
    const node = {
      x, y, z, h, span, hop, cost: 0,
      roll: 0.7 * Math.atan2(feet[0].z - feet[1].z, gapWidth),
      from: { x: parent.x, y: parent.y, z: parent.z },
      feet: feet.map((f) => ({ x: f.x, y: f.y, z: f.z, stone: f.stone })),
      back: parent.feet.map((f) => f.stone),
      S: 0, clear: [0, 0], frontAt: null, hindAt: null
    };
    if (!legRoom(parent, node.feet, h)) return { reject: { x, y, z, why: "blocked" } };
    if (!flightClear(parent, node)) {
      node.hop = hopFor(span, dz, true);      // jump higher to get over what is in the way
      if (node.hop < hop + 0.02 || !flightClear(parent, node)) return { reject: { x, y, z, why: "blocked" } };
    }
    const turn = wrap(h - parent.h);
    node.cost = 0.9 * (span - STEP_NOM) ** 2 + 0.1 * Math.abs(dz) + 0.07 * y * y + 0.25 * turn * turn + 0.12 * h * h
      + 0.25 * Math.abs(node.roll) + 0.1 * (TRACKS[0] - gapWidth);
    return { node };
  };

  /* ----------------------------------------------------------- terrain */
  const chain = [];          // hidden route: nodes that are known to be reachable one after another
  let filledTo = 0.6;        // clutter has been placed up to this x

  /* Stones that support a foot pair centred at (x, y), heading h, at height z. */
  const supportFor = (x, y, z, h, easy) => {
    const nx = -Math.sin(h);
    const ny = Math.cos(h);
    const pick = easy ? 0 : randTerrain();
    if (pick < 0.2) {
      const slope = randTerrain() < 0.4 ? tr(0.04, 0.14) : 0;
      const dir = tr(0, Math.PI * 2);
      return [shape(rock(tr(0.29, 0.44)), x + tr(-0.04, 0.04), y + tr(-0.04, 0.04), tr(0, 6.3), z, { sx: slope * Math.cos(dir), sy: slope * Math.sin(dir), kind: "rock" })];
    }
    if (pick < 0.4) {              // one small stone under each foot
      return [1, -1].map((side) => {
        const local = randTerrain() < 0.55 ? round(tr(0.125, 0.165)) : rock(tr(0.16, 0.21));
        return shape(local, x + side * nx * HIP_Y + tr(-0.02, 0.02), y + side * ny * HIP_Y + tr(-0.02, 0.02), tr(0, 6.3), z + tr(-0.08, 0.08), { kind: "pair" });
      });
    }
    if (pick < 0.6) {              // ramp: tilted along the heading, uphill or downhill, sometimes long enough for two steps
      const long = randTerrain() < 0.35;
      const half = long ? tr(0.68, 0.85) : tr(0.38, 0.52);
      /* the high end may not stand more than about 0.2 m above the feet, or the body could not pass over it */
      const slope = (long ? tr(0.2, 0.25) : Math.min(tr(0.27, 0.42), 0.2 / half)) * (randTerrain() < 0.5 ? 1 : -1);
      const yaw = h + tr(-0.12, 0.12);
      const ahead = 0;
      const board = randTerrain() < 0.5 ? { thick: tr(0.05, 0.08), post: true } : {};
      return [shape(rect(half, tr(0.3, 0.42)), x + ahead * Math.cos(yaw), y + ahead * Math.sin(yaw), yaw, z + slope * ahead,
        { sx: slope * Math.cos(yaw), sy: slope * Math.sin(yaw), kind: "ramp", ...board })];
    }
    if (pick < 0.71) {             // banked slab: tilted sideways
      const slope = tr(0.2, 0.36) * (randTerrain() < 0.5 ? 1 : -1);
      const yaw = h + tr(-0.2, 0.2);
      return [shape(rect(tr(0.32, 0.5), tr(0.3, 0.4)), x, y, yaw, z, { sx: -slope * Math.sin(yaw), sy: slope * Math.cos(yaw), kind: "bank" })];
    }
    if (pick < 0.82) {             // narrow beam lying across the heading
      return [shape(rect(tr(0.5, 0.85), tr(0.085, 0.11)), x + tr(-0.03, 0.03), y, h + Math.PI / 2 + tr(-0.4, 0.4), z, { kind: "beam" })];
    }
    if (pick < 0.95) {             // thin plate on a post, sometimes tilted along the heading
      const local = randTerrain() < 0.5 ? rock(tr(0.34, 0.48)) : rect(tr(0.3, 0.44), tr(0.27, 0.38));
      const slope = randTerrain() < 0.4 ? tr(0.12, 0.28) * (randTerrain() < 0.5 ? 1 : -1) : 0;
      return [shape(local, x, y, tr(0, 6.3), z, { thick: tr(0.04, 0.06), post: true, sx: slope * Math.cos(h), sy: slope * Math.sin(h), kind: "plate" })];
    }
    return [shape(rect(tr(0.5, 0.75), tr(0.42, 0.6)), x + tr(0, 0.2), y, tr(-0.2, 0.2), z, { kind: "slab" })];
  };

  const extendChain = () => {
    const last = chain[chain.length - 1];
    for (let attempt = 0; attempt < 16; attempt += 1) {
      const easy = attempt >= 11;
      const kind = randTerrain();
      const d = easy ? tr(0.95, 1.1) : kind < 0.55 ? tr(0.86, 1.16) : kind < 0.86 ? tr(1.16, 1.42) : tr(0.8, 0.9);
      let h = clamp(last.h + tr(-0.5, 0.5), -0.42, 0.42);
      if (Math.abs(last.y) > 0.8) h = -Math.sign(last.y) * tr(0.1, 0.42);
      const x = last.x + d * Math.cos(h);
      const y = last.y + d * Math.sin(h);
      const size = randTerrain();
      let dz = size < 0.34 ? tr(-0.1, 0.1) : size < 0.66 ? tr(0.14, 0.3) : tr(0.3, 0.48);
      if (size >= 0.34 && randTerrain() < clamp(0.5 + last.z / 0.9, 0.05, 0.95)) dz = -dz * 1.15;   // keeps the route from drifting far up or down
      if (d > 1.2) dz = clamp(dz, -0.3, 0.22);
      if (easy) dz = tr(-0.06, 0.06);
      const specs = supportFor(x, y, last.z + dz, h, easy).map(finish);
      if (!specs.every((spec) => isFree(spec, 0.05)) || (specs.length > 1 && !apart(specs[0], specs[1], 0.04))) continue;
      const added = specs.map((spec) => addStone({ ...spec, keep: true }));
      const result = tryStep(last, x, y);
      if (result.node) { chain.push(result.node); return; }
      added.forEach(removeStone);
    }
    /* Nothing fitted: clear a landing right ahead and put a plain slab there. */
    const x = last.x + 1.05;
    let high = last.z;
    for (const foot of last.feet) for (const [px, py] of foot.stone.pts) high = Math.max(high, topZ(foot.stone, px, py) - 0.1);
    const slab = finish(shape(rect(0.5, 0.45), x, last.y, 0, high, { kind: "fallback" }));
    stones.filter((stone) => stone.cx > last.x - 0.3 && !apart(slab, stone, 0.45) && !last.feet.some((f) => f.stone === stone))
      .forEach(removeStone);
    addStone({ ...slab, keep: true });
    const result = tryStep(last, x, last.y);
    fallbacks += 1;
    chain.push(result.node || {
      x, y: last.y, z: last.z, h: 0, span: 1.05, hop: 0.1, cost: 0, roll: 0, from: { x: last.x, y: last.y, z: last.z },
      feet: [1, -1].map((side) => ({ x, y: last.y + side * 0.15, z: last.z, stone: stones[stones.length - 1] })),
      S: 0, clear: [0, 0], frontAt: null, hindAt: null
    });
  };
  let fallbacks = 0;

  /* Height of the hidden route near x, for placing clutter relative to it. */
  const routeNear = (x) => {
    let best = chain[0];
    for (const node of chain) if (Math.abs(node.x - x) < Math.abs(best.x - x)) best = node;
    return best;
  };

  /* tilt direction of a loose slab: mostly along the travel direction (up or down), otherwise sideways */
  const tiltDir = () => (randTerrain() < 0.65 ? 0 : Math.PI / 2) + (randTerrain() < 0.5 ? Math.PI : 0) + tr(-0.25, 0.25);

  /* Lower a stone on the camera side of the route until it no longer hides the feet standing behind it. */
  const keepSightLine = (spec) => {
    let top = -Infinity;
    for (const [px, py] of spec.pts) top = Math.max(top, topZ(spec, px, py));
    let cap = Infinity;
    for (const node of chain) {
      const side = node.y - HIP_Y - spec.cy;          // how far the stone is on the camera side of the feet
      if (side <= 0 || Math.abs(node.x - spec.cx - 0.18 * side) > spec.r + 0.55) continue;
      cap = Math.min(cap, node.z + 0.05 + Math.max(0, side - spec.r) * VIEW_TAN);
    }
    if (top > cap) spec.z -= top - cap + tr(0, 0.25);
    return spec;
  };

  const clutterSpec = (x, y, ref) => {
    let pick = randTerrain();
    /* tall things only just beyond the route as seen from the camera (which looks from the right), so they never hide the robot */
    const beyond = y - ref.y;
    if (pick < 0.26 && (beyond < 0.3 || beyond > 2.0)) pick = 0.62 + pick;
    const yaw = tr(0, 6.3);
    if (pick < 0.14) {               // tall pillar
      const local = randTerrain() < 0.4 ? round(tr(0.13, 0.25)) : randTerrain() < 0.5 ? rect(tr(0.14, 0.3), tr(0.14, 0.26)) : rock(tr(0.18, 0.3));
      return shape(local, x, y, yaw, ref.z + tr(0.42, 0.9));
    }
    if (pick < 0.26) return shape(rect(tr(0.35, 0.85), tr(0.03, 0.045)), x, y, yaw, ref.z + tr(0.1, 0.6));   // thin wall
    if (pick < 0.4) return shape(rock(tr(0.22, 0.5)), x, y, yaw, ref.z - tr(0.6, 1.2));                         // sunken block
    if (pick < 0.52) {               // slab too steep to stand on
      const slope = tr(0.5, 0.8);
      const dir = tiltDir();
      return shape(rect(tr(0.3, 0.5), tr(0.25, 0.4)), x, y, yaw, ref.z + tr(-0.2, 0.3), { sx: slope * Math.cos(dir), sy: slope * Math.sin(dir) });
    }
    if (pick < 0.62) return shape(round(tr(0.06, 0.09)), x, y, yaw, ref.z + tr(-0.25, 0.3));                     // stump too small for a foot
    const z = ref.z + tr(-0.38, 0.38);
    const other = randTerrain();
    if (other < 0.4) return shape(rock(tr(0.2, 0.48)), x, y, yaw, z);
    if (other < 0.58) return shape(round(tr(0.13, 0.2)), x, y, yaw, z);
    if (other < 0.74) return shape(randTerrain() < 0.5 ? rock(tr(0.36, 0.52)) : rect(tr(0.32, 0.5), tr(0.26, 0.4)), x, y, yaw, z, { thick: tr(0.04, 0.06), post: true });
    if (other < 0.88) {
      const slope = tr(0.15, 0.38);
      const dir = tiltDir();
      return shape(rect(tr(0.3, 0.48), tr(0.26, 0.4)), x, y, yaw, z, { sx: slope * Math.cos(dir), sy: slope * Math.sin(dir) });
    }
    return shape(rect(tr(0.45, 0.85), tr(0.08, 0.11)), x, y, yaw, z);
  };

  const routeStillWorks = (near) => {
    for (let i = 1; i < chain.length; i += 1) {
      const node = chain[i];
      if (node.x < near.cx - 2.2 || chain[i - 1].x > near.cx + 2.2) continue;
      const again = tryStep(chain[i - 1], node.x, node.y);
      if (!again.node || again.node.feet.some((f, k) => f.stone !== node.feet[k].stone)) return false;
    }
    return true;
  };

  const fillClutter = (upTo) => {
    const tries = Math.round((upTo - filledTo) * 11);
    for (let i = 0; i < tries; i += 1) {
      const x = tr(filledTo, upTo);
      const y = tr(FIELD[0], FIELD[1]);
      /* patchy density: some regions stay empty so stones end up far apart */
      const patch = Math.sin(x * 0.9 + 1.3) * Math.sin(y * 1.4 + x * 0.35) + 0.45 * Math.sin(x * 2.3 + y * 0.7);
      if (patch < -0.25 && randTerrain() < 0.85) continue;
      const spec = keepSightLine(finish(clutterSpec(x, y, routeNear(x))));
      if (!isFree(spec, tr(0.07, 0.32))) continue;
      const stone = addStone(spec);
      if (!routeStillWorks(stone)) removeStone(stone);
    }
    filledTo = upTo;
  };

  const growTerrain = (untilX) => {
    while (chain[chain.length - 1].x < untilX + 2.6) extendChain();
    const upTo = chain[chain.length - 1].x - 1.7;
    if (upTo > filledTo + 0.5) fillClutter(upTo);
  };

  /* ------------------------------------------------------------ search */
  /* Sampled children of a node, cheapest first, plus the samples that failed. */
  const expand = (parent, hintNode, tries) => {
    const kids = [];
    const rejects = [];
    const consider = (x, y, bonus = 0) => {
      const result = tryStep(parent, x, y);
      if (result.node) {
        result.node.cost += 0.07 * randSearch() - bonus;
        kids.push(result.node);
      } else if (result.reject) rejects.push(result.reject);
      return result.node;
    };
    const near = [];
    const seen = new Set();
    for (let ix = 0; ix <= 4; ix += 1) {
      for (let iy = -4; iy <= 4; iy += 1) {
        for (const stone of cellAt(parent.x + ix * CELL, parent.y + iy * CELL)) {
          if (seen.has(stone)) continue;
          seen.add(stone);
          const d = Math.hypot(stone.cx - parent.x, stone.cy - parent.y);
          if (stone.cx - parent.x > 0.1 && d > STEP_MIN - stone.r && d < STEP_MAX + stone.r) near.push(stone);
        }
      }
    }
    near.forEach((stone) => {
      consider(stone.cx, stone.cy);
      for (let i = 0; i < tries; i += 1) consider(stone.cx + sr(-1, 1) * stone.r * 0.7, stone.cy + sr(-1, 1) * stone.r * 0.7);
    });
    for (let i = 0; i < near.length; i += 1) {        // between two small stones: one foot on each
      for (let j = i + 1; j < near.length; j += 1) {
        const d = Math.hypot(near[i].cx - near[j].cx, near[i].cy - near[j].cy);
        if (d > 0.2 && d < 0.5 && near[i].r < 0.3 && near[j].r < 0.3) consider((near[i].cx + near[j].cx) / 2, (near[i].cy + near[j].cy) / 2);
      }
    }
    const aim = clamp(-0.4 * parent.y, -0.35, 0.35);
    for (let i = 0; i < 5; i += 1) {                  // free samples: these are the ones that find gaps
      const d = sr(STEP_MIN, STEP_MAX);
      const ang = aim + sr(-0.7, 0.7);
      consider(parent.x + d * Math.cos(ang), parent.y + d * Math.sin(ang));
    }
    for (const node of chain) {                     // points known to lead on; a path that ends on one cannot be a dead end
      if (node.x <= parent.x + 0.3 || node.x >= parent.x + STEP_MAX) continue;
      const made = consider(node.x, node.y);
      if (made && made.feet.every((f, k) => f.stone === node.feet[k].stone)) made.open = true;
    }
    if (hintNode) consider(hintNode.x, hintNode.y, 0.04);
    kids.sort((p, q) => p.cost - q.cost);
    const kept = [];
    for (const kid of kids) {
      if (kept.length >= KIDS) break;
      if (kept.every((k) => Math.hypot(k.x - kid.x, k.y - kid.y) > 0.2)) kept.push(kid);
    }
    /* show the most telling failures first: blocked and too high before plain gaps */
    const rank = { blocked: 0, height: 1, slope: 2, uneven: 3, reach: 4, edge: 5, gap: 6 };
    rejects.sort((p, q) => rank[p.why] - rank[q.why]);
    const shown = [];
    for (const r of rejects) {
      if (shown.length >= 2) break;
      if (shown.every((k) => Math.hypot(k.x - r.x, k.y - r.y) > 0.3)) shown.push(r);
    }
    return { kids: kept, rejects: shown };
  };

  const grow = (root, hint, born, beam, tries) => {
    const tree = { root, edges: [], best: [], born, died: null };
    let level = [{ node: root, total: 0, edge: null, hintIndex: 0 }];
    for (let depth = 1; depth <= DEPTH && level.length; depth += 1) {
      const next = [];
      level.forEach((item) => {
        const hintNode = item.hintIndex >= 0 && hint ? hint[item.hintIndex] : null;
        const { kids, rejects } = expand(item.node, hintNode, tries);
        kids.forEach((kid) => {
          const edge = { from: item.node, to: kid, depth, ok: true, best: false, parent: item.edge, total: item.total + kid.cost };
          tree.edges.push(edge);
          const sameAsHint = hintNode && Math.hypot(kid.x - hintNode.x, kid.y - hintNode.y) < 1e-6;
          next.push({ node: kid, total: edge.total, edge, hintIndex: sameAsHint ? item.hintIndex + 1 : -1 });
        });
        rejects.forEach((r) => tree.edges.push({ from: item.node, to: r, depth, ok: false, best: false, why: r.why }));
      });
      next.sort((p, q) => p.total - q.total);
      level = next.slice(0, beam);
    }
    let leaf = null;
    tree.edges.forEach((edge) => {
      if (!edge.ok) return;
      const better = !leaf || edge.depth > leaf.depth
        || (edge.depth === leaf.depth && (Boolean(edge.to.open) > Boolean(leaf.to.open) || (Boolean(edge.to.open) === Boolean(leaf.to.open) && edge.total < leaf.total)));
      if (better) leaf = edge;
    });
    for (let edge = leaf; edge; edge = edge.parent) {
      edge.best = true;
      tree.best.unshift(edge.to);
    }
    return tree;
  };

  /* Beam-limited tree search from `root`. `hint` is the previous best path (warm start). */
  const search = (root, hint, born) => {
    growTerrain(root.x + DEPTH * STEP_MAX + 1);
    const tree = grow(root, hint, born, BEAM, 1);
    if (tree.best.length >= DEPTH) return tree;
    const wide = grow(root, hint, born, BEAM * 3, 4);
    return wide.best.length > tree.best.length ? wide : tree;
  };

  /* Last resort when the search finds nothing: head for the hidden route. */
  const forcedStep = (parent) => {
    growTerrain(parent.x + 4);
    let target = chain[chain.length - 1];
    for (const node of chain) {
      const d = Math.hypot(node.x - parent.x, node.y - parent.y);
      if (node.x > parent.x + 0.5 && Math.abs(d - STEP_NOM) < Math.abs(Math.hypot(target.x - parent.x, target.y - parent.y) - STEP_NOM)) target = node;
    }
    const span = Math.hypot(target.x - parent.x, target.y - parent.y);
    return {
      ...target, span, h: Math.atan2(target.y - parent.y, target.x - parent.x), hop: Math.max(0.05, hopFor(clamp(span, STEP_MIN, STEP_MAX), target.z - parent.z)),
      from: { x: parent.x, y: parent.y, z: parent.z }, feet: target.feet.map((f) => ({ ...f })), S: 0, clear: [0, 0], frontAt: null, hindAt: null
    };
  };

  /* ------------------------------------------------------ committed path */
  const path = [];
  let time = 0;
  let travel = 0;
  let hindS = 0;
  let landIndex = 0;
  let hindIndex = 0;
  let tree = null;
  let oldTree = null;
  let forced = 0;

  const commit = (node) => {
    const prev = path[path.length - 1];
    node.S = prev.S + node.span;
    [0, 1].forEach((side) => {
      const a = prev.feet[side];
      const b = node.feet[side];
      let top = Math.max(a.z, b.z);
      for (let i = 1; i < 12; i += 1) top = Math.max(top, topAt(lerp(a.x, b.x, i / 12), lerp(a.y, b.y, i / 12)));
      node.clear[side] = top;
    });
    path.push(node);
  };

  /* Hip-line position on the smoothed path at travel distance s. */
  const pathAt = (s) => {
    let j = 0;
    while (j < path.length - 2 && path[j + 1].S <= s) j += 1;
    const a = path[j];
    const b = path[j + 1];
    const len = b.S - a.S;
    const u = clamp((s - a.S) / len, 0, 1);
    const u2 = u * u;
    const u3 = u2 * u;
    const h00 = 2 * u3 - 3 * u2 + 1;
    const h10 = u3 - 2 * u2 + u;
    const h01 = -2 * u3 + 3 * u2;
    const h11 = u3 - u2;
    return {
      x: h00 * a.x + h10 * len * Math.cos(a.h) + h01 * b.x + h11 * len * Math.cos(b.h),
      y: h00 * a.y + h10 * len * Math.sin(a.h) + h01 * b.y + h11 * len * Math.sin(b.h),
      z: lerp(a.z, b.z, smooth(u)) + STANCE_H + b.hop * Math.sin(Math.PI * u) ** 2,
      roll: lerp(a.roll, b.roll, smooth(u))
    };
  };

  /* Travel distance of the hind hips: the point on the path one body length behind the front hips. */
  const hindTravel = (frontS) => {
    const front = pathAt(frontS);
    const gap = (s) => {
      const p = pathAt(s);
      return Math.hypot(front.x - p.x, front.y - p.y, front.z - p.z) - HIP_SPAN;
    };
    let lo = frontS - HIP_SPAN * 1.3;
    let hi = frontS - HIP_SPAN * 0.4;
    if (gap(lo) < 0) return lo;
    for (let i = 0; i < 16; i += 1) {
      const mid = (lo + hi) / 2;
      if (gap(mid) > 0) lo = mid; else hi = mid;
    }
    return (lo + hi) / 2;
  };

  /* Where one foot is, given the travel distance of its hip. */
  const footAt = (hipS, side) => {
    const shift = side ? LEAD : 0;
    let j = 0;
    while (j < path.length - 2 && path[j + 1].S - SWEEP + shift <= hipS) j += 1;
    const a = path[j];
    const b = path[j + 1];
    const from = a.feet[side];
    if (hipS <= a.S + SWEEP + shift) return { x: from.x, y: from.y, z: from.z, down: true };
    const to = b.feet[side];
    const u = clamp((hipS - a.S - SWEEP - shift) / (b.S - a.S - 2 * SWEEP), 0, 1);
    const e = smooth(u);
    const lift = Math.max(0.15, b.clear[side] + 0.1 - (from.z + to.z) / 2);
    return {
      x: lerp(from.x, to.x, e),
      y: lerp(from.y, to.y, e),
      z: lerp(from.z, to.z, e) + lift * Math.sin(Math.PI * u) ** 1.2,
      down: false
    };
  };

  /* Full robot pose: torso frame plus four solved legs (order FL, FR, HL, HR). */
  const pose = () => {
    const front = pathAt(travel + HIP_SPAN / 2);
    const hind = pathAt(hindS);
    const dx = front.x - hind.x;
    const dy = front.y - hind.y;
    const dz = front.z - hind.z;
    const len = Math.hypot(dx, dy, dz);
    const yaw = Math.atan2(dy, dx);
    const pitch = Math.atan2(dz, Math.hypot(dx, dy));
    const roll = (front.roll + hind.roll) / 2;
    const fwd = { x: dx / len, y: dy / len, z: dz / len };
    const flat = { x: -Math.sin(yaw), y: Math.cos(yaw), z: 0 };
    const up0 = { x: fwd.y * flat.z - fwd.z * flat.y, y: fwd.z * flat.x - fwd.x * flat.z, z: fwd.x * flat.y - fwd.y * flat.x };
    const cr = Math.cos(roll);
    const sn = Math.sin(roll);
    const left = { x: flat.x * cr + up0.x * sn, y: flat.y * cr + up0.y * sn, z: flat.z * cr + up0.z * sn };
    const up = { x: fwd.y * left.z - fwd.z * left.y, y: fwd.z * left.x - fwd.x * left.z, z: fwd.x * left.y - fwd.y * left.x };
    const base = {
      x: (front.x + hind.x) / 2 - up.x * ROBOT.haa.z,
      y: (front.y + hind.y) / 2 - up.y * ROBOT.haa.z,
      z: (front.z + hind.z) / 2 - up.z * ROBOT.haa.z
    };
    const world = (bx, by, bz) => ({
      x: base.x + fwd.x * bx + left.x * by + up.x * bz,
      y: base.y + fwd.y * bx + left.y * by + up.y * bz,
      z: base.z + fwd.z * bx + left.z * by + up.z * bz
    });
    const order = [[1, 1, travel + HIP_SPAN / 2], [1, -1, travel + HIP_SPAN / 2], [-1, 1, hindS], [-1, -1, hindS]];
    const targets = order.map(([, side, hipS]) => footAt(hipS, side > 0 ? 0 : 1));
    /* a planted foot never moves: if a stance leg would have to over-extend, the torso gives way towards that foot */
    for (let pass = 0; pass < 3; pass += 1) {
      order.forEach(([end, side], i) => {
        if (!targets[i].down) return;
        const hip = world(end * ROBOT.haa.x, side * HIP_Y, ROBOT.haa.z);
        const gx = targets[i].x - hip.x;
        const gy = targets[i].y - hip.y;
        const gz = targets[i].z - hip.z;
        const over = Math.hypot(gx, gy, gz) - (REACH - 0.014);
        if (over <= 0) return;
        const k = over / (over + REACH - 0.014);
        base.x += gx * k;
        base.y += gy * k;
        base.z += gz * k;
      });
    }
    const legs = [];
    order.forEach(([end, side], i) => {
      {
        const target = targets[i];
        const ax = end * ROBOT.haa.x;
        const ay = side * ROBOT.haa.y;
        const az = ROBOT.haa.z;
        const rx = target.x - base.x;
        const ry = target.y - base.y;
        const rz = target.z - base.z;
        const solved = legIK(
          rx * fwd.x + ry * fwd.y + rz * fwd.z - ax,
          rx * left.x + ry * left.y + rz * left.z - ay,
          rx * up.x + ry * up.y + rz * up.z - az,
          side
        );
        const at = legFK(solved.q, side);
        legs.push({
          q: solved.q,
          hip: world(ax + at.hip.x, ay + at.hip.y, az + at.hip.z),
          knee: world(ax + at.knee.x, ay + at.knee.y, az + at.knee.z),
          foot: world(ax + at.foot.x, ay + at.foot.y, az + at.foot.z),
          target,
          down: target.down,
          stretched: solved.stretched,
          folded: solved.folded
        });
      }
    });
    return { base, fwd, left, up, yaw, pitch, roll, legs };
  };

  /* ---------------------------------------------------------------- run */
  const start = () => {
    const deck = addStone({ ...shape(rect(2.85, 1.5), -2.5, 0, 0, 0), keep: true });
    for (let i = 0; i < 4; i += 1) {
      const x = -3.34 + i * STEP_NOM;
      path.push({
        x, y: 0, z: 0, h: 0, span: STEP_NOM, hop: 0.1, cost: 0, roll: 0, from: { x: x - STEP_NOM, y: 0, z: 0 },
        feet: [1, -1].map((side) => ({ x, y: side * HIP_Y, z: 0, stone: deck })),
        S: i * STEP_NOM, clear: [0, 0], frontAt: -9, hindAt: -9
      });
    }
    landIndex = 3;
    hindIndex = 3;
    path[3].frontAt = null;
    path[3].hindAt = null;
    chain.push(path[3]);
    travel = path[3].S - SWEEP - HIP_SPAN / 2 - 0.02;
    hindS = hindTravel(travel + HIP_SPAN / 2);
    tree = search(path[3], null, 0);
  };

  const step = (dt) => {
    time += dt;
    travel += SPEED * dt;
    const frontS = travel + HIP_SPAN / 2;
    while (frontS >= path[landIndex].S - SWEEP) {
      path[landIndex].frontAt = time;
      if (!tree.best.length) forced += 1;
      const next = tree.best.length ? tree.best[0] : forcedStep(path[landIndex]);
      commit(next);
      tree.died = time;
      oldTree = tree;
      tree = search(next, oldTree.best.slice(1), time);
      landIndex += 1;
    }
    hindS = Math.max(hindS, hindTravel(frontS));
    while (hindIndex < path.length - 1 && hindS >= path[hindIndex].S - SWEEP) {
      path[hindIndex].hindAt = time;
      hindIndex += 1;
    }
    while (path.length > 8 && hindIndex > 4) {
      path.shift();
      landIndex -= 1;
      hindIndex -= 1;
    }
    const behind = path[0].x - 4.5;
    if (stones.some((stone) => stone.cx + stone.r < behind)) {
      stones.filter((stone) => stone.cx + stone.r < behind).forEach(removeStone);
    }
    while (chain.length > 2 && chain[1].x < behind) chain.shift();
    growTerrain(path[path.length - 1].x + 9);
  };

  start();

  return {
    step,
    pose,
    stones,
    path,
    topAt,
    topZ,
    get version() { return version; },
    get time() { return time; },
    get tree() { return tree; },
    get oldTree() { return oldTree; },
    get landIndex() { return landIndex; },
    get hindIndex() { return hindIndex; },
    get forced() { return forced; },
    get fallbacks() { return fallbacks; }
  };
}
