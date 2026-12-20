/*
 * Simulation behind the 3D hero animation. No DOM and no rendering here.
 *
 * A field of stepping stones is generated ahead of the robot. On every
 * front-foot landing a small tree search (sampled children, beam-pruned,
 * fixed depth) picks the next footholds; the first step of the best path
 * is committed and the search is re-rooted. The bounding gait is driven
 * only by the committed foothold list, so stance feet never slide.
 *
 * Frame: x forward, y left, z up. Units: metres, seconds.
 */

export const ROBOT = { hipSpan: 0.52, hipWidth: 0.22, track: 0.24, thigh: 0.3, shank: 0.3 };

const STANCE_H = 0.4;      // hip height over the foothold at mid-stance
const SWEEP = 0.13;        // half of the hip travel while a foot pair is down
const LEAD = 0.025;        // right legs touch down slightly after left legs
const SPEED = 1.7;         // travel speed along the path
const STEP_MIN = 0.68;
const STEP_MAX = 1.28;
const STEP_NOM = 0.98;
const UP_MAX = 0.38;
const DOWN_MAX = 0.46;
const TURN_MAX = 0.78;     // largest heading away from straight ahead
const TURN_STEP = 0.85;    // largest heading change in one step
const BODY_CLEAR = 0.24;   // stones under the flight path must stay this far below the hips
const DEPTH = 4;           // search depth in steps
const BEAM = 4;            // nodes expanded per level
const KIDS = 4;            // children kept per expanded node
const LANES = [-0.99, -0.33, 0.33, 0.99];

const REACH_SAFE = ROBOT.thigh + ROBOT.shank - 0.035;
const RISE_BUDGET = Math.sqrt(REACH_SAFE ** 2 - (SWEEP + LEAD + 0.05) ** 2) - STANCE_H;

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

export function createSim(seed = 20270214) {
  const randTerrain = makeRandom(seed);
  const randSearch = makeRandom(seed ^ 0x9e3779b9);
  const tr = (lo, hi) => lo + (hi - lo) * randTerrain();
  const sr = (lo, hi) => lo + (hi - lo) * randSearch();

  /* ------------------------------------------------------------ terrain */
  const stones = [];
  let stoneId = 0;
  const cursor = LANES.map(() => 1.15);
  let lastHazard = 0;

  const addStone = (cx, cy, a, b, yaw, z) => {
    const stone = { id: stoneId += 1, cx, cy, a, b, yaw, z, cos: Math.cos(yaw), sin: Math.sin(yaw) };
    stones.push(stone);
    return stone;
  };

  const groundHeight = (x, y) => {
    const hills = 0.25 * Math.sin(x * 0.43) + 0.12 * Math.sin(x * 1.12 + 1.7);
    const side = 0.11 * Math.sin(x * 0.31 + y * 2.3);
    return (hills + side) * clamp((x - 1) / 3, 0, 1);
  };

  const growTerrain = (untilX) => {
    let lane = 0;
    for (let guard = 0; guard < 400; guard += 1) {
      lane = cursor.indexOf(Math.min(...cursor));
      if (cursor[lane] >= untilX) break;
      const hazardOk = cursor[lane] - lastHazard > 1.6;      // keep pits and pillars apart so a way through exists
      let gap = tr(0.2, 0.42);
      if (hazardOk && randTerrain() < 0.06) { gap = tr(0.5, 0.7); lastHazard = cursor[lane] + gap; }
      let a = tr(0.21, 0.37);
      if (randTerrain() < 0.12) a = tr(0.45, 0.58);
      let b = tr(0.205, 0.265);
      let cy = LANES[lane] + tr(-0.02, 0.02);
      let span = 1;
      const mate = lane + 1;
      if (lane % 2 === 0 && Math.abs(cursor[mate] - cursor[lane]) < 0.22 && randTerrain() < 0.16) {
        b = tr(0.52, 0.6);                                           // a wide slab across two lanes
        cy = (LANES[lane] + LANES[mate]) / 2;
        span = 2;
      }
      const from = span === 2 ? Math.max(cursor[lane], cursor[mate]) : cursor[lane];
      const yaw = tr(-1, 1) * (a > 0.48 || span === 2 ? 0.035 : 0.1);
      const cx = from + gap + a;
      let z = groundHeight(cx, cy) + tr(-0.06, 0.06);
      if (span === 1 && cx > 4 && cx - lastHazard > 1.6 && randTerrain() < 0.09) {
        z += tr(0.42, 0.6);                                    // a pillar the search has to avoid
        lastHazard = cx;
      }
      addStone(cx, cy, a, b, yaw, z);
      cursor[lane] = cx + a;
      if (span === 2) cursor[mate] = cx + a;
    }
  };

  const toLocal = (stone, x, y) => {
    const dx = x - stone.cx;
    const dy = y - stone.cy;
    return [dx * stone.cos + dy * stone.sin, -dx * stone.sin + dy * stone.cos];
  };
  const inside = (stone, x, y, margin) => {
    const [lx, ly] = toLocal(stone, x, y);
    return Math.abs(lx) <= stone.a - margin && Math.abs(ly) <= stone.b - margin;
  };
  const stoneAt = (x, y) => {
    let hit = null;
    for (const stone of stones) {
      if (Math.abs(x - stone.cx) > 3.2) continue;
      if (inside(stone, x, y, 0) && (!hit || stone.z > hit.z)) hit = stone;
    }
    return hit;
  };

  /* ------------------------------------------------------------- nodes */
  /* A node is where one pair of feet lands: centre point, heading, two feet. */
  const footPoints = (x, y, h) => {
    const nx = -Math.sin(h) * ROBOT.track / 2;
    const ny = Math.cos(h) * ROBOT.track / 2;
    return [{ x: x + nx, y: y + ny }, { x: x - nx, y: y - ny }];
  };

  /* Pull a point into the part of the stone where both feet still fit. */
  const snapInto = (stone, x, y, h) => {
    const rel = h - stone.yaw;
    const half = ROBOT.track / 2;
    const mx = Math.max(0.02, stone.a - 0.06 - half * Math.abs(Math.sin(rel)));
    const my = Math.max(0.02, stone.b - 0.06 - half * Math.abs(Math.cos(rel)));
    const [lx, ly] = toLocal(stone, x, y);
    const cx = clamp(lx, -mx, mx);
    const cy = clamp(ly, -my, my);
    return [stone.cx + cx * stone.cos - cy * stone.sin, stone.cy + cx * stone.sin + cy * stone.cos];
  };

  const hopFor = (span, dz) => {
    const w = (SWEEP + LEAD) / span;
    const want = clamp(0.19 + 0.1 * (span - 1) - 0.27 * Math.abs(dz), 0.08, 0.21);   // flat strides hop highest
    const cap = (RISE_BUDGET - Math.abs(dz) * smooth(w)) / Math.sin(Math.PI * w) ** 2;
    return Math.min(want, cap);
  };

  /* True if no stone between the two footholds reaches up to the body in flight. */
  const flightClear = (parent, x, y, z, h, hop) => {
    const nx = -Math.sin(h);
    const ny = Math.cos(h);
    for (let i = 1; i < 10; i += 1) {
      const u = i / 10;
      const limit = lerp(parent.z, z, smooth(u)) + STANCE_H + hop * Math.sin(Math.PI * u) ** 2 - BODY_CLEAR;
      for (const off of [-0.2, 0, 0.2]) {
        const stone = stoneAt(lerp(parent.x, x, u) + nx * off, lerp(parent.y, y, u) + ny * off);
        if (stone && stone.z > limit) return false;
      }
    }
    return true;
  };

  /* Try to make a child of `parent` at (x, y). Returns {node} or {reject}. */
  const tryStep = (parent, x, y, stoneHint) => {
    const stone = stoneHint || stoneAt(x, y);
    if (!stone) return { reject: { x, y, z: parent.z - 0.12, why: "gap" } };
    let h = Math.atan2(y - parent.y, x - parent.x);
    [x, y] = snapInto(stone, x, y, h);
    const dx = x - parent.x;
    const dy = y - parent.y;
    const span = Math.hypot(dx, dy);
    h = Math.atan2(dy, dx);
    if (span < STEP_MIN || span > STEP_MAX) return {};
    if (Math.abs(h) > TURN_MAX || Math.abs(wrap(h - parent.h)) > TURN_STEP) return {};
    const dz = stone.z - parent.z;
    if (dz > UP_MAX || dz < -DOWN_MAX) return { reject: { x, y, z: stone.z, why: "height" } };
    const feet = footPoints(x, y, h);
    if (!feet.every((f) => inside(stone, f.x, f.y, 0.035))) return { reject: { x, y, z: stone.z, why: "edge" } };
    const hop = hopFor(span, dz);
    if (hop < 0.05) return { reject: { x, y, z: stone.z, why: "reach" } };
    if (!flightClear(parent, x, y, stone.z, h, hop)) return { reject: { x, y, z: stone.z, why: "blocked" } };
    const turn = wrap(h - parent.h);
    const cost = 1.1 * (span - STEP_NOM) ** 2 + 0.07 * Math.abs(dz) + 0.09 * y * y
      + 0.3 * turn * turn + 0.14 * h * h + 0.07 * randSearch();
    return {
      node: {
        x, y, z: stone.z, h, stone, span, hop, cost,
        feet: feet.map((f) => ({ x: f.x, y: f.y, z: stone.z })),
        S: 0, clear: [0, 0], frontAt: null, hindAt: null
      }
    };
  };

  /* Sampled children of a node, cheapest first, plus the samples that failed. */
  const expand = (parent, hintNode, tries) => {
    const kids = [];
    const rejects = [];
    const consider = (result) => {
      if (result.node) kids.push(result.node);
      else if (result.reject) rejects.push(result.reject);
    };
    const aim = clamp(-0.38 * parent.y, -0.32, 0.32);
    const ix = parent.x + STEP_NOM * Math.cos(aim);
    const iy = parent.y + STEP_NOM * Math.sin(aim);
    for (const stone of stones) {
      const ahead = stone.cx - parent.x;
      if (ahead < 0.15 || ahead > 2.1 || Math.abs(stone.cy - parent.y) > 1.7) continue;
      consider(tryStep(parent, ix, iy, stone));
      for (let i = 0; i < tries; i += 1) {
        const lx = sr(-1, 1) * stone.a;
        const ly = sr(-1, 1) * stone.b;
        consider(tryStep(parent, stone.cx + lx * stone.cos - ly * stone.sin, stone.cy + lx * stone.sin + ly * stone.cos, stone));
      }
    }
    for (let i = 0; i < 3; i += 1) {            // free samples: these are the ones that find gaps
      const d = sr(STEP_MIN, STEP_MAX);
      const ang = aim + sr(-0.6, 0.6);
      consider(tryStep(parent, parent.x + d * Math.cos(ang), parent.y + d * Math.sin(ang), null));
    }
    if (hintNode) {
      const again = tryStep(parent, hintNode.x, hintNode.y, hintNode.stone);
      if (again.node) { again.node.cost -= 0.04; kids.push(again.node); }
    }
    kids.sort((p, q) => p.cost - q.cost);
    const kept = [];
    for (const kid of kids) {
      if (kept.length >= KIDS) break;
      if (kept.every((k) => Math.hypot(k.x - kid.x, k.y - kid.y) > 0.16)) kept.push(kid);
    }
    const shown = [];
    for (const r of rejects) {
      if (shown.length >= 1) break;
      if (shown.every((k) => Math.hypot(k.x - r.x, k.y - r.y) > 0.25)) shown.push(r);
    }
    return { kids: kept, rejects: shown };
  };

  /* Beam-limited tree search from `root`. `hint` is the previous best path (warm start). */
  const search = (root, hint, born) => {
    const tree = grow(root, hint, born, BEAM, 2);
    return tree.best.length >= DEPTH ? tree : widest(tree, grow(root, hint, born, BEAM * 3, 6));
  };
  const widest = (a, b) => (b.best.length > a.best.length ? b : a);

  const grow = (root, hint, born, beam, tries) => {
    growTerrain(root.x + DEPTH * STEP_MAX + 2);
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
      if (!leaf || edge.depth > leaf.depth || (edge.depth === leaf.depth && edge.total < leaf.total)) leaf = edge;
    });
    for (let edge = leaf; edge; edge = edge.parent) {
      edge.best = true;
      tree.best.unshift(edge.to);
    }
    return tree;
  };

  /* Last resort when the search finds nothing: step onto the closest stone ahead. */
  const forcedStep = (parent) => {
    growTerrain(parent.x + 4);
    let best = null;
    stones.forEach((stone) => {
      if (stone.cx < parent.x + 0.5) return;
      const d = Math.hypot(stone.cx - parent.x - STEP_NOM, stone.cy - parent.y) + 3 * Math.abs(stone.z - parent.z);
      if (!best || d < best.d) best = { stone, d };
    });
    const { stone } = best;
    const h0 = Math.atan2(stone.cy - parent.y, stone.cx - parent.x);
    const [x, y] = snapInto(stone, parent.x + STEP_NOM * Math.cos(h0), parent.y + STEP_NOM * Math.sin(h0), h0);
    const h = Math.atan2(y - parent.y, x - parent.x);
    const span = Math.hypot(x - parent.x, y - parent.y);
    return {
      x, y, z: stone.z, h, stone, span, hop: Math.max(0.03, hopFor(span, stone.z - parent.z)), cost: 0,
      feet: footPoints(x, y, h).map((f) => ({ x: f.x, y: f.y, z: stone.z })),
      S: 0, clear: [0, 0], frontAt: null, hindAt: null
    };
  };

  /* ------------------------------------------------------ committed path */
  const path = [];
  let time = 0;
  let travel = 0;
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
      for (let i = 1; i < 8; i += 1) {
        const stone = stoneAt(lerp(a.x, b.x, i / 8), lerp(a.y, b.y, i / 8));
        if (stone) top = Math.max(top, stone.z);
      }
      node.clear[side] = top;
    });
    path.push(node);
  };

  const segment = (s) => {
    let j = 0;
    while (j < path.length - 2 && path[j + 1].S <= s) j += 1;
    return j;
  };

  /* Position on the smoothed path at travel distance s. */
  const pathAt = (s) => {
    const j = segment(s);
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
    const hop = b.hop * Math.sin(Math.PI * u) ** 2;
    return {
      x: h00 * a.x + h10 * len * Math.cos(a.h) + h01 * b.x + h11 * len * Math.cos(b.h),
      y: h00 * a.y + h10 * len * Math.sin(a.h) + h01 * b.y + h11 * len * Math.sin(b.h),
      z: lerp(a.z, b.z, smooth(u)) + STANCE_H + hop
    };
  };

  /* Where one foot is, given the travel distance of its hip. */
  const footAt = (hipS, side) => {
    const shift = side ? LEAD : 0;
    let j = 0;
    while (j < path.length - 2 && path[j + 1].S - SWEEP + shift <= hipS) j += 1;
    const a = path[j];
    const b = path[j + 1];
    const from = a.feet[side];
    if (hipS <= a.S + SWEEP + shift) return { x: from.x, y: from.y, z: from.z, down: true, index: j };
    const to = b.feet[side];
    const u = clamp((hipS - a.S - SWEEP - shift) / (b.S - a.S - 2 * SWEEP), 0, 1);
    const e = smooth(u);
    const lift = Math.max(0.13, b.clear[side] + 0.08 - (from.z + to.z) / 2);
    return {
      x: lerp(from.x, to.x, e),
      y: lerp(from.y, to.y, e),
      z: lerp(from.z, to.z, e) + lift * Math.sin(Math.PI * u) ** 1.2,
      down: false,
      index: j
    };
  };

  const solveLeg = (hip, foot, back) => {
    let dx = foot.x - hip.x;
    let dy = foot.y - hip.y;
    let dz = foot.z - hip.z;
    const raw = Math.hypot(dx, dy, dz);
    const dist = clamp(raw, 0.1, ROBOT.thigh + ROBOT.shank - 0.004);
    dx /= raw; dy /= raw; dz /= raw;
    const along = back.x * dx + back.y * dy + back.z * dz;
    let px = back.x - along * dx;
    let py = back.y - along * dy;
    let pz = back.z - along * dz;
    const pn = Math.hypot(px, py, pz) || 1;
    px /= pn; py /= pn; pz /= pn;
    const cosA = clamp((ROBOT.thigh ** 2 + dist * dist - ROBOT.shank ** 2) / (2 * ROBOT.thigh * dist), -1, 1);
    const sinA = Math.sqrt(1 - cosA * cosA);
    return {
      hip,
      knee: {
        x: hip.x + ROBOT.thigh * (cosA * dx + sinA * px),
        y: hip.y + ROBOT.thigh * (cosA * dy + sinA * py),
        z: hip.z + ROBOT.thigh * (cosA * dz + sinA * pz)
      },
      foot: { x: hip.x + dist * dx, y: hip.y + dist * dy, z: hip.z + dist * dz },
      down: foot.down,
      stretched: raw > dist + 1e-9
    };
  };

  /* Full robot pose: body frame plus four solved legs (order FL, FR, HL, HR). */
  const pose = () => {
    const half = ROBOT.hipSpan / 2;
    const front = pathAt(travel + half);
    const hind = pathAt(travel - half);
    const flat = Math.hypot(front.x - hind.x, front.y - hind.y);
    const yaw = Math.atan2(front.y - hind.y, front.x - hind.x);
    const pitch = Math.atan2(front.z - hind.z, flat);
    const fwd = { x: Math.cos(pitch) * Math.cos(yaw), y: Math.cos(pitch) * Math.sin(yaw), z: Math.sin(pitch) };
    const left = { x: -Math.sin(yaw), y: Math.cos(yaw), z: 0 };
    const centre = { x: (front.x + hind.x) / 2, y: (front.y + hind.y) / 2, z: (front.z + hind.z) / 2 };
    const back = { x: -fwd.x, y: -fwd.y, z: -fwd.z };
    const legs = [];
    [[half, travel + half], [-half, travel - half]].forEach(([along, hipS]) => {
      [0, 1].forEach((side) => {
        const lat = (side ? -1 : 1) * ROBOT.hipWidth / 2;
        const hip = {
          x: centre.x + fwd.x * along + left.x * lat,
          y: centre.y + fwd.y * along + left.y * lat,
          z: centre.z + fwd.z * along
        };
        legs.push(solveLeg(hip, footAt(hipS, side), back));
      });
    });
    return { centre, yaw, pitch, fwd, left, legs };
  };

  /* ---------------------------------------------------------------- run */
  const start = () => {
    addStone(-2.05, 0, 3.1, 1.35, 0, 0);
    growTerrain(10);
    for (let i = 0; i < 4; i += 1) {
      const x = -3.3 + i * STEP_NOM;
      path.push({
        x, y: 0, z: 0, h: 0, stone: stones[0], span: STEP_NOM, hop: 0.1, cost: 0,
        feet: footPoints(x, 0, 0).map((f) => ({ x: f.x, y: f.y, z: 0 })),
        S: i * STEP_NOM, clear: [0, 0], frontAt: -9, hindAt: -9
      });
    }
    landIndex = 3;
    hindIndex = 3;
    path[3].frontAt = null;
    path[3].hindAt = null;
    travel = path[3].S - SWEEP - ROBOT.hipSpan / 2 - 0.02;
    tree = search(path[3], null, 0);
  };

  const step = (dt) => {
    time += dt;
    travel += SPEED * dt;
    const half = ROBOT.hipSpan / 2;
    while (travel + half >= path[landIndex].S - SWEEP) {
      path[landIndex].frontAt = time;
      if (!tree.best.length) forced += 1;
      const next = tree.best.length ? tree.best[0] : forcedStep(path[landIndex]);
      commit(next);
      if (oldTree) oldTree = null;
      tree.died = time;
      oldTree = tree;
      tree = search(next, oldTree.best.slice(1), time);
      landIndex += 1;
    }
    while (hindIndex < path.length - 1 && travel - half >= path[hindIndex].S - SWEEP) {
      path[hindIndex].hindAt = time;
      hindIndex += 1;
    }
    const behind = path[Math.max(0, hindIndex - 1)].x - 5;
    while (stones.length > 4 && stones[0].cx + stones[0].a < behind) stones.shift();
    while (path.length > 8 && hindIndex > 4) {
      path.shift();
      landIndex -= 1;
      hindIndex -= 1;
    }
    growTerrain(path[path.length - 1].x + 9);
  };

  start();

  return {
    step,
    pose,
    stones,
    path,
    get time() { return time; },
    get tree() { return tree; },
    get oldTree() { return oldTree; },
    get landIndex() { return landIndex; },
    get hindIndex() { return hindIndex; },
    get forced() { return forced; },
    stoneAt
  };
}
