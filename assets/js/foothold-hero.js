/*
 * Hero animation: a quadruped plans footholds over discrete terrain and
 * bounds across them. Everything is driven by one foothold list, so stance
 * feet stay pinned to the planned points (no sliding).
 * Plain canvas, no dependencies. Add ?fh_t=<seconds> to freeze a frame.
 */
(() => {
  "use strict";

  const canvas = document.getElementById("foothold-canvas");
  if (!canvas || !canvas.getContext) return;
  const ctx = canvas.getContext("2d");

  /* ---- robot and gait (metres, seconds) ---- */
  const HIP_SPAN = 0.52;      // hip-to-hip distance
  const THIGH = 0.285;
  const SHANK = 0.285;
  const STANCE_H = 0.42;      // hip height over the foothold at mid-stance
  const SWEEP = 0.15;         // half of the hip travel while a foot is down
  const SPEED = 1.55;         // forward speed on screen
  const FAR_SHIFT = 0.07;     // far-side legs land slightly ahead
  const STRIDE_MIN = 0.72;
  const STRIDE_MAX = 1.3;
  const STRIDE_NOM = 1.02;
  const EDGE_BACK = 0.09;     // keep-out from a stone's near edge
  const EDGE_FRONT = 0.14;    // and from its far edge (covers FAR_SHIFT)

  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  const lerp = (a, b, u) => a + (b - a) * u;
  const smooth = (u) => u * u * (3 - 2 * u);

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
  let rand, randSample;   // separate streams: terrain shape, planner samples
  const between = (lo, hi) => lo + (hi - lo) * rand();

  /* ---- world state ---- */
  let stones, steps, time, camZ, lastFront, lastHind;

  const stoneTop = (stone, x) => lerp(stone.zl, stone.zr, (x - stone.x0) / (stone.x1 - stone.x0));
  const stoneAt = (x) => stones.find((s) => x >= s.x0 && x <= s.x1) || null;

  const addStone = () => {
    const prev = stones[stones.length - 1];
    const gap = rand() < 0.14 ? between(0.02, 0.06) : between(0.14, 0.37);
    let width = between(0.38, 1.25);
    if (rand() < 0.16) width = between(1.5, 2.1);
    const prevMid = (prev.zl + prev.zr) / 2;
    let mid = prevMid + between(-0.17, 0.2);
    if (rand() < 0.14) mid = prevMid + (rand() < 0.6 ? 0.26 : -0.24);
    mid = clamp(mid, -0.1, 0.4);
    const tilt = rand() < 0.4 ? between(-0.055, 0.055) * Math.min(width, 1.1) : 0;
    const x0 = prev.x1 + gap;
    stones.push({ x0, x1: x0 + width, zl: mid - tilt, zr: mid + tilt });
  };

  const growTerrain = (untilX) => {
    while (stones[stones.length - 1].x1 < untilX) addStone();
  };

  const validSpot = (x) => {
    const stone = stoneAt(x);
    if (!stone) return null;
    if (x < stone.x0 + EDGE_BACK || x > stone.x1 - EDGE_FRONT) return null;
    return stone;
  };

  const scoreSpot = (x, prev) => {
    const stone = validSpot(x);
    if (!stone) return Infinity;
    const z = stoneTop(stone, x);
    const dz = Math.abs(z - prev.z);
    if (dz > 0.4) return Infinity;
    const stride = x - prev.x;
    const edge = Math.min(x - stone.x0 - EDGE_BACK, stone.x1 - EDGE_FRONT - x);
    return (stride - STRIDE_NOM) ** 2 + 0.55 * dz + 0.04 / (0.03 + edge);
  };

  /* Pick the next foothold after `prev`; keep the rejected samples for drawing. */
  const planNext = (born) => {
    const prev = steps[steps.length - 1];
    growTerrain(prev.x + STRIDE_MAX + 1);
    const samples = [];
    const count = 7;
    for (let i = 0; i < count; i += 1) {
      const x = prev.x + lerp(STRIDE_MIN, STRIDE_MAX, (i + 0.15 + 0.7 * randSample()) / count);
      const stone = stoneAt(x);
      let z;
      if (stone) {
        z = stoneTop(stone, x);
      } else {
        const left = [...stones].reverse().find((s) => s.x1 < x);
        const right = stones.find((s) => s.x0 > x);
        z = left && right ? lerp(left.zr, right.zl, (x - left.x1) / (right.x0 - left.x1)) : prev.z;
      }
      samples.push({ x, z, ok: Boolean(validSpot(x)), cost: scoreSpot(x, prev) });
    }
    let best = samples.reduce((a, b) => (b.cost < a.cost ? b : a));
    if (!Number.isFinite(best.cost)) {
      let bestCost = Infinity;
      for (let x = prev.x + STRIDE_MIN; x <= prev.x + STRIDE_MAX; x += 0.01) {
        const cost = scoreSpot(x, prev);
        if (cost < bestCost) {
          bestCost = cost;
          best = { x, z: stoneTop(stoneAt(x), x), ok: true, cost };
        }
      }
      if (!Number.isFinite(bestCost)) {
        const stone = stones.find((s) => s.x1 - EDGE_FRONT > prev.x + STRIDE_MIN) || stones[stones.length - 1];
        const x = clamp(prev.x + STRIDE_NOM, stone.x0 + EDGE_BACK, stone.x1 - EDGE_FRONT);
        best = { x, z: stoneTop(stone, x), ok: true, cost: 0 };
      }
    }
    const stone = stoneAt(best.x + FAR_SHIFT) || stoneAt(best.x);
    steps.push({
      x: best.x,
      z: best.z,
      zFar: stoneTop(stone, best.x + FAR_SHIFT),
      born,
      frontAt: null,
      hindAt: null,
      samples: samples.filter((s) => s !== best)
    });
  };

  /* Highest terrain a swinging foot must clear between two footholds. */
  const clearance = (a, b) => {
    let top = Math.max(a.z, b.z);
    stones.forEach((s) => {
      if (s.x1 > a.x && s.x0 < b.x) {
        top = Math.max(top, stoneTop(s, clamp(a.x, s.x0, s.x1)), stoneTop(s, clamp(b.x, s.x0, s.x1)));
      }
    });
    return top;
  };

  const reset = () => {
    rand = makeRandom(20270214);
    randSample = makeRandom(914);
    stones = [{ x0: -6, x1: 1.9, zl: 0, zr: 0 }];
    steps = [];
    for (let x = -3.06; x < 1.2; x += STRIDE_NOM) {
      steps.push({ x, z: 0, zFar: 0, born: -99, frontAt: -99, hindAt: -99, samples: [] });
    }
    time = 0;
    camZ = 0;
    lastFront = -1;
    lastHind = -1;
  };

  const bodyX = () => 0.35 + SPEED * time;

  /* Hip height as a function of the hip's own x: low over each foothold, a hop between. */
  const hipHeight = (x) => {
    let j = 0;
    while (j < steps.length - 2 && steps[j + 1].x <= x) j += 1;
    const a = steps[j];
    const b = steps[j + 1];
    const span = b.x - a.x;
    const w = clamp((x - a.x) / span, 0, 1);
    const hop = clamp(0.095 * span, 0.05, 0.12) * Math.sin(Math.PI * w) ** 2;
    return lerp(a.z, b.z, smooth(w)) + STANCE_H + hop;
  };

  /* Where a foot is, given its hip x. `shift` moves the far-side legs forward. */
  const footState = (hipX, shift) => {
    const zOf = (s) => (shift ? s.zFar : s.z);
    let j = 0;
    while (j < steps.length - 2 && steps[j + 1].x + shift - SWEEP <= hipX) j += 1;
    const a = steps[j];
    const b = steps[j + 1];
    const ax = a.x + shift;
    const bx = b.x + shift;
    if (hipX <= ax + SWEEP) return { x: ax, z: zOf(a), index: j, down: true };
    const u = clamp((hipX - ax - SWEEP) / (bx - SWEEP - ax - SWEEP), 0, 1);
    const e = smooth(u);
    const lift = Math.max(0.1, clearance(a, b) + 0.09 - lerp(zOf(a), zOf(b), 0.5));
    return {
      x: lerp(ax, bx, e),
      z: lerp(zOf(a), zOf(b), e) + lift * Math.sin(Math.PI * u) ** 1.25,
      index: j,
      down: false
    };
  };

  const pose = () => {
    const x = bodyX();
    const zf = hipHeight(x + HIP_SPAN / 2);
    const zh = hipHeight(x - HIP_SPAN / 2);
    const pitch = Math.atan2(zf - zh, HIP_SPAN);
    const cx = (HIP_SPAN / 2) * Math.cos(pitch);
    const cz = (HIP_SPAN / 2) * Math.sin(pitch);
    const z = (zf + zh) / 2;
    return {
      x, z, pitch,
      front: { x: x + cx, z: z + cz },
      hind: { x: x - cx, z: z - cz },
      feet: {
        frontNear: footState(x + HIP_SPAN / 2, 0),
        hindNear: footState(x - HIP_SPAN / 2, 0),
        frontFar: footState(x + HIP_SPAN / 2, FAR_SHIFT),
        hindFar: footState(x - HIP_SPAN / 2, FAR_SHIFT)
      }
    };
  };

  /* ---- view ---- */
  let width = 0, height = 0, scale = 100, anchorX = 0, groundY = 0, horizon = 3;
  let colors = {};

  const readColors = () => {
    const css = getComputedStyle(document.documentElement);
    const get = (name) => css.getPropertyValue(name).trim();
    colors = {
      bg: get("--bg"),
      ink: get("--text"),
      soft: get("--text-soft"),
      faint: get("--text-faint"),
      line: get("--line"),
      lineStrong: get("--line-strong"),
      stone: get("--bg-soft"),
      accent: get("--accent")
    };
  };

  const resize = () => {
    const box = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    width = Math.max(1, box.width);
    height = Math.max(1, box.height);
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    scale = clamp(width / 6.9, 100, 204);
    scale = Math.min(scale, height / 1.5);
    anchorX = width * (width < 700 ? 0.27 : 0.3);
    groundY = height * 0.77;
    horizon = clamp((width - anchorX) / scale - 0.65, 2.2, 3.7);
  };

  const sx = (x) => anchorX + (x - bodyX()) * scale;
  const sy = (z) => groundY - (z - camZ) * scale;

  const step = (dt) => {
    time += dt;
    const x = bodyX();
    growTerrain(x + (width - anchorX) / scale + 2);
    while (steps[steps.length - 1].x < x + HIP_SPAN / 2 + horizon) planNext(time);
    const p = pose();
    const f = p.feet.frontNear;
    const h = p.feet.hindNear;
    if (f.down && f.index !== lastFront) { steps[f.index].frontAt = time; lastFront = f.index; }
    if (h.down && h.index !== lastHind) { steps[h.index].hindAt = time; lastHind = h.index; }
    const under = (steps[h.index].z + steps[Math.min(f.index + 1, steps.length - 1)].z) / 2;
    camZ += (under - camZ) * (1 - Math.exp(-dt / 0.75));
    const leftEdge = x - anchorX / scale - 2.5;
    while (stones.length > 2 && stones[0].x1 < leftEdge) stones.shift();
    while (steps.length > 4 && steps[1].x < leftEdge) {
      steps.shift();
      lastFront -= 1;
      lastHind -= 1;
    }
  };

  /* ---- drawing ---- */
  const drawStones = () => {
    const bottom = height + 4;
    const fade = ctx.createLinearGradient(0, groundY - 0.5 * scale, 0, height);
    fade.addColorStop(0, colors.lineStrong);
    fade.addColorStop(0.5, colors.line);
    fade.addColorStop(1, colors.bg);
    stones.forEach((s) => {
      const x0 = sx(s.x0), x1 = sx(s.x1);
      if (x1 < -20 || x0 > width + 20) return;
      const y0 = sy(s.zl), y1 = sy(s.zr);
      const r = Math.min(5, (x1 - x0) / 4);
      ctx.beginPath();
      ctx.moveTo(x0, bottom);
      ctx.arcTo(x0, y0, x1, y1, r);
      ctx.arcTo(x1, y1, x1, bottom, r);
      ctx.lineTo(x1, bottom);
      ctx.closePath();
      ctx.fillStyle = fade;
      ctx.fill();
      ctx.beginPath();
      ctx.moveTo(x0 + r, y0 + (y1 - y0) * (r / (x1 - x0)));
      ctx.lineTo(x1 - r, y1 - (y1 - y0) * (r / (x1 - x0)));
      ctx.lineWidth = 2;
      ctx.lineCap = "round";
      ctx.strokeStyle = colors.faint;
      ctx.stroke();
    });
  };

  const envelope = (age, start, hold, end) => {
    if (age < start || age > end) return 0;
    if (age < start + 0.12) return (age - start) / 0.12;
    if (age < hold) return 1;
    return 1 - (age - hold) / (end - hold);
  };

  const drawPlan = () => {
    const dot = clamp(scale * 0.034, 3.4, 6.2);

    for (let j = 1; j < steps.length; j += 1) {
      const s = steps[j];
      const prev = steps[j - 1];
      const age = time - s.born;
      const px = sx(s.x), py = sy(s.z);
      if (px < -40 || sx(prev.x) > width + 40) continue;

      /* search fan: rejected candidates fade out, the chosen one stays */
      if (age < 1.25) {
        s.samples.forEach((c, i) => {
          const a = envelope(age, i * 0.035, 0.62, 1.2);
          if (a <= 0) return;
          const cx = sx(c.x), cy = sy(c.z);
          ctx.globalAlpha = a * 0.3;
          ctx.strokeStyle = colors.faint;
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(sx(prev.x), sy(prev.z));
          ctx.quadraticCurveTo((sx(prev.x) + cx) / 2, Math.min(sy(prev.z), cy) - 0.3 * scale, cx, cy);
          ctx.stroke();
          ctx.globalAlpha = a * 0.85;
          ctx.lineWidth = 1.3;
          ctx.beginPath();
          if (c.ok && Number.isFinite(c.cost)) {
            ctx.arc(cx, cy, dot * 0.6, 0, Math.PI * 2);
          } else {
            const k = dot * 0.55;
            ctx.moveTo(cx - k, cy - k); ctx.lineTo(cx + k, cy + k);
            ctx.moveTo(cx + k, cy - k); ctx.lineTo(cx - k, cy + k);
          }
          ctx.stroke();
        });
        ctx.globalAlpha = 1;
      }

      const shown = clamp((age - 0.3) / 0.22, 0, 1);
      if (shown <= 0) continue;
      const frontDone = s.frontAt !== null;
      const hindDone = s.hindAt !== null;

      /* planned swing path into this foothold */
      if (!hindDone) {
        const apex = Math.min(sy(clearance(prev, s) + 0.1), Math.min(sy(prev.z), py) - 0.16 * scale);
        ctx.globalAlpha = (frontDone ? 0.22 : 0.55) * shown;
        ctx.strokeStyle = colors.accent;
        ctx.lineWidth = 1.4;
        ctx.setLineDash([2, 6]);
        ctx.lineCap = "round";
        ctx.beginPath();
        ctx.moveTo(sx(prev.x), sy(prev.z));
        ctx.quadraticCurveTo((sx(prev.x) + px) / 2, 2 * apex - (sy(prev.z) + py) / 2, px, py);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.globalAlpha = 1;
      }

      /* touchdown ripples */
      [s.frontAt, s.hindAt].forEach((at) => {
        if (at === null) return;
        const k = (time - at) / 0.45;
        if (k < 0 || k > 1) return;
        ctx.globalAlpha = 0.55 * (1 - k);
        ctx.strokeStyle = colors.accent;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.ellipse(px, py, dot * (1.4 + 3.4 * k), dot * (0.7 + 1.5 * k), 0, 0, Math.PI * 2);
        ctx.stroke();
        ctx.globalAlpha = 1;
      });

      /* the foothold marker */
      if (hindDone) {
        ctx.globalAlpha = 0.5;
        ctx.fillStyle = colors.faint;
        ctx.beginPath();
        ctx.arc(px, py, dot * 0.5, 0, Math.PI * 2);
        ctx.fill();
      } else {
        const grow = 0.6 + 0.4 * shown;
        ctx.globalAlpha = shown;
        ctx.fillStyle = colors.bg;
        ctx.strokeStyle = colors.accent;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(px, py, dot * 1.25 * grow, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = colors.accent;
        ctx.beginPath();
        ctx.arc(px, py, dot * (frontDone ? 0.8 : 0.42) * grow, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.globalAlpha = 1;
    }
  };

  const solveLeg = (hip, foot) => {
    const dx = foot.x - hip.x;
    const dz = foot.z - hip.z;
    const reach = THIGH + SHANK - 0.004;
    const dist = clamp(Math.hypot(dx, dz), 0.09, reach);
    const dir = Math.atan2(dz, dx);
    const bend = Math.acos(clamp((THIGH * THIGH + dist * dist - SHANK * SHANK) / (2 * THIGH * dist), -1, 1));
    return {
      knee: { x: hip.x + THIGH * Math.cos(dir - bend), z: hip.z + THIGH * Math.sin(dir - bend) },
      foot: { x: hip.x + dist * Math.cos(dir), z: hip.z + dist * Math.sin(dir) }
    };
  };

  const drawLeg = (hip, state, near) => {
    const leg = solveLeg(hip, state);
    const color = near ? colors.ink : colors.faint;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.strokeStyle = color;
    ctx.lineWidth = scale * (near ? 0.064 : 0.056);
    ctx.beginPath();
    ctx.moveTo(sx(hip.x), sy(hip.z));
    ctx.lineTo(sx(leg.knee.x), sy(leg.knee.z));
    ctx.stroke();
    ctx.lineWidth = scale * (near ? 0.04 : 0.035);
    ctx.beginPath();
    ctx.moveTo(sx(leg.knee.x), sy(leg.knee.z));
    ctx.lineTo(sx(leg.foot.x), sy(leg.foot.z) - scale * 0.03);
    ctx.stroke();
    if (near) {
      ctx.fillStyle = colors.bg;
      ctx.beginPath();
      ctx.arc(sx(leg.knee.x), sy(leg.knee.z), scale * 0.017, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.fillStyle = near && state.down ? colors.accent : color;
    ctx.beginPath();
    ctx.arc(sx(leg.foot.x), sy(leg.foot.z) - scale * 0.03, scale * 0.032, 0, Math.PI * 2);
    ctx.fill();
  };

  const roundRect = (x, y, w, h, r) => {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  };

  const drawBody = (p) => {
    const m = scale;
    ctx.save();
    ctx.translate(sx(p.x), sy(p.z));
    ctx.rotate(-p.pitch);
    ctx.fillStyle = colors.ink;
    roundRect(-0.37 * m, -0.088 * m, 0.76 * m, 0.14 * m, 0.05 * m);
    ctx.fill();
    roundRect(0.265 * m, -0.118 * m, 0.125 * m, 0.09 * m, 0.03 * m);   // sensor head
    ctx.fill();
    roundRect(-0.03 * m, -0.122 * m, 0.1 * m, 0.05 * m, 0.016 * m);    // lidar
    ctx.fill();
    ctx.fillStyle = colors.accent;
    ctx.beginPath();
    ctx.arc(0.362 * m, -0.07 * m, 0.016 * m, 0, Math.PI * 2);          // camera
    ctx.fill();
    ctx.strokeStyle = colors.bg;
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = Math.max(1, 0.012 * m);
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(-0.15 * m, -0.018 * m);
    ctx.lineTo(0.15 * m, -0.018 * m);
    ctx.stroke();
    ctx.globalAlpha = 1;
    [-HIP_SPAN / 2, HIP_SPAN / 2].forEach((hx) => {
      ctx.fillStyle = colors.bg;
      ctx.strokeStyle = colors.ink;
      ctx.lineWidth = Math.max(1.5, 0.018 * m);
      ctx.beginPath();
      ctx.arc(hx * m, 0, 0.052 * m, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = colors.ink;
      ctx.beginPath();
      ctx.arc(hx * m, 0, 0.016 * m, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();
  };

  const fadeEdges = () => {
    ctx.save();
    ctx.globalCompositeOperation = "destination-out";
    const left = ctx.createLinearGradient(0, 0, width * 0.07, 0);
    left.addColorStop(0, "rgba(0,0,0,1)");
    left.addColorStop(1, "rgba(0,0,0,0)");
    ctx.fillStyle = left;
    ctx.fillRect(0, 0, width * 0.07, height);
    const right = ctx.createLinearGradient(width * 0.88, 0, width, 0);
    right.addColorStop(0, "rgba(0,0,0,0)");
    right.addColorStop(1, "rgba(0,0,0,1)");
    ctx.fillStyle = right;
    ctx.fillRect(width * 0.88, 0, width * 0.12, height);
    ctx.restore();
  };

  const draw = () => {
    ctx.clearRect(0, 0, width, height);
    const p = pose();
    drawStones();
    drawPlan();
    drawLeg(p.hind, p.feet.hindFar, false);
    drawLeg(p.front, p.feet.frontFar, false);
    drawBody(p);
    drawLeg(p.hind, p.feet.hindNear, true);
    drawLeg(p.front, p.feet.frontNear, true);
    fadeEdges();
  };

  /* ---- run loop ---- */
  const advance = (seconds) => {
    for (let left = seconds; left > 1e-6; left -= 1 / 60) step(Math.min(1 / 60, left));
  };

  let frame = 0, last = 0, visible = true;
  const still = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const frozen = new URLSearchParams(window.location.search).get("fh_t");

  const tick = (now) => {
    frame = 0;
    const dt = clamp((now - last) / 1000, 0, 0.05);
    last = now;
    step(dt);
    draw();
    if (visible && !document.hidden) frame = requestAnimationFrame(tick);
  };
  const play = () => {
    if (frame || still || frozen !== null) return;
    last = performance.now();
    frame = requestAnimationFrame(tick);
  };

  const start = () => {
    reset();
    if (frozen !== null) advance(Math.max(0, Number(frozen) || 0));
    else advance(still ? 2.6 : 1.2);
  };
  const onResize = () => {
    resize();
    if (still || frozen !== null) start();   // a still frame is rebuilt for the new width
    draw();
  };

  readColors();
  resize();
  start();
  draw();

  if ("ResizeObserver" in window) new ResizeObserver(onResize).observe(canvas);
  else window.addEventListener("resize", onResize);
  new MutationObserver(() => { readColors(); draw(); })
    .observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
  if ("IntersectionObserver" in window) {
    new IntersectionObserver((entries) => {
      visible = entries[0].isIntersecting;
      if (visible) play();
    }).observe(canvas);
  }
  document.addEventListener("visibilitychange", () => { if (!document.hidden) play(); });
  play();
})();
