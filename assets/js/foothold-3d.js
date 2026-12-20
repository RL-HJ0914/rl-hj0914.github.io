/*
 * 3D hero animation: draws the simulation in foothold-sim.js with three.js.
 * The search tree is drawn as it is built: explored branches, rejected
 * samples, then the selected path. Falls back to the 2D canvas version
 * (foothold-hero.js) when WebGL is not available.
 * Add ?fh_t=<seconds> to freeze a frame.
 */
import * as THREE from "../vendor/three/three.custom.min.js";
import { createSim, ROBOT } from "./foothold-sim.js";

const stage = document.querySelector(".focus-stage");
const flatCanvas = document.getElementById("foothold-canvas");

const useFlat = () => {
  if (!stage || stage.dataset.renderer === "2d") return;
  stage.dataset.renderer = "2d";
  const script = document.createElement("script");
  script.src = new URL("./foothold-hero.js", import.meta.url).href;
  document.body.appendChild(script);
};

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const lerp = (a, b, u) => a + (b - a) * u;
const ease = (u) => u * u * (3 - 2 * u);

const STONE_DEPTH = 2.6;
const GROW_STEP = 0.05;     // delay between tree levels
const GROW_TIME = 0.11;     // time one branch takes to extend
const PICK_AT = 0.25;       // when the selected path lights up

function init() {
  const canvas = document.createElement("canvas");
  canvas.id = "foothold-3d";
  canvas.setAttribute("role", "img");
  canvas.setAttribute("aria-label", "Animation of a quadruped robot bounding across stepping stones of different heights. A search tree of candidate footholds grows ahead of the robot, dead ends are discarded, one path is selected, and the feet land on it.");
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;

  stage.prepend(canvas);
  flatCanvas.style.display = "none";
  stage.dataset.renderer = "webgl";

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(13, 2, 1, 80);
  const sun = new THREE.DirectionalLight(0xffffff, 2.3);
  const sky = new THREE.HemisphereLight(0xffffff, 0x888888, 1.7);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.bias = -0.0006;
  sun.shadow.normalBias = 0.035;
  Object.assign(sun.shadow.camera, { left: -8, right: 8, top: 5, bottom: -5, near: 1, far: 26 });
  scene.add(sun, sun.target, sky);

  /* sim frame (x forward, y left, z up) -> three frame (y up) */
  const V = (p, lift = 0) => new THREE.Vector3(p.x, p.z + lift, -p.y);
  const setV = (v, p, lift = 0) => v.set(p.x, p.z + lift, -p.y);

  /* ---- colours, taken from the page theme ---- */
  const tone = { bg: new THREE.Color(), ink: new THREE.Color(), accent: new THREE.Color(), faint: new THREE.Color(), branch: new THREE.Color(), stone: new THREE.Color(), reject: new THREE.Color() };
  const stoneMat = new THREE.MeshLambertMaterial({ color: 0xffffff });
  const fadeTo = { value: new THREE.Color() };
  /* stone sides fade into the page background below the top surface */
  stoneMat.onBeforeCompile = (shader) => {
    shader.uniforms.uFadeTo = fadeTo;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying float vDepth;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nvDepth = -position.y;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying float vDepth;\nuniform vec3 uFadeTo;")
      .replace("#include <fog_fragment>", "#include <fog_fragment>\ngl_FragColor.rgb = mix(gl_FragColor.rgb, uFadeTo, smoothstep(0.05, 0.62, vDepth));");
  };
  const bodyMat = new THREE.MeshLambertMaterial();
  const jointMat = new THREE.MeshLambertMaterial();
  const accentMat = new THREE.MeshLambertMaterial();
  const lensMat = new THREE.MeshBasicMaterial();
  const discMat = new THREE.MeshBasicMaterial({ color: 0xffffff, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
  const ribbonMat = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide, fog: false });

  const readTheme = () => {
    const css = getComputedStyle(document.documentElement);
    const get = (name) => css.getPropertyValue(name).trim();
    const dark = document.documentElement.dataset.theme === "dark";
    tone.bg.set(get("--bg"));
    tone.ink.set(get("--text"));
    tone.accent.set(get("--accent"));
    tone.faint.set(get("--text-faint"));
    tone.branch.set(get("--text-soft"));
    tone.stone.set(get("--bg")).lerp(new THREE.Color(get("--line-strong")), dark ? 0.9 : 0.36);
    tone.reject.set(dark ? "#e2857a" : "#c4564b");
    scene.fog = new THREE.Fog(tone.bg.clone(), 16, 27);
    fadeTo.value.copy(tone.bg).convertLinearToSRGB();
    bodyMat.color.copy(tone.ink).lerp(tone.bg, dark ? 0.04 : 0.03);
    jointMat.color.copy(tone.ink).lerp(tone.bg, 0.42);
    accentMat.color.copy(tone.accent);
    lensMat.color.copy(tone.accent);
    sky.groundColor.copy(tone.bg).lerp(tone.ink, dark ? 0.0 : 0.25);
    sky.intensity = dark ? 1.5 : 1.25;
    sun.intensity = dark ? 2.2 : 2.0;
  };

  /* ---- stones ---- */
  const MAX_STONES = 128;
  const stoneGeo = new THREE.BoxGeometry(1, 1, 1);
  stoneGeo.translate(0, -0.5, 0);
  const stoneMesh = new THREE.InstancedMesh(stoneGeo, stoneMat, MAX_STONES);
  stoneMesh.castShadow = true;
  stoneMesh.receiveShadow = true;
  stoneMesh.frustumCulled = false;
  scene.add(stoneMesh);
  const dummy = new THREE.Object3D();
  const tint = new THREE.Color();

  /* ---- markers: flat discs on the stone tops ---- */
  const MAX_DISCS = 400;
  const discGeo = new THREE.CircleGeometry(1, 24);
  discGeo.rotateX(-Math.PI / 2);
  const discMesh = new THREE.InstancedMesh(discGeo, discMat, MAX_DISCS);
  discMesh.frustumCulled = false;
  scene.add(discMesh);
  let discCount = 0;
  const disc = (p, radius, color, lift = 0.008) => {
    if (discCount >= MAX_DISCS || radius <= 0.001) return;
    dummy.position.set(p.x, p.z + lift, -p.y);
    dummy.rotation.set(0, 0, 0);
    dummy.scale.set(radius, 1, radius);
    dummy.updateMatrix();
    discMesh.setMatrixAt(discCount, dummy.matrix);
    discMesh.setColorAt(discCount, color);
    discCount += 1;
  };

  /* ---- ribbons: camera-facing lines with per-vertex alpha ---- */
  const MAX_VERTS = 16000;
  const ribbonPos = new Float32Array(MAX_VERTS * 3);
  const ribbonCol = new Float32Array(MAX_VERTS * 4);
  const ribbonIdx = new Uint16Array(MAX_VERTS * 3);
  const ribbonGeo = new THREE.BufferGeometry();
  ribbonGeo.setAttribute("position", new THREE.BufferAttribute(ribbonPos, 3).setUsage(THREE.DynamicDrawUsage));
  ribbonGeo.setAttribute("color", new THREE.BufferAttribute(ribbonCol, 4).setUsage(THREE.DynamicDrawUsage));
  ribbonGeo.setIndex(new THREE.BufferAttribute(ribbonIdx, 1).setUsage(THREE.DynamicDrawUsage));
  const ribbons = new THREE.Mesh(ribbonGeo, ribbonMat);
  ribbons.frustumCulled = false;
  ribbons.renderOrder = 5;
  scene.add(ribbons);
  let vertCount = 0;
  let indexCount = 0;
  let pixel = 0.005;          // world size of one CSS pixel at distance 1
  const tangent = new THREE.Vector3();
  const view = new THREE.Vector3();
  const side = new THREE.Vector3();

  /* points: array of Vector3; alpha may be a number or a function of the point index */
  const ribbon = (points, count, widthPx, color, alpha) => {
    if (count < 2 || vertCount + count * 2 > MAX_VERTS) return;
    for (let i = 0; i < count; i += 1) {
      const p = points[i];
      tangent.subVectors(points[Math.min(i + 1, count - 1)], points[Math.max(i - 1, 0)]);
      view.subVectors(camera.position, p);
      const half = widthPx * pixel * view.length() * 0.5;
      side.crossVectors(tangent, view).normalize().multiplyScalar(half);
      const a = typeof alpha === "function" ? alpha(i / (count - 1)) : alpha;
      for (let k = 0; k < 2; k += 1) {
        const v = vertCount + i * 2 + k;
        const sign = k ? -1 : 1;
        ribbonPos[v * 3] = p.x + side.x * sign;
        ribbonPos[v * 3 + 1] = p.y + side.y * sign;
        ribbonPos[v * 3 + 2] = p.z + side.z * sign;
        ribbonCol[v * 4] = color.r;
        ribbonCol[v * 4 + 1] = color.g;
        ribbonCol[v * 4 + 2] = color.b;
        ribbonCol[v * 4 + 3] = a;
      }
      if (i < count - 1) {
        const v = vertCount + i * 2;
        ribbonIdx.set([v, v + 1, v + 2, v + 1, v + 3, v + 2], indexCount);
        indexCount += 6;
      }
    }
    vertCount += count * 2;
  };

  const ARC_N = 14;
  const arcBuf = Array.from({ length: 40 }, () => new THREE.Vector3());
  /* Arc from a to b (sim points), drawn up to fraction `upTo`. */
  const arc = (a, b, upTo, widthPx, color, alpha, apexScale = 1) => {
    if (upTo <= 0.02) return;
    const dist = Math.hypot(b.x - a.x, b.y - a.y);
    const apex = (0.1 + 0.17 * dist + 0.35 * Math.max(0, b.z - a.z)) * apexScale;
    const n = Math.max(2, Math.ceil(ARC_N * upTo));
    for (let i = 0; i < n; i += 1) {
      const u = (i / (n - 1)) * upTo;
      arcBuf[i].set(lerp(a.x, b.x, u), lerp(a.z, b.z, u) + apex * 4 * u * (1 - u) + 0.012, -lerp(a.y, b.y, u));
    }
    ribbon(arcBuf, n, widthPx, color, alpha);
  };
  const cross = (p, size, widthPx, color, alpha) => {
    [[1, 1], [1, -1]].forEach(([sxn, syn]) => {
      arcBuf[0].set(p.x - size * sxn, p.z + 0.012, -(p.y - size * syn));
      arcBuf[1].set(p.x + size * sxn, p.z + 0.012, -(p.y + size * syn));
      ribbon(arcBuf, 2, widthPx, color, alpha);
    });
  };
  const ring = (p, radius, widthPx, color, alpha) => {
    const n = 26;
    for (let i = 0; i < n; i += 1) {
      const t = (i / (n - 1)) * Math.PI * 2;
      arcBuf[i].set(p.x + radius * Math.cos(t), p.z + 0.014, -(p.y + radius * Math.sin(t)));
    }
    ribbon(arcBuf, n, widthPx, color, alpha);
  };

  /* ---- robot ---- */
  const robot = new THREE.Group();
  scene.add(robot);
  const cast = (mesh) => { mesh.castShadow = true; mesh.receiveShadow = true; return mesh; };
  const halfSpan = ROBOT.hipSpan / 2;
  const halfWidth = ROBOT.hipWidth / 2;
  {
    const len = 0.74, lo = -0.055, hi = 0.075, r = 0.045;
    const shape = new THREE.Shape();
    shape.moveTo(-len / 2 + r, lo);
    shape.lineTo(len / 2 - r, lo);
    shape.quadraticCurveTo(len / 2, lo, len / 2, lo + r);
    shape.lineTo(len / 2, hi - r);
    shape.quadraticCurveTo(len / 2, hi, len / 2 - r, hi);
    shape.lineTo(-len / 2 + r, hi);
    shape.quadraticCurveTo(-len / 2, hi, -len / 2, hi - r);
    shape.lineTo(-len / 2, lo + r);
    shape.quadraticCurveTo(-len / 2, lo, -len / 2 + r, lo);
    const depth = 0.13;
    const torsoGeo = new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: true, bevelThickness: 0.022, bevelSize: 0.02, bevelSegments: 4, curveSegments: 10 });
    torsoGeo.translate(0, 0, -depth / 2);
    robot.add(cast(new THREE.Mesh(torsoGeo, bodyMat)));
    const head = cast(new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.062, 0.13), bodyMat));
    head.position.set(0.315, 0.1, 0);
    const lens = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.026, 0.09), lensMat);
    lens.position.set(0.378, 0.1, 0);
    const lidar = cast(new THREE.Mesh(new THREE.CylinderGeometry(0.043, 0.043, 0.05, 24), jointMat));
    lidar.position.set(0.07, 0.118, 0);
    robot.add(head, lens, lidar);
    const motorGeo = new THREE.CylinderGeometry(0.06, 0.06, 0.07, 24);
    motorGeo.rotateX(Math.PI / 2);
    [-1, 1].forEach((fx) => [-1, 1].forEach((fz) => {
      const motor = cast(new THREE.Mesh(motorGeo, jointMat));
      motor.position.set(fx * halfSpan, 0, fz * (halfWidth - 0.008));
      robot.add(motor);
    }));
  }
  const thighGeo = new THREE.CapsuleGeometry(0.031, ROBOT.thigh - 0.02, 4, 14);
  const shankGeo = new THREE.CapsuleGeometry(0.021, ROBOT.shank - 0.035, 4, 12);
  const kneeGeo = new THREE.SphereGeometry(0.036, 16, 12);
  const footGeo = new THREE.SphereGeometry(0.037, 16, 12);
  const legs = [0, 1, 2, 3].map(() => {
    const parts = {
      thigh: cast(new THREE.Mesh(thighGeo, bodyMat)),
      shank: cast(new THREE.Mesh(shankGeo, bodyMat)),
      knee: cast(new THREE.Mesh(kneeGeo, jointMat)),
      foot: cast(new THREE.Mesh(footGeo, bodyMat))
    };
    scene.add(parts.thigh, parts.shank, parts.knee, parts.foot);
    return parts;
  });
  const UP = new THREE.Vector3(0, 1, 0);
  const pa = new THREE.Vector3();
  const pb = new THREE.Vector3();
  const dir = new THREE.Vector3();
  const link = (mesh, a, b) => {
    dir.subVectors(b, a);
    mesh.position.copy(a).addScaledVector(dir, 0.5);
    mesh.quaternion.setFromUnitVectors(UP, dir.normalize());
  };
  const basis = new THREE.Matrix4();
  const FOOT_LIFT = 0.034;

  const drawRobot = (pose) => {
    const f = V(pose.fwd);
    const l = V(pose.left);
    const up = new THREE.Vector3().crossVectors(l, f).negate();   // fwd x left in the sim frame
    basis.makeBasis(f, up, l.clone().negate());
    robot.quaternion.setFromRotationMatrix(basis);
    setV(robot.position, pose.centre);
    pose.legs.forEach((leg, i) => {
      const parts = legs[i];
      setV(pa, leg.hip);
      setV(pb, leg.knee);
      link(parts.thigh, pa, pb);
      parts.knee.position.copy(pb);
      setV(pa, leg.foot, FOOT_LIFT);
      link(parts.shank, pb, pa);
      parts.foot.position.copy(pa);
      parts.foot.material = leg.down ? accentMat : bodyMat;
    });
  };

  /* ---- scene content that changes every frame ---- */
  const drawStones = (sim) => {
    let n = 0;
    for (const s of sim.stones) {
      if (n >= MAX_STONES) break;
      dummy.position.set(s.cx, s.z, -s.cy);
      dummy.rotation.set(0, s.yaw, 0);
      dummy.scale.set(s.a * 2, STONE_DEPTH, s.b * 2);
      dummy.updateMatrix();
      stoneMesh.setMatrixAt(n, dummy.matrix);
      const k = ((s.id * 2654435761) >>> 0) / 4294967296;
      stoneMesh.setColorAt(n, tint.copy(tone.stone).lerp(tone.bg, 0.28 * k));
      n += 1;
    }
    stoneMesh.count = n;
    stoneMesh.instanceMatrix.needsUpdate = true;
    if (stoneMesh.instanceColor) stoneMesh.instanceColor.needsUpdate = true;
  };

  const drawTree = (tree, now, liveAge) => {
    if (!tree) return;
    const age = now - tree.born;
    const dying = tree.died !== null;
    const fade = dying ? clamp(1 - (now - tree.died) / 0.2, 0, 1) : 1;
    /* a replaced tree keeps its chosen path on screen until the new tree has picked one */
    const bestFade = dying ? clamp(1 - (liveAge - PICK_AT) / 0.12, 0, 1) : 1;
    const picked = clamp((age - PICK_AT) / 0.2, 0, 1);
    if (fade <= 0 && bestFade <= 0) return;

    tree.edges.forEach((edge) => {
      const grown = clamp((age - (edge.depth - 1) * GROW_STEP) / GROW_TIME, 0, 1);
      if (grown <= 0) return;
      if (!edge.ok) {
        const a = fade * 0.75 * (1 - 0.5 * picked);
        if (a <= 0.01) return;
        arc(edge.from, edge.to, ease(grown), 1.3, tone.reject, (u) => a * (1 - 0.55 * u), 0.8);
        if (grown >= 1) cross(edge.to, 0.045, 1.5, tone.reject, a);
        return;
      }
      const a = fade * lerp(0.78, 0.34, picked);
      if (a > 0.01) {
        arc(edge.from, edge.to, ease(grown), 1.6, tone.branch, a);
        if (grown >= 1 && !edge.best) disc(edge.to, 0.026 * fade, tint.copy(tone.faint).lerp(tone.bg, 0.35 + 0.3 * picked));
      }
    });

    /* the selected path lights up from the root outwards */
    const count = tree.best.length;
    let from = tree.root;
    tree.best.forEach((node, i) => {
      const lit = clamp(picked * count * 1.15 - i, 0, 1) * bestFade;
      if (lit > 0) {
        arc(from, node, dying ? 1 : ease(lit), 2.7, tone.accent, 0.95 * (dying ? lit : 1));
        if (lit > 0.6) {
          disc(node, 0.058 * lit, tone.accent);
          disc(node, 0.034 * lit, tone.bg, 0.011);
        }
      }
      from = node;
    });
  };

  const drawPath = (sim, now) => {
    const { path } = sim;
    path.forEach((node, i) => {
      const used = node.hindAt !== null;
      node.feet.forEach((foot) => {
        if (used) disc(foot, 0.022, tint.copy(tone.faint).lerp(tone.bg, 0.45));
        else disc(foot, 0.046, tone.accent);
      });
      [node.frontAt, node.hindAt].forEach((at) => {
        if (at === null) return;
        const k = (now - at) / 0.5;
        if (k < 0 || k > 1) return;
        node.feet.forEach((foot) => ring(foot, 0.06 + 0.2 * ease(k), 1.8, tone.accent, 0.7 * (1 - k)));
      });
      /* committed step the feet are flying to */
      if (i > 0 && node.frontAt === null) arc(path[i - 1], node, 1, 3, tone.accent, 0.95);
      else if (i > 0 && node.hindAt === null) arc(path[i - 1], node, 1, 2, tone.accent, 0.35);
    });
  };

  /* ---- camera ---- */
  const focus = { x: 0, y: 0, z: 0, ready: false };
  const target = new THREE.Vector3();
  const placeCamera = (pose, dt) => {
    const k = focus.ready ? 1 - Math.exp(-dt / 0.55) : 1;
    focus.x = pose.centre.x;
    focus.y += (pose.centre.y * 0.55 - focus.y) * k;
    focus.z += (pose.centre.z - 0.5 - focus.z) * k;
    focus.ready = true;
    const wide = clamp((camera.aspect - 1.3) / 1.7, 0, 1);
    const dist = lerp(16.5, 10.4, wide);
    target.set(focus.x + lerp(0.75, 1.55, wide), focus.z + 0.26, -focus.y);
    camera.position.set(target.x - 0.14 * dist, target.y + 0.6 * dist, target.z + 0.79 * dist);
    camera.lookAt(target);
    sun.target.position.copy(target);
    sun.position.set(target.x - 4.5, target.y + 9, target.z + 3.2);
  };

  /* ---- frame ---- */
  let sim = createSim();
  let width = 1, height = 1;
  const resize = () => {
    const box = stage.getBoundingClientRect();
    width = Math.max(1, Math.round(box.width));
    height = Math.max(1, Math.round(canvas.getBoundingClientRect().height));
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    pixel = (2 * Math.tan((camera.fov * Math.PI) / 360)) / height;
  };

  const frame = (dt) => {
    const pose = sim.pose();
    placeCamera(pose, dt);
    camera.updateMatrixWorld();
    discCount = 0;
    vertCount = 0;
    indexCount = 0;
    drawStones(sim);
    drawRobot(pose);
    const now = sim.time;
    const liveAge = now - sim.tree.born;
    drawTree(sim.oldTree, now, liveAge);
    drawTree(sim.tree, now, liveAge);
    drawPath(sim, now);
    discMesh.count = discCount;
    discMesh.instanceMatrix.needsUpdate = true;
    if (discMesh.instanceColor) discMesh.instanceColor.needsUpdate = true;
    ribbonGeo.setDrawRange(0, indexCount);
    ribbonGeo.attributes.position.needsUpdate = true;
    ribbonGeo.attributes.color.needsUpdate = true;
    ribbonGeo.index.needsUpdate = true;
    renderer.render(scene, camera);
  };

  const advance = (seconds) => {
    for (let left = seconds; left > 1e-6; left -= 1 / 60) sim.step(Math.min(1 / 60, left));
  };

  const still = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const frozen = new URLSearchParams(window.location.search).get("fh_t");
  const WARMUP = 2.2;   // start with the robot already out on the stones

  let raf = 0, last = 0, visible = true;
  const tick = (nowMs) => {
    raf = 0;
    const dt = clamp((nowMs - last) / 1000, 0, 0.05);
    last = nowMs;
    sim.step(dt);
    frame(dt);
    if (visible && !document.hidden) raf = requestAnimationFrame(tick);
  };
  const play = () => {
    if (raf || still || frozen !== null) return;
    last = performance.now();
    raf = requestAnimationFrame(tick);
  };

  readTheme();
  resize();
  advance(frozen !== null ? WARMUP + Math.max(0, Number(frozen) || 0) : still ? WARMUP + 1.3 : WARMUP);
  frame(0);
  document.documentElement.dataset.fhReady = "1";

  if ("ResizeObserver" in window) new ResizeObserver(() => { resize(); frame(0); }).observe(stage);
  else window.addEventListener("resize", () => { resize(); frame(0); });
  new MutationObserver(() => { readTheme(); frame(0); })
    .observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
  if ("IntersectionObserver" in window) {
    new IntersectionObserver((entries) => {
      visible = entries[0].isIntersecting;
      if (visible) play();
    }).observe(canvas);
  }
  document.addEventListener("visibilitychange", () => { if (!document.hidden) play(); });
  canvas.addEventListener("webglcontextlost", (event) => {
    event.preventDefault();
    cancelAnimationFrame(raf);
    raf = 0;
    canvas.remove();
    flatCanvas.style.display = "";
    useFlat();
  });
  play();
}

if (stage && flatCanvas) {
  try {
    init();
  } catch (error) {
    document.getElementById("foothold-3d")?.remove();
    flatCanvas.style.display = "";
    useFlat();
  }
}
