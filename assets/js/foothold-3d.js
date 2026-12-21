/*
 * 3D hero animation: draws the simulation in foothold-sim.js with three.js.
 * The search tree is drawn as it is built: explored branches, rejected
 * samples, then the selected path. The robot is Raibo2: joint layout from its
 * URDF, simplified link meshes from assets/models/raibo2.json.
 * Falls back to the 2D canvas version (foothold-hero.js) when WebGL is not
 * available. Add ?fh_t=<seconds> to freeze a frame.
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

const STONE_DEPTH = 4.5;    // how far solid stones reach down (they fade out before that)
const GROW_STEP = 0.035;     // delay between tree levels
const GROW_TIME = 0.08;     // time one branch takes to extend
const PICK_AT = 0.17;       // when the selected path lights up

/* Non-indexed positions and normals, smooth across shallow edges and sharp across steep ones. */
function creased(position, index, angle) {
  const faces = index.length / 3;
  const faceNormal = new Float32Array(faces * 3);
  const unit = new Float32Array(faces * 3);
  const start = new Uint32Array(position.length / 3 + 1);
  for (let f = 0; f < faces; f += 1) {
    const a = index[f * 3] * 3;
    const b = index[f * 3 + 1] * 3;
    const c = index[f * 3 + 2] * 3;
    const ux = position[b] - position[a], uy = position[b + 1] - position[a + 1], uz = position[b + 2] - position[a + 2];
    const vx = position[c] - position[a], vy = position[c + 1] - position[a + 1], vz = position[c + 2] - position[a + 2];
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    faceNormal.set([nx, ny, nz], f * 3);
    unit.set([nx / len, ny / len, nz / len], f * 3);
    for (let k = 0; k < 3; k += 1) start[index[f * 3 + k] + 1] += 1;
  }
  for (let i = 1; i < start.length; i += 1) start[i] += start[i - 1];
  const fill = start.slice();
  const around = new Uint32Array(index.length);
  for (let f = 0; f < faces; f += 1) for (let k = 0; k < 3; k += 1) { around[fill[index[f * 3 + k]]] = f; fill[index[f * 3 + k]] += 1; }
  const limit = Math.cos(angle);
  const outPosition = new Float32Array(index.length * 3);
  const outNormal = new Float32Array(index.length * 3);
  for (let f = 0; f < faces; f += 1) {
    for (let k = 0; k < 3; k += 1) {
      const v = index[f * 3 + k];
      let nx = 0, ny = 0, nz = 0;
      for (let j = start[v]; j < start[v + 1]; j += 1) {
        const g = around[j] * 3;
        if (unit[g] * unit[f * 3] + unit[g + 1] * unit[f * 3 + 1] + unit[g + 2] * unit[f * 3 + 2] >= limit) { nx += faceNormal[g]; ny += faceNormal[g + 1]; nz += faceNormal[g + 2]; }
      }
      const len = Math.hypot(nx, ny, nz) || 1;
      const o = (f * 3 + k) * 3;
      outPosition.set([position[v * 3], position[v * 3 + 1], position[v * 3 + 2]], o);
      outNormal.set([nx / len, ny / len, nz / len], o);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(outPosition, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(outNormal, 3));
  return geometry;
}

async function loadLinkMeshes() {
  const response = await fetch(new URL("../models/raibo2.json", import.meta.url));
  if (!response.ok) throw new Error("mesh file missing");
  const file = await response.json();
  const text = atob(file.data);
  const bytes = new Uint8Array(text.length);
  for (let i = 0; i < text.length; i += 1) bytes[i] = text.charCodeAt(i);
  const out = {};
  file.meshes.forEach((mesh) => {
    const packed = new Uint16Array(bytes.buffer, mesh.offset, mesh.verts * 3);
    const index = new Uint16Array(bytes.buffer, mesh.offset + mesh.verts * 6, mesh.tris * 3);
    const position = new Float32Array(mesh.verts * 3);
    for (let i = 0; i < packed.length; i += 1) position[i] = mesh.min[i % 3] + (packed[i] / 65535) * mesh.size[i % 3];
    out[mesh.name] = creased(position, index, 0.7);
  });
  return out;
}

function init() {
  const canvas = document.createElement("canvas");
  canvas.id = "foothold-3d";
  canvas.setAttribute("role", "img");
  canvas.setAttribute("aria-label", "Animation of a quadruped robot bounding across scattered stepping stones: rocks, narrow beams, thin plates, tilted slabs, with tall pillars and walls in the way. A search tree of candidate footholds grows ahead of the robot, dead ends are discarded, one path is selected, and the feet land on it.");
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;

  stage.prepend(canvas);
  flatCanvas.style.display = "none";
  stage.dataset.renderer = "webgl";

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(7.5, 2, 4, 140);
  const sun = new THREE.DirectionalLight(0xffffff, 2.3);
  const sky = new THREE.HemisphereLight(0xffffff, 0x888888, 1.7);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.bias = -0.0008;
  sun.shadow.normalBias = 0.03;
  Object.assign(sun.shadow.camera, { left: -9, right: 9, top: 6.5, bottom: -6.5, near: 1, far: 30 });
  scene.add(sun, sun.target, sky);

  /* sim frame (x forward, y left, z up) -> three frame (y up) */
  const V = (p, lift = 0) => new THREE.Vector3(p.x, p.z + lift, -p.y);

  /* ---- colours, taken from the page theme ---- */
  const tone = { bg: new THREE.Color(), ink: new THREE.Color(), accent: new THREE.Color(), faint: new THREE.Color(), branch: new THREE.Color(), stone: new THREE.Color(), reject: new THREE.Color() };
  const uniforms = { uFadeTo: { value: new THREE.Color() }, uTintTo: { value: new THREE.Color() }, uFloor: { value: -2 }, uBand: { value: 1.2 } };
  const stoneMat = new THREE.MeshLambertMaterial({ color: 0xffffff });
  /* per-stone tint, and everything fades into the page background below a floor height */
  stoneMat.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, uniforms);
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nattribute float tint;\nvarying float vTint;\nvarying float vHeight;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nvTint = tint;\nvHeight = (modelMatrix * vec4(position, 1.0)).y;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying float vTint;\nvarying float vHeight;\nuniform vec3 uFadeTo;\nuniform vec3 uTintTo;\nuniform float uFloor;\nuniform float uBand;")
      .replace("#include <color_fragment>", "#include <color_fragment>\ndiffuseColor.rgb = mix(diffuseColor.rgb, uTintTo, vTint);")
      .replace("#include <fog_fragment>", "#include <fog_fragment>\ngl_FragColor.rgb = mix(uFadeTo, gl_FragColor.rgb, smoothstep(uFloor, uFloor + uBand, vHeight));");
  };
  const bodyMat = new THREE.MeshStandardMaterial({ roughness: 0.62, metalness: 0.1 });
  const jointMat = new THREE.MeshStandardMaterial({ roughness: 0.5, metalness: 0.15 });
  const footMat = new THREE.MeshStandardMaterial({ roughness: 0.8, metalness: 0 });
  const accentMat = new THREE.MeshStandardMaterial({ roughness: 0.6, metalness: 0 });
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
    tone.stone.set(get("--bg")).lerp(new THREE.Color(get("--line-strong")), dark ? 0.9 : 0.4);
    tone.reject.set(dark ? "#e2857a" : "#c4564b");
    scene.fog = new THREE.Fog(tone.bg.clone(), 31, 50);
    uniforms.uFadeTo.value.copy(tone.bg).convertLinearToSRGB();
    uniforms.uTintTo.value.copy(dark ? tone.bg : tone.ink);
    stoneMat.color.copy(tone.stone);
    bodyMat.color.copy(tone.ink).lerp(tone.bg, dark ? 0.06 : 0.05);
    jointMat.color.copy(tone.ink).lerp(tone.bg, dark ? 0.3 : 0.34);
    footMat.color.copy(tone.ink).lerp(tone.bg, dark ? 0.2 : 0.12);
    accentMat.color.copy(tone.accent);
    sky.groundColor.copy(tone.bg).lerp(tone.ink, dark ? 0.0 : 0.25);
    sky.intensity = dark ? 1.5 : 1.25;
    sun.intensity = dark ? 2.2 : 2.0;
  };

  /* ---- stones: one mesh, rebuilt whenever the set of stones changes ---- */
  const STONE_VERTS = 60000;
  const stonePos = new Float32Array(STONE_VERTS * 3);
  const stoneNor = new Float32Array(STONE_VERTS * 3);
  const stoneTint = new Float32Array(STONE_VERTS);
  const stoneGeo = new THREE.BufferGeometry();
  stoneGeo.setAttribute("position", new THREE.BufferAttribute(stonePos, 3).setUsage(THREE.DynamicDrawUsage));
  stoneGeo.setAttribute("normal", new THREE.BufferAttribute(stoneNor, 3).setUsage(THREE.DynamicDrawUsage));
  stoneGeo.setAttribute("tint", new THREE.BufferAttribute(stoneTint, 1).setUsage(THREE.DynamicDrawUsage));
  const stoneMesh = new THREE.Mesh(stoneGeo, stoneMat);
  stoneMesh.castShadow = true;
  stoneMesh.receiveShadow = true;
  stoneMesh.frustumCulled = false;
  scene.add(stoneMesh);
  let stoneCount = 0;
  let stoneVersion = -1;

  /* one triangle given in sim coordinates, flat-shaded */
  const tri = (a, b, c, tint) => {
    if (stoneCount + 3 > STONE_VERTS) return;
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len; ny /= len; nz /= len;
    [a, b, c].forEach((p) => {
      const o = stoneCount * 3;
      stonePos[o] = p[0]; stonePos[o + 1] = p[2]; stonePos[o + 2] = -p[1];
      stoneNor[o] = nx; stoneNor[o + 1] = nz; stoneNor[o + 2] = -ny;
      stoneTint[stoneCount] = tint;
      stoneCount += 1;
    });
  };
  /* walls of a prism between an upper and a lower outline (both counter-clockwise from above) */
  const walls = (upper, lower, tint) => {
    for (let i = 0; i < upper.length; i += 1) {
      const j = (i + 1) % upper.length;
      tri(upper[i], lower[i], lower[j], tint);
      tri(upper[i], lower[j], upper[j], tint);
    }
  };
  const buildStones = (sim) => {
    stoneCount = 0;
    for (const stone of sim.stones) {
      const hash = ((stone.id * 2654435761) >>> 0) / 4294967296;
      const tint = 0.03 + 0.11 * hash;
      const top = stone.pts.map(([x, y]) => [x, y, sim.topZ(stone, x, y)]);
      for (let i = 1; i < top.length - 1; i += 1) tri(top[0], top[i], top[i + 1], tint);
      if (stone.post) {
        const under = top.map(([x, y, z]) => [x, y, z - stone.thick]);
        walls(top, under, tint + 0.05);
        for (let i = 1; i < under.length - 1; i += 1) tri(under[0], under[i + 1], under[i], tint + 0.12);
        const w = 0.045;
        const z = stone.z - stone.thick;
        const ring = [[-w, -w], [w, -w], [w, w], [-w, w]].map(([dx, dy]) => [stone.cx + dx, stone.cy + dy]);
        walls(ring.map(([x, y]) => [x, y, z]), ring.map(([x, y]) => [x, y, z - STONE_DEPTH]), tint + 0.1);
      } else {
        const low = Math.min(...top.map((p) => p[2])) - STONE_DEPTH;
        walls(top, top.map(([x, y]) => [x, y, low]), tint);
      }
    }
    stoneGeo.setDrawRange(0, stoneCount);
    stoneGeo.attributes.position.needsUpdate = true;
    stoneGeo.attributes.normal.needsUpdate = true;
    stoneGeo.attributes.tint.needsUpdate = true;
    stoneVersion = sim.version;
  };

  /* ---- markers: flat discs lying on the stone surfaces ---- */
  const MAX_DISCS = 500;
  const discGeo = new THREE.CircleGeometry(1, 24);
  discGeo.rotateX(-Math.PI / 2);
  const discMesh = new THREE.InstancedMesh(discGeo, discMat, MAX_DISCS);
  discMesh.frustumCulled = false;
  scene.add(discMesh);
  const dummy = new THREE.Object3D();
  const UP = new THREE.Vector3(0, 1, 0);
  const normal = new THREE.Vector3();
  const surface = (stone) => (stone ? normal.set(-stone.sx, 1, stone.sy).normalize() : normal.set(0, 1, 0));
  let discCount = 0;
  const disc = (p, radius, color, lift = 0.008) => {
    if (discCount >= MAX_DISCS || radius <= 0.001) return;
    surface(p.stone);
    dummy.position.set(p.x, p.z, -p.y).addScaledVector(normal, lift);
    dummy.quaternion.setFromUnitVectors(UP, normal);
    dummy.scale.set(radius, 1, radius);
    dummy.updateMatrix();
    discMesh.setMatrixAt(discCount, dummy.matrix);
    discMesh.setColorAt(discCount, color);
    discCount += 1;
  };

  /* ---- ribbons: camera-facing lines with per-vertex alpha ---- */
  const MAX_VERTS = 20000;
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

  /* points: array of Vector3; alpha may be a number or a function of the position along the line */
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
    const apex = (0.1 + 0.17 * dist + 0.3 * Math.abs(b.z - a.z)) * apexScale;
    const n = Math.max(2, Math.ceil(ARC_N * upTo));
    for (let i = 0; i < n; i += 1) {
      const u = (i / (n - 1)) * upTo;
      arcBuf[i].set(lerp(a.x, b.x, u), lerp(a.z, b.z, u) + apex * 4 * u * (1 - u) + 0.012, -lerp(a.y, b.y, u));
    }
    ribbon(arcBuf, n, widthPx, color, alpha);
  };
  /* straight line between two sim points, slightly above the surface */
  const bar = (a, b, widthPx, color, alpha) => {
    arcBuf[0].set(a.x, a.z + 0.014, -a.y);
    arcBuf[1].set(b.x, b.z + 0.014, -b.y);
    ribbon(arcBuf, 2, widthPx, color, alpha);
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
    const sx = p.stone ? p.stone.sx : 0;
    const sy = p.stone ? p.stone.sy : 0;
    for (let i = 0; i < n; i += 1) {
      const t = (i / (n - 1)) * Math.PI * 2;
      const dx = radius * Math.cos(t);
      const dy = radius * Math.sin(t);
      arcBuf[i].set(p.x + dx, p.z + sx * dx + sy * dy + 0.014, -(p.y + dy));
    }
    ribbon(arcBuf, n, widthPx, color, alpha);
  };

  /* ---- robot: the URDF joint tree, in the sim frame under a z-up -> y-up turn ---- */
  const zUp = new THREE.Group();
  zUp.rotation.x = -Math.PI / 2;
  scene.add(zUp);
  const torso = new THREE.Group();
  zUp.add(torso);
  const cast = (mesh) => { mesh.castShadow = true; mesh.receiveShadow = true; return mesh; };
  const standIn = [];          // simple shapes shown until the link meshes arrive
  const stand = (parent, mesh) => { standIn.push(cast(mesh)); parent.add(mesh); return mesh; };
  const along = (geometry) => geometry.rotateX(Math.PI / 2);          // capsule and cylinder axes from y to z

  stand(torso, new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.3, 0.13), bodyMat)).position.z = 0.045;
  const legs = [[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([end, sideSign]) => {
    const haa = new THREE.Group();
    haa.position.set(end * ROBOT.haa.x, sideSign * ROBOT.haa.y, ROBOT.haa.z);
    const hfe = new THREE.Group();
    hfe.position.set(0, sideSign * ROBOT.hipY, 0);
    const kfe = new THREE.Group();
    kfe.position.set(0, 0, -ROBOT.thigh);
    const foot = new THREE.Group();
    foot.position.set(0, 0, -ROBOT.shank);
    torso.add(haa);
    haa.add(hfe);
    hfe.add(kfe);
    kfe.add(foot);
    const motor = stand(haa, new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.1, 20), jointMat));
    motor.position.y = sideSign * 0.03;
    stand(hfe, new THREE.Mesh(along(new THREE.CapsuleGeometry(0.03, ROBOT.thigh - 0.02, 4, 12)), bodyMat)).position.z = -ROBOT.thigh / 2;
    stand(kfe, new THREE.Mesh(along(new THREE.CapsuleGeometry(0.02, ROBOT.shank - 0.03, 4, 12)), bodyMat)).position.z = -ROBOT.shank / 2;
    const sole = stand(foot, new THREE.Mesh(new THREE.SphereGeometry(0.028, 14, 10), footMat));
    return { haa, hfe, kfe, foot, soles: [sole], end, sideSign };
  });

  const useMeshes = (meshes) => {
    standIn.forEach((mesh) => { mesh.parent.remove(mesh); mesh.geometry.dispose(); });
    torso.add(cast(new THREE.Mesh(meshes.TORSO, bodyMat)));
    legs.forEach((leg) => {
      /* the file holds the front-left leg; the others are its mirror images */
      const flip = (mesh, x, y) => { mesh.scale.set(x, y, 1); return cast(mesh); };
      leg.haa.add(flip(new THREE.Mesh(meshes.HIP, jointMat), leg.end, leg.sideSign));
      leg.hfe.add(flip(new THREE.Mesh(meshes.THIGH, bodyMat), 1, leg.sideSign));
      leg.kfe.add(flip(new THREE.Mesh(meshes.SHANK, jointMat), 1, leg.sideSign));
      const sole = flip(new THREE.Mesh(meshes.FOOT, footMat), 1, leg.sideSign);
      leg.foot.add(sole);
      leg.soles = [sole];
    });
  };

  const basis = new THREE.Matrix4();
  const drawRobot = (pose) => {
    const { fwd, left, up, base } = pose;
    basis.set(fwd.x, left.x, up.x, 0, fwd.y, left.y, up.y, 0, fwd.z, left.z, up.z, 0, 0, 0, 0, 1);
    torso.quaternion.setFromRotationMatrix(basis);
    torso.position.set(base.x, base.y, base.z);
    pose.legs.forEach((solved, i) => {
      const leg = legs[i];
      leg.haa.rotation.x = solved.q[0];
      leg.hfe.rotation.y = solved.q[1];
      leg.kfe.rotation.y = solved.q[2];
      leg.soles.forEach((sole) => { sole.material = solved.down ? accentMat : footMat; });
    });
  };

  /* ---- scene content that changes every frame ---- */
  const dim = new THREE.Color();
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
      if (grown <= 0 || edge.cut) return;
      if (!edge.ok) {
        const a = fade * (edge.why === "gap" ? 0.5 : 0.8) * (1 - 0.55 * picked);
        if (a <= 0.01) return;
        arc(edge.from, edge.to, ease(grown), 1.3, tone.reject, (u) => a * (1 - 0.5 * u), 0.8);
        if (grown >= 1) cross(edge.to, 0.05, 1.6, tone.reject, a);
        return;
      }
      const a = fade * lerp(0.8, 0.32, picked);
      if (a > 0.01) {
        arc(edge.from, edge.to, ease(grown), 1.6, tone.branch, a);
        if (grown >= 1 && !edge.best) {
          dim.copy(tone.faint).lerp(tone.bg, 0.25 + 0.35 * picked);
          edge.to.feet.forEach((foot) => disc(foot, 0.024 * fade, dim));
        }
      }
    });

    /* the selected path lights up from the root outwards */
    const count = tree.best.length;
    let from = tree.root;
    tree.best.forEach((node, i) => {
      const lit = clamp(picked * count * 1.15 - i, 0, 1) * bestFade;
      if (lit > 0) {
        arc(from, node, dying ? 1 : ease(lit), 2.8, tone.accent, 0.95 * (dying ? lit : 1));
        if (lit > 0.6) {
          bar(node.feet[0], node.feet[1], 2, tone.accent, 0.9 * lit);
          node.feet.forEach((foot) => {
            disc(foot, 0.055 * lit, tone.accent);
            disc(foot, 0.031 * lit, tone.bg, 0.011);
          });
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
        if (used) disc(foot, 0.022, dim.copy(tone.faint).lerp(tone.bg, 0.45));
        else disc(foot, 0.05, tone.accent);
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

  /* ---- camera: from the robot's right, a little above and a little behind ---- */
  const VIEW = { elev: 17, swing: 10, far: 25, near: 15.5 };
  const KEEP = { top: 0.12, bottom: 0.82 };   // the robot stays between these heights of the band (0 = top); the edges beyond fade out
  const sight = new THREE.Vector3();   // degrees above level, degrees behind side-on, distance on narrow and wide screens
  const focus = { x: 0, y: 0, z: 0, ready: false };
  const target = new THREE.Vector3();
  const placeCamera = (sim, pose, dt) => {
    /* follow the height of the ground the robot is on, not its hops */
    const best = sim.tree.best;
    const here = sim.path[Math.max(0, sim.hindIndex - 1)].z * 0.5 + sim.path[sim.landIndex].z * 0.5;
    const ground = best.length ? lerp(here, best[best.length - 1].z, 0.4) : here;
    const k = focus.ready ? 1 - Math.exp(-dt / 0.5) : 1;
    focus.x = pose.base.x;
    focus.y += (pose.base.y * 0.5 - focus.y) * k;
    focus.z += (ground - focus.z) * k;
    focus.ready = true;
    const wide = clamp((camera.aspect - 1.3) / 1.7, 0, 1);
    const dist = lerp(VIEW.far, VIEW.near, wide);
    const elev = (VIEW.elev * Math.PI) / 180;
    const swing = (VIEW.swing * Math.PI) / 180;
    const aim = () => {
      target.set(focus.x + lerp(0.75, 1.55, wide), focus.z + 0.3, -focus.y);
      camera.position.set(
        target.x - Math.sin(swing) * Math.cos(elev) * dist,
        target.y + Math.sin(elev) * dist,
        target.z + Math.cos(swing) * Math.cos(elev) * dist
      );
      camera.lookAt(target);
      camera.updateMatrixWorld();
    };
    aim();
    /* whatever the ground does, the whole robot stays inside the part of the band that is not faded out */
    const span = (2 * dist * Math.tan((camera.fov * Math.PI) / 360)) / Math.cos(elev);   // height that fills the band
    const high = (p, lift) => (1 - sight.copy(V(p, lift)).project(camera).y) / 2;
    let top = high(pose.base, 0.16);
    let bottom = top;
    for (const leg of pose.legs) {
      const at = high(leg.foot, 0);
      top = Math.min(top, at);
      bottom = Math.max(bottom, at);
    }
    if (bottom > KEEP.bottom) focus.z -= (bottom - KEEP.bottom) * span;
    else if (top < KEEP.top) focus.z += (KEEP.top - top) * span;
    aim();
    if (scene.fog) { scene.fog.near = dist + 2.5; scene.fog.far = dist + 15; }
    sun.target.position.copy(target);
    sun.position.set(target.x - 5, target.y + 10, target.z + 3.6);
    uniforms.uFloor.value = focus.z - 1.75;
    uniforms.uBand.value = 1.25;
  };

  /* ---- frame ---- */
  const sim = createSim();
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

  const debug = new URLSearchParams(window.location.search).has("fh_debug");
  const probe = new THREE.Vector3();
  let worstFoot = 0;
  let slowest = 0;
  const framing = { top: 1, bottom: 0, frames: 0, robotOut: 0, pathOut: 0 };   // screen height of the robot and the next footholds, 0 = top

  const frame = (dt) => {
    const began = performance.now();
    const pose = sim.pose();
    placeCamera(sim, pose, dt);
    camera.updateMatrixWorld();
    discCount = 0;
    vertCount = 0;
    indexCount = 0;
    if (sim.version !== stoneVersion) buildStones(sim);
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
    if (debug) {
      /* drawn feet against the feet the simulation computed: catches sign and mirror mistakes */
      pose.legs.forEach((solved, i) => {
        legs[i].foot.getWorldPosition(probe);
        worstFoot = Math.max(worstFoot, probe.distanceTo(V(solved.foot)));
      });
      if (dt > 0) slowest = Math.max(slowest, performance.now() - began);
      /* where the robot and the next two selected footholds sit in the band, against the faded top 8 % and bottom 14 % */
      const high = (p, lift = 0) => (1 - probe.copy(V(p, lift)).project(camera).y) / 2;
      const robot = [...pose.legs.map((leg) => high(leg.foot)), high(pose.base, 0.14)];
      const ahead = sim.tree.best.slice(0, 2).map((node) => high(node));
      const outside = (list) => list.some((v) => v < 0.08 || v > 0.86);
      if (dt > 0) {
        framing.frames += 1;
        framing.top = Math.min(framing.top, ...robot);
        framing.bottom = Math.max(framing.bottom, ...robot);
        if (outside(robot)) framing.robotOut += 1;
        if (outside(ahead)) framing.pathOut += 1;
      }
      document.documentElement.dataset.fhDebug = `t=${sim.time.toFixed(3)} x=${pose.base.x.toFixed(3)} footErr=${worstFoot.toFixed(5)} frameMs=${slowest.toFixed(1)} robotBand=${framing.top.toFixed(2)}-${framing.bottom.toFixed(2)} robotOut=${(framing.robotOut / Math.max(1, framing.frames)).toFixed(3)} pathOut=${(framing.pathOut / Math.max(1, framing.frames)).toFixed(3)} stones=${sim.stones.length} stoneVerts=${stoneCount} ribbonVerts=${vertCount} discs=${discCount}`;
    }
  };

  const advance = (seconds) => {
    for (let left = seconds; left > 1e-6; left -= 1 / 120) sim.step(Math.min(1 / 120, left));
  };

  const still = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const frozen = new URLSearchParams(window.location.search).get("fh_t");
  const WARMUP = 2.4;   // start with the robot already out on the stones

  let raf = 0, last = 0, visible = true;
  const tick = (nowMs) => {
    raf = 0;
    const dt = clamp((nowMs - last) / 1000, 0, 0.05);
    last = nowMs;
    advance(dt);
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

  loadLinkMeshes().then((meshes) => {
    useMeshes(meshes);
    frame(0);
    document.documentElement.dataset.fhRobot = "mesh";
  }).catch(() => { document.documentElement.dataset.fhRobot = "simple"; });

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
