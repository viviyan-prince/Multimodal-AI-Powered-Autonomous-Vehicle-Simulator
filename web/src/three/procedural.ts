// Authored geometry used alongside the GLB fleet (project code, no third-party assets):
//  - Anatomically proportioned human motorcycle/scooter riders (male/female proportions, helmeted/unhelmeted
//    with tinted visor, varied clothing, bent arms gripping handlebars, feet planted on footrests).
//  - Optional pillion passenger seated cleanly behind the rider on the rear seat.
//  - Lofted Bajaj-style Indian auto-rickshaw with SEPARATE steerable front wheel & spinning rear wheels,
//    side mirrors, rear passengers variant, and driver gripping the handlebar.
//  - Note: Sketchfab CC-BY models are staged in web/public/assets/staging/ (see README.md); these authored
//    assets remain active only where external models are absent or legally blocked.
// Local axes: +x forward, +y up, +z right.
import * as THREE from "three";
import { Batch } from "./kit";
import type { BakedPart, BakedWheel, BakedVehicle } from "./assets";

export interface RiderSpec {
  seatX: number;
  seatY: number;
  reach?: number;
  handleY?: number;
  pegX?: number;
  pegY?: number;
  scooter?: boolean;
  helmet?: boolean;
  helmetColor?: number;
  cloth?: number;
  pants?: number;
  skin?: number;
  female?: boolean;
  pillion?: { cloth: number; pants: number; skin: number; helmet: boolean; female: boolean; helmetColor?: number };
}

const cap = (r: number, l: number) => new THREE.CapsuleGeometry(r, Math.max(0.02, l), 5, 10);

/** Helper to place a capsule limb connecting two exact 3D points (zero floating/disconnected joints!). */
function limb(b: Batch, key: string, color: number, p0: [number, number, number], p1: [number, number, number], radius: number) {
  const a = new THREE.Vector3(p0[0], p0[1], p0[2]);
  const c = new THREE.Vector3(p1[0], p1[1], p1[2]);
  const dir = c.clone().sub(a);
  const len = dir.length();
  const mid = a.clone().addScaledVector(dir, 0.5);
  const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
  const m = new THREE.Matrix4().compose(mid, q, new THREE.Vector3(1, 1, 1));
  b.addMatrix(key, cap(radius, Math.max(0.02, len - radius * 1.4)), color, m);
}

function addHuman(
  b: Batch,
  hip: [number, number, number],
  shoulderLean: number,
  handTargets: [[number, number, number], [number, number, number]],
  kneeZ: number,
  footTargets: [[number, number, number], [number, number, number]],
  opts: { cloth: number; pants: number; skin: number; helmet: boolean; helmetColor?: number; female?: boolean; scooter?: boolean },
) {
  const scale = opts.female ? 0.93 : 1.0;
  const shoulderW = opts.female ? 0.165 : 0.195;
  const hipW = opts.female ? 0.115 : 0.105;
  const torsoLen = 0.40 * scale;
  const sx = hip[0] + Math.sin(shoulderLean) * torsoLen;
  const sy = hip[1] + Math.cos(shoulderLean) * torsoLen;

  // Pelvis seated cleanly on the saddle cushion + tapered torso + neck
  b.add("t", cap(0.115 * scale, 0.08), opts.pants, hip[0], hip[1] + 0.04, hip[2], Math.PI / 2, 0, 0);
  limb(b, "t", opts.cloth, [hip[0], hip[1] + 0.07, hip[2]], [sx, sy, hip[2]], 0.125 * scale);
  // Subtle rounded shoulders
  b.add("t", cap(0.068 * scale, shoulderW * 1.75), opts.cloth, sx, sy - 0.02, hip[2], Math.PI / 2, 0, 0);
  // Neck + head
  const hx = sx + Math.sin(shoulderLean * 0.4) * 0.06;
  const hy = sy + 0.19 * scale;
  limb(b, "t", opts.skin, [sx, sy + 0.02, hip[2]], [hx, hy - 0.04, hip[2]], 0.048 * scale);
  b.add("t", new THREE.SphereGeometry(0.102 * scale, 12, 10), opts.skin, hx, hy, hip[2]);
  if (opts.helmet) {
    const hCol = opts.helmetColor ?? 0x1a1c20;
    b.add("t", new THREE.SphereGeometry(0.124 * scale, 14, 10, 0, Math.PI * 2, 0, 2.05), hCol, hx - 0.005, hy + 0.015, hip[2]);
    // Tinted visor facing +x
    b.add("t", new THREE.CylinderGeometry(0.126 * scale, 0.126 * scale, 0.068 * scale, 12, 1, true, -0.78, 1.56), 0x0d1218, hx + 0.005, hy + 0.012, hip[2], 0, Math.PI / 2, 0);
  } else {
    // Dark hair cap (+ bun/braid silhouette for female variation)
    b.add("t", new THREE.SphereGeometry(0.108 * scale, 12, 8, 0, Math.PI * 2, 0, 1.45), 0x181311, hx - 0.01, hy + 0.012, hip[2]);
    if (opts.female) b.add("t", new THREE.SphereGeometry(0.052, 8, 7), 0x181311, hx - 0.105, hy - 0.02, hip[2]);
  }

  // Arms: shoulder -> bent elbow -> hand target (grips handlebars or pillion grab/waist)
  for (let sideIdx = 0; sideIdx < 2; sideIdx++) {
    const sz = sideIdx === 0 ? shoulderW : -shoulderW;
    const sh: [number, number, number] = [sx, sy - 0.03, sz];
    const hd = handTargets[sideIdx];
    const elbow: [number, number, number] = [
      (sh[0] + hd[0]) * 0.52 - 0.03,
      (sh[1] + hd[1]) * 0.50 - 0.055,
      (sh[2] + hd[2]) * 0.52 + (sz > 0 ? 0.03 : -0.03),
    ];
    limb(b, "t", opts.cloth, sh, elbow, 0.046 * scale);
    limb(b, "t", opts.skin, elbow, hd, 0.038 * scale);
    b.add("t", new THREE.SphereGeometry(0.032 * scale, 7, 6), opts.skin, hd[0], hd[1], hd[2]);
  }

  // Legs: hip -> knee -> ankle -> shoe planted on footrest / scooter floorboard
  for (let sideIdx = 0; sideIdx < 2; sideIdx++) {
    const hz = sideIdx === 0 ? hipW : -hipW;
    const hp: [number, number, number] = [hip[0] + 0.03, hip[1] + 0.02, hz];
    const ft = footTargets[sideIdx];
    const knee: [number, number, number] = opts.scooter
      ? [hp[0] + 0.28, hp[1] + 0.03, hz > 0 ? kneeZ : -kneeZ]
      : [hp[0] + 0.27, hp[1] - 0.02, hz > 0 ? kneeZ : -kneeZ];
    limb(b, "t", opts.pants, hp, knee, 0.068 * scale);
    limb(b, "t", opts.pants, knee, ft, 0.054 * scale);
    b.add("t", new THREE.BoxGeometry(0.18 * scale, 0.065 * scale, 0.085 * scale), 0x1a1919, ft[0] + 0.05, ft[1] - 0.015, ft[2]);
  }
}

/** Seated rider (and optional pillion passenger) aligned tightly to bike seat, handlebars, and footrests. */
export function riderBatch(b: Batch, specOrX: RiderSpec | number, seatY = 0.72, reach = 0.52, helmet = true, cloth = 0x2f3a4c) {
  const s: RiderSpec = typeof specOrX === "number"
    ? { seatX: specOrX, seatY, reach, helmet, cloth, pants: 0x262930, skin: 0x8d5a3b }
    : specOrX;
  const r = s.reach ?? 0.50;
  const handY = s.handleY ?? s.seatY + (s.scooter ? 0.28 : 0.24);
  const pegX = s.pegX ?? s.seatX + (s.scooter ? 0.38 : 0.20);
  const pegY = s.pegY ?? s.seatY - 0.42;
  const barZ = s.scooter ? 0.24 : 0.28;
  addHuman(
    b,
    [s.seatX, s.seatY, 0],
    s.scooter ? 0.08 : 0.26,
    [[s.seatX + r, handY, barZ], [s.seatX + r, handY, -barZ]],
    s.scooter ? 0.14 : 0.18,
    [[pegX, pegY, s.scooter ? 0.13 : 0.19], [pegX, pegY, s.scooter ? -0.13 : -0.19]],
    {
      cloth: s.cloth ?? 0x2f3a4c,
      pants: s.pants ?? 0x252830,
      skin: s.skin ?? 0x8d5a3b,
      helmet: s.helmet ?? true,
      helmetColor: s.helmetColor,
      female: s.female,
      scooter: s.scooter,
    },
  );
  if (s.pillion) {
    const px = s.seatX - 0.38;
    const py = s.seatY + 0.035;
    addHuman(
      b,
      [px, py, 0],
      0.10,
      [[s.seatX + 0.02, s.seatY + 0.18, 0.16], [s.seatX + 0.02, s.seatY + 0.18, -0.16]],
      0.20,
      [[px + 0.16, pegY + 0.04, 0.22], [px + 0.16, pegY + 0.04, -0.22]],
      s.pillion,
    );
  }
}

export function riderParts(specOrX: RiderSpec | number, seatY = 0.72, reach = 0.52): BakedPart[] {
  const b = new Batch();
  riderBatch(b, specOrX, seatY, reach);
  const g = Batch.geo(b.b.t);
  return [{ geometry: g, material: new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.85 }), area: 0 }];
}

// ---------------- lofted auto-rickshaw ----------------
function superRing(cx: number, cy: number, w: number, h: number, n = 4, k = 28): number[][] {
  const pts: number[][] = [];
  for (let i = 0; i < k; i++) {
    const t = (i / k) * Math.PI * 2, c = Math.cos(t), s = Math.sin(t);
    pts.push([cx, cy + h * Math.sign(s) * Math.pow(Math.abs(s), 2 / n), w * Math.sign(c) * Math.pow(Math.abs(c), 2 / n)]);
  }
  return pts;
}
function loftRings(rings: number[][][]): THREE.BufferGeometry {
  const k = rings[0].length, pos: number[] = [], idx: number[] = [];
  rings.forEach((r) => r.forEach((p) => pos.push(p[0], p[1], p[2])));
  for (let j = 0; j < rings.length - 1; j++) for (let i = 0; i < k; i++) {
    const a = j * k + i, b = j * k + ((i + 1) % k), c = a + k, d = b + k;
    idx.push(a, c, b, b, c, d);
  }
  for (const [j, flip] of [[0, true], [rings.length - 1, false]] as [number, boolean][]) {
    const centre = pos.length / 3, r = rings[j];
    const m = r.reduce((s, p) => [s[0] + p[0] / k, s[1] + p[1] / k, s[2] + p[2] / k], [0, 0, 0]);
    pos.push(m[0], m[1], m[2]);
    for (let i = 0; i < k; i++) { const a = j * k + i, b = j * k + ((i + 1) % k); if (flip) idx.push(centre, a, b); else idx.push(centre, b, a); }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); g.computeVertexNormals();
  g.setAttribute("uv", new THREE.Float32BufferAttribute(new Float32Array((pos.length / 3) * 2), 2));
  return g;
}

/** Build an auto-rickshaw wheel centred at (0, 0, 0) for independent spinning & front-wheel steering. */
function buildAutoWheel(name: string, center: THREE.Vector3, wr: number, steerable: boolean): BakedWheel {
  const tireB = new Batch(), rimB = new Batch();
  tireB.add("t", new THREE.CylinderGeometry(wr, wr, 0.13, 22), 0x151618, 0, 0, 0, Math.PI / 2);
  rimB.add("c", new THREE.CylinderGeometry(wr * 0.56, wr * 0.56, 0.138, 12), 0xaeb4bc, 0, 0, 0, Math.PI / 2);
  // Subtle lug/spoke bar so wheel spin reads cleanly on video!
  rimB.add("c", new THREE.BoxGeometry(wr * 0.9, 0.035, 0.146), 0x62676f, 0, 0, 0);
  const parts: BakedPart[] = [
    { geometry: Batch.geo(tireB.b.t), material: new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.92 }), area: 0 },
    { geometry: Batch.geo(rimB.b.c), material: new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.32, metalness: 0.8 }), area: 0 },
  ];
  for (const p of parts) { p.geometry.computeBoundingBox(); p.geometry.computeBoundingSphere(); }
  return { name, parts, center, radius: wr, steerable };
}

/** Lofted Bajaj RE-style Indian auto-rickshaw with spinning/steering wheels, driver, mirrors & optional rear passengers. */
export function autoRickshaw(withPassengers = false): BakedVehicle {
  const L = 2.65, W = 1.3, wr = 0.215;
  const body = new Batch(), yellow = new Batch(), dark = new Batch(), chrome = new Batch(), glass = new Batch(), lamp = new Batch();
  // Tub
  const S: number[][] = [[-1.31, 0.62, 0.64, 0.32], [-1.25, 0.63, 0.66, 0.34], [-0.9, 0.63, 0.66, 0.33], [-0.2, 0.6, 0.64, 0.3],
    [0.35, 0.6, 0.6, 0.3], [0.75, 0.66, 0.5, 0.33], [1.05, 0.72, 0.36, 0.33], [1.22, 0.74, 0.25, 0.3], [1.3, 0.74, 0.12, 0.2]];
  body.add("p", loftRings(S.map(([x, y, w, h]) => superRing(x, y, w, h, 5))), 0xffffff);
  // Yellow upper cowl & canopy
  const C: number[][] = [[0.62, 1.05, 0.5, 0.12], [0.82, 1.1, 0.46, 0.14], [1.0, 1.02, 0.34, 0.12], [1.12, 0.95, 0.22, 0.08]];
  yellow.add("p", loftRings(C.map(([x, y, w, h]) => superRing(x, y, w, h, 4))), 0xf2c418);
  glass.add("g", new THREE.BoxGeometry(0.03, 0.42, 0.86), 0xffffff, 0.78, 1.38, 0, 0, 0, 0.18);
  for (const z of [0.45, -0.45]) {
    yellow.add("p", new THREE.BoxGeometry(0.06, 0.5, 0.05), 0xf2c418, 0.78, 1.37, z, 0, 0, 0.18);
    chrome.add("c", new THREE.CylinderGeometry(0.016, 0.016, 0.85, 8), 0x9aa0a8, -0.15, 1.2, z * 1.42);
    // Side wing mirrors
    dark.add("t", new THREE.BoxGeometry(0.03, 0.11, 0.07), 0x1e2024, 0.88, 1.26, z * 1.38);
    chrome.add("c", new THREE.CylinderGeometry(0.008, 0.008, 0.16, 6), 0x777d85, 0.84, 1.24, z * 1.18, Math.PI / 2, 0, 0);
  }
  const R: number[][] = [[-1.3, 1.66, 0.67, 0.07], [-1.0, 1.72, 0.68, 0.08], [-0.2, 1.76, 0.68, 0.08], [0.5, 1.74, 0.62, 0.08], [0.85, 1.66, 0.52, 0.06]];
  yellow.add("p", loftRings(R.map(([x, y, w, h]) => superRing(x, y, w, h, 6))), 0xf2c418);
  dark.add("t", new THREE.BoxGeometry(0.06, 0.95, 1.28), 0x15161a, -1.29, 1.16, 0);
  glass.add("g", new THREE.BoxGeometry(0.02, 0.22, 0.5), 0xffffff, -1.32, 1.35, 0);
  for (const z of [0.62, -0.62]) {
    dark.add("t", new THREE.BoxGeometry(0.06, 0.95, 0.05), 0x15161a, -1.18, 1.16, z);
    dark.add("t", new THREE.BoxGeometry(0.9, 0.04, 0.04), 0x15161a, -0.75, 1.55, z);
  }
  dark.add("t", new THREE.BoxGeometry(0.55, 0.16, 1.1), 0x3a2e28, -0.85, 0.98, 0);
  dark.add("t", new THREE.BoxGeometry(0.12, 0.45, 1.1), 0x3a2e28, -1.12, 1.2, 0);
  dark.add("t", new THREE.BoxGeometry(0.4, 0.12, 0.45), 0x2a2422, 0.25, 0.98, 0);
  chrome.add("c", new THREE.BoxGeometry(0.05, 0.05, 0.62), 0x202125, 0.62, 1.15, 0);
  // Lamps & commercial yellow plate
  lamp.add("l", new THREE.SphereGeometry(0.075, 12, 9), 0xfff3d6, 1.29, 0.88, 0);
  for (const z of [0.14, -0.14]) lamp.add("l", new THREE.BoxGeometry(0.03, 0.04, 0.06), 0xff9a1a, 1.24, 0.82, z);
  for (const z of [0.48, -0.48]) lamp.add("l", new THREE.BoxGeometry(0.04, 0.08, 0.1), 0xb01414, -1.33, 0.7, z);
  chrome.add("c", new THREE.BoxGeometry(0.02, 0.11, 0.38), 0xf2c418, -1.33, 0.5, 0);
  dark.add("t", new THREE.BoxGeometry(0.022, 0.05, 0.3), 0x15161a, -1.34, 0.5, 0);
  // Front mudguard + fork (wheels separated into BakedWheel[] for live spin + steer!)
  body.add("p", new THREE.CylinderGeometry(wr + 0.05, wr + 0.05, 0.16, 18, 1, true, -Math.PI / 2, Math.PI), 0xffffff, 1.02, wr, 0, Math.PI / 2, 0, 0);
  chrome.add("c", new THREE.BoxGeometry(0.04, 0.55, 0.04), 0x2a2c30, 1.05, 0.5, 0.08, 0, 0, -0.2);

  // Driver seated squarely with hands gripping the handlebar at (0.62, 1.15, ±0.24)
  const rb = new Batch();
  riderBatch(rb, {
    seatX: 0.24, seatY: 0.96, reach: 0.38, handleY: 1.15, pegX: 0.62, pegY: 0.50,
    scooter: true, helmet: false, cloth: withPassengers ? 0x6f7c6c : 0x5c6876, pants: 0x2c2926, skin: 0x8b5a3c,
  });
  if (withPassengers) {
    addHuman(rb, [-0.82, 0.96, -0.25], 0.04, [[-0.58, 1.05, -0.13], [-0.58, 1.05, -0.37]], 0.12, [[-0.45, 0.54, -0.14], [-0.45, 0.54, -0.36]],
      { cloth: 0x9b3e3c, pants: 0x2b2d34, skin: 0x986444, helmet: false, female: true, scooter: true });
    addHuman(rb, [-0.82, 0.96, 0.25], 0.06, [[-0.56, 1.04, 0.36], [-0.56, 1.04, 0.14]], 0.12, [[-0.46, 0.54, 0.35], [-0.46, 0.54, 0.15]],
      { cloth: 0xd9d2c0, pants: 0x353b42, skin: 0x835437, helmet: false, scooter: true });
  }

  const wheels: BakedWheel[] = [
    buildAutoWheel("auto_wheel_front", new THREE.Vector3(1.02, wr, 0), wr, true),
    buildAutoWheel("auto_wheel_rear_l", new THREE.Vector3(-0.78, wr, -0.56), wr, false),
    buildAutoWheel("auto_wheel_rear_r", new THREE.Vector3(-0.78, wr, 0.56), wr, false),
  ];

  const std = (opts: THREE.MeshStandardMaterialParameters) => new THREE.MeshStandardMaterial({ vertexColors: true, ...opts });
  const parts: BakedPart[] = [
    { geometry: Batch.geo(body.b.p), material: std({ roughness: 0.4, metalness: 0.2 }), area: 1 },
    { geometry: Batch.geo(yellow.b.p), material: std({ roughness: 0.45, metalness: 0.15 }), area: 0 },
    { geometry: Batch.geo(dark.b.t), material: std({ roughness: 0.8 }), area: 0 },
    { geometry: Batch.geo(chrome.b.c), material: std({ roughness: 0.3, metalness: 0.8 }), area: 0 },
    { geometry: Batch.geo(glass.b.g), material: new THREE.MeshStandardMaterial({ color: 0x23303a, roughness: 0.05, metalness: 0.5 }), area: 0 },
    { geometry: Batch.geo(lamp.b.l), material: std({ emissive: 0x222222, roughness: 0.3 }), area: 0 },
    { geometry: Batch.geo(rb.b.t), material: std({ roughness: 0.85 }), area: 0 },
  ];
  for (const p of parts) { p.geometry.computeBoundingBox(); p.geometry.computeBoundingSphere(); }
  return { id: withPassengers ? "auto_rickshaw_pass" : "auto_rickshaw_proc", parts, wheels, bodyIndex: 0, L, W, H: 1.8 };
}
