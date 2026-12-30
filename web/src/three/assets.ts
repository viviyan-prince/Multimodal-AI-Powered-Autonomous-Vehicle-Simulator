// GLB vehicle assets: load, normalise (forward = +x, wheels on y = 0, real-world length) and bake into a few
// merged geometries (one per material) ready for instancing. The body-paint part is detected so traffic can
// be tinted per instance without tinting glass, tyres or lights. Separately named wheel nodes are kept as
// independent wheel groups (centred on each wheel's axle) so traffic wheels spin and front wheels steer.
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { mergeGeometries } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import { applyAnisotropy } from "./pbr";

export interface BakedPart { geometry: THREE.BufferGeometry; material: THREE.MeshStandardMaterial; area: number }
export interface BakedWheel {
  name: string;
  parts: BakedPart[];
  center: THREE.Vector3;
  radius: number;
  steerable: boolean;
}
export interface BakedVehicle { id: string; parts: BakedPart[]; wheels?: BakedWheel[]; bodyIndex: number; L: number; W: number; H: number }

const loader = new GLTFLoader();

function isWheelNodeName(name: string): boolean {
  const n = name.toLowerCase();
  if (!n || n.includes("spare") || n.includes("_body_")) return false;
  return /wheel|tire|tyre/.test(n);
}

function findWheelAncestor(obj: THREE.Object3D, root: THREE.Object3D): string | null {
  let cur: THREE.Object3D | null = obj;
  while (cur && cur !== root) {
    if (isWheelNodeName(cur.name)) return cur.name;
    cur = cur.parent;
  }
  return null;
}

function triArea(g: THREE.BufferGeometry) {
  const p = g.attributes.position, idx = g.index; let a = 0;
  const A = new THREE.Vector3(), B = new THREE.Vector3(), C = new THREE.Vector3();
  const n = idx ? idx.count : p.count;
  for (let i = 0; i < n; i += 3) {
    const i0 = idx ? idx.getX(i) : i, i1 = idx ? idx.getX(i + 1) : i + 1, i2 = idx ? idx.getX(i + 2) : i + 2;
    A.fromBufferAttribute(p as THREE.BufferAttribute, i0); B.fromBufferAttribute(p as THREE.BufferAttribute, i1); C.fromBufferAttribute(p as THREE.BufferAttribute, i2);
    a += B.sub(A).cross(C.sub(A)).length() / 2;
  }
  return a;
}

function toStandard(m: THREE.Material): THREE.MeshStandardMaterial {
  const s = (m as THREE.MeshStandardMaterial).isMeshStandardMaterial ? (m as THREE.MeshStandardMaterial).clone()
    : new THREE.MeshStandardMaterial({ color: (m as THREE.MeshBasicMaterial).color ?? 0xffffff, map: (m as THREE.MeshBasicMaterial).map ?? null });
  if (s.transparent || s.opacity < 0.98) {
    s.transparent = true;
    s.depthWrite = false;
  }
  s.side = THREE.FrontSide;
  applyAnisotropy(s);
  return s;
}

/** Load and bake a static rider GLB (oriented facing +x, centred horizontally, bottom at y = 0). */
export async function loadStaticRider(url: string, targetHeight = 1.24, yawDeg = 0): Promise<BakedPart[]> {
  const g = await loader.loadAsync(url);
  const root = g.scene; root.updateMatrixWorld(true);
  const groups = new Map<string, { mat: THREE.Material; geos: THREE.BufferGeometry[] }>();
  root.traverse((o) => {
    const me = o as THREE.Mesh; if (!me.isMesh) return;
    const mats = Array.isArray(me.material) ? me.material : [me.material];
    const base = me.geometry.index ? me.geometry.toNonIndexed() : me.geometry.clone();
    base.applyMatrix4(me.matrixWorld);
    mats.forEach((m, i) => {
      if (i > 0) return;
      const key = m.uuid; if (!groups.has(key)) groups.set(key, { mat: m, geos: [] });
      groups.get(key)!.geos.push(base);
    });
  });
  const parts = mergeGroups(groups);
  const bb = new THREE.Box3();
  for (const p of parts) { p.geometry.computeBoundingBox(); bb.union(p.geometry.boundingBox!); }
  const sz = bb.getSize(new THREE.Vector3()), c = bb.getCenter(new THREE.Vector3());
  const sc = targetHeight / Math.max(0.01, sz.y);
  const xf = new THREE.Matrix4()
    .makeScale(sc, sc, sc)
    .multiply(new THREE.Matrix4().makeRotationY(Math.PI / 2 + THREE.MathUtils.degToRad(yawDeg)))
    .multiply(new THREE.Matrix4().makeTranslation(-c.x, -bb.min.y, -c.z));
  for (const p of parts) { p.geometry.applyMatrix4(xf); p.geometry.computeBoundingBox(); p.geometry.computeBoundingSphere(); p.area = triArea(p.geometry); }
  return parts;
}

function mergeGroups(groups: Map<string, { mat: THREE.Material; geos: THREE.BufferGeometry[] }>): BakedPart[] {
  const out: BakedPart[] = [];
  for (const { mat, geos } of groups.values()) {
    const keep = ["position", "normal", "uv", "color"].filter((k) => geos.every((g) => g.attributes[k]));
    for (const g0 of geos) {
      for (const k of Object.keys(g0.attributes)) if (!keep.includes(k)) g0.deleteAttribute(k);
      if (!g0.attributes.normal) g0.computeVertexNormals();
    }
    const merged = mergeGeometries(geos, false); if (!merged) continue;
    const material = toStandard(mat); material.vertexColors = !!merged.attributes.color;
    out.push({ geometry: merged, material, area: 0 });
  }
  return out;
}

/** yawDeg rotates the normalised model (use 180 when the model's front ended up at -x). */
export async function bakeVehicle(id: string, url: string, targetLength: number, yawDeg = 0, dims?: number[]): Promise<BakedVehicle> {
  const g = await loader.loadAsync(url);
  const root = g.scene; root.updateMatrixWorld(true);
  const bodyGroups = new Map<string, { mat: THREE.Material; geos: THREE.BufferGeometry[] }>();
  const wheelGroups = new Map<string, Map<string, { mat: THREE.Material; geos: THREE.BufferGeometry[] }>>();
  root.traverse((o) => {
    const me = o as THREE.Mesh; if (!me.isMesh) return;
    const wheelName = findWheelAncestor(me, root);
    const target = wheelName
      ? (wheelGroups.get(wheelName) ?? (() => { const m = new Map(); wheelGroups.set(wheelName, m); return m; })())
      : bodyGroups;
    const mats = Array.isArray(me.material) ? me.material : [me.material];
    const base = me.geometry.index ? me.geometry.toNonIndexed() : me.geometry.clone();
    base.applyMatrix4(me.matrixWorld);
    const geosByMat: THREE.BufferGeometry[] = [];
    if (mats.length > 1 && me.geometry.groups.length) {
      for (const gr of me.geometry.groups) {
        const sub = new THREE.BufferGeometry();
        for (const k of Object.keys(base.attributes)) {
          const a = base.attributes[k] as THREE.BufferAttribute;
          sub.setAttribute(k, new THREE.BufferAttribute(a.array.slice(gr.start * a.itemSize, (gr.start + gr.count) * a.itemSize), a.itemSize, a.normalized));
        }
        geosByMat[gr.materialIndex ?? 0] = sub;
      }
    } else geosByMat[0] = base;
    mats.forEach((m, i) => {
      const geo = geosByMat[i]; if (!geo) return;
      const key = m.uuid; if (!target.has(key)) target.set(key, { mat: m, geos: [] });
      target.get(key)!.geos.push(geo);
    });
  });

  const parts = mergeGroups(bodyGroups);
  const rawWheels = [...wheelGroups.entries()].map(([name, grp]) => ({ name, parts: mergeGroups(grp) })).filter((w) => w.parts.length > 0);

  // Normalise using the combined body + wheels bounding box so alignment and y = 0 grounding stay exact
  const bb = new THREE.Box3();
  for (const p of parts) { p.geometry.computeBoundingBox(); bb.union(p.geometry.boundingBox!); }
  for (const w of rawWheels) for (const p of w.parts) { p.geometry.computeBoundingBox(); bb.union(p.geometry.boundingBox!); }
  const size = bb.getSize(new THREE.Vector3()), c = bb.getCenter(new THREE.Vector3());
  const m = new THREE.Matrix4().makeTranslation(-c.x, -bb.min.y, -c.z);
  const rot = new THREE.Matrix4().makeRotationY((size.z > size.x ? Math.PI / 2 : 0) + THREE.MathUtils.degToRad(yawDeg));
  const s = targetLength / Math.max(size.x, size.z);
  const lx = Math.max(size.x, size.z), lz = Math.min(size.x, size.z);
  const sc = dims ? new THREE.Vector3(dims[0] / lx, dims[2] / size.y, dims[1] / lz) : new THREE.Vector3(s, s, s);
  const xf = new THREE.Matrix4().makeScale(sc.x, sc.y, sc.z).multiply(rot).multiply(m);

  const bb2 = new THREE.Box3();
  for (const p of parts) { p.geometry.applyMatrix4(xf); p.geometry.computeBoundingBox(); p.geometry.computeBoundingSphere(); p.area = triArea(p.geometry); bb2.union(p.geometry.boundingBox!); }
  for (const w of rawWheels) for (const p of w.parts) { p.geometry.applyMatrix4(xf); p.geometry.computeBoundingBox(); bb2.union(p.geometry.boundingBox!); }
  const d = bb2.getSize(new THREE.Vector3());

  // Centre each wheel at its own axle origin so spin & steer rotate cleanly about the wheel hub
  const wheels: BakedWheel[] = rawWheels.map((w) => {
    const wb = new THREE.Box3();
    for (const p of w.parts) wb.union(p.geometry.boundingBox!);
    const center = wb.getCenter(new THREE.Vector3());
    const ws = wb.getSize(new THREE.Vector3());
    const radius = Math.max(0.12, ws.y / 2);
    // Steer only front single wheels (not merged left+right axle pairs)
    const steerable = center.x > 0 && ws.z < d.z * 0.55;
    for (const p of w.parts) {
      p.geometry.translate(-center.x, -center.y, -center.z);
      p.geometry.computeBoundingBox();
      p.geometry.computeBoundingSphere();
      p.area = triArea(p.geometry);
    }
    return { name: w.name, parts: w.parts, center, radius, steerable };
  });

  // body paint = largest-area opaque body material that is not near-black / glass-like
  let bodyIndex = -1, best = 0;
  parts.forEach((p, i) => {
    const col = p.material.color, lum = 0.2126 * col.r + 0.7152 * col.g + 0.0722 * col.b;
    if (p.material.transparent || p.material.map || lum < 0.03) return;
    if (p.area > best) { best = p.area; bodyIndex = i; }
  });
  return { id, parts, wheels, bodyIndex, L: d.x, W: d.z, H: d.y };
}

/** a plain (non-instanced) group of a baked vehicle, for the asset lab */
export function vehicleGroup(v: BakedVehicle, paint?: THREE.Color): THREE.Group {
  const g = new THREE.Group();
  v.parts.forEach((p, i) => {
    const mat = i === v.bodyIndex && paint ? p.material.clone() : p.material;
    if (i === v.bodyIndex && paint) (mat as THREE.MeshStandardMaterial).color.copy(paint);
    const me = new THREE.Mesh(p.geometry, mat); me.castShadow = true; me.receiveShadow = true; g.add(me);
  });
  for (const w of v.wheels ?? []) {
    const wg = new THREE.Group(); wg.position.copy(w.center);
    for (const p of w.parts) {
      const me = new THREE.Mesh(p.geometry, p.material); me.castShadow = true; me.receiveShadow = true; wg.add(me);
    }
    g.add(wg);
  }
  return g;
}
