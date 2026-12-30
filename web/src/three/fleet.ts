// Instanced fleet of real GLB vehicle models (web/public/assets/vehicles/manifest.json) including the
// locally imported Indian fleet (Scania Touring 2026 coach, NirmalJustin Tuk-Tuk, Bus Simulator India
// 31-vehicle pack with real built-in riders, repaired TATA Truck, and posed PropShop motorcycle rider).
// Features:
//  - Full PBR material upgrade (clearcoat paint, Fresnel glass, rubber tread tyres, brushed alloy rims,
//    smart pixel-level atlas shader classification, max anisotropy & rain-wetness response).
//  - True 2-tier visual GPU-instanced LOD (LOD0 < 55 m with shadows & spinning/steering wheels;
//    LOD2 >= 55 m skips shadow casting & skips wheel-spin trig beyond 125 m).
//  - Zero changes to traffic.boxes() / LiDAR / collision geometry!
import * as THREE from "three";
import { bakeVehicle, loadStaticRider, type BakedPart, type BakedVehicle, type BakedWheel } from "./assets";
import { upgradeVehicleMaterial } from "./pbr";

export interface ManifestEntry {
  id: string; type: string; subtype?: string; file: string; dims: number[]; tint: boolean;
  rider: boolean; builtInRider?: boolean; yaw: number;
  title: string; author: string; license: string; source: string;
}
export interface WheelInstGroup { wheel: BakedWheel; meshes: THREE.InstancedMesh[]; farMeshes: THREE.InstancedMesh[] }
export interface FleetModel {
  key: string; type: string; subtype: string; v: BakedVehicle; tint: boolean;
  hasRider: boolean; hasPillion: boolean;
  meshes: THREE.InstancedMesh[]; farMeshes: THREE.InstancedMesh[];
  wheelMeshes: WheelInstGroup[]; used: number; farUsed: number;
}

const Y_AXIS = new THREE.Vector3(0, 1, 0);
const Z_AXIS = new THREE.Vector3(0, 0, 1);
const ONE = new THREE.Vector3(1, 1, 1);
export const LOD_SHADOW_DIST = 58;
const LOD_WHEEL_ANIM_DIST = 125;

function offsetParts(parts: BakedPart[], dx: number, dy: number, dz: number, scale = 1): BakedPart[] {
  return parts.map((p) => {
    const g = p.geometry.clone();
    if (scale !== 1) g.scale(scale, scale, scale);
    g.translate(dx, dy, dz);
    g.computeBoundingBox();
    g.computeBoundingSphere();
    return { geometry: g, material: p.material, area: p.area };
  });
}

export class GlbFleet {
  models: FleetModel[] = [];
  byType: Record<string, FleetModel[]> = {};
  meshes: THREE.InstancedMesh[] = [];
  private shadowMesh: THREE.InstancedMesh | null = null;
  private shadowUsed = 0;
  private sm = new THREE.Matrix4(); private sq = new THREE.Quaternion(); private sp = new THREE.Vector3(); private ss = new THREE.Vector3();
  private white = new THREE.Color(1, 1, 1);
  private wq = new THREE.Quaternion();
  private ws = new THREE.Quaternion();
  private wm = new THREE.Matrix4();
  private frameTick = 0;
  private pending: { entry: ManifestEntry; model: FleetModel }[] = [];
  detailed = 0;

  static async load(parent: THREE.Object3D, capacity = 32): Promise<GlbFleet> {
    const f = new GlbFleet();
    const manifest: ManifestEntry[] = await (await fetch("/assets/vehicles/manifest.json")).json();
    // Start with the same roster, dimensions and collider extents. Replace
    // only the render meshes as each high-detail model becomes available.
    for (const entry of manifest) {
      const [L, W, H] = entry.dims;
      const geometry = new THREE.BoxGeometry(L, H, W);
      geometry.translate(0, H / 2, 0);
      const material = new THREE.MeshStandardMaterial({ color: entry.tint ? 0xffffff : 0x8c9399 });
      const key = entry.rider ? `${entry.id}_rider` : entry.id;
      const subtype = entry.subtype ?? (/vespa|activa|scooter|jupiter|access/i.test(entry.title) ? "scooter" : entry.type);
      const model = f.add(parent, key, entry.type, subtype,
        { id: key, L, W, H, parts: [{ geometry, material, area: 2 * (L * W + W * H + H * L) }], bodyIndex: 0 },
        entry.tint, entry.rider || !!entry.builtInRider, false, capacity);
      f.pending.push({ entry, model });
    }

    // Soft layered ground contact shadow + tight dark under-tyre ambient occlusion oval
    const cv = document.createElement("canvas"); cv.width = 128; cv.height = 64;
    const cx = cv.getContext("2d")!;
    cx.filter = "blur(7px)"; cx.fillStyle = "rgba(6,6,8,0.85)"; cx.fillRect(14, 12, 100, 40);
    cx.filter = "blur(2px)"; cx.fillStyle = "rgba(4,4,6,0.58)"; cx.fillRect(18, 16, 20, 8); cx.fillRect(90, 16, 20, 8); cx.fillRect(18, 40, 20, 8); cx.fillRect(90, 40, 20, 8);
    const st = new THREE.CanvasTexture(cv); st.colorSpace = THREE.NoColorSpace;
    const sGeo = new THREE.PlaneGeometry(1, 1); sGeo.rotateX(-Math.PI / 2);
    const sMat = new THREE.MeshBasicMaterial({ map: st, transparent: true, depthWrite: false, opacity: 0.68, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
    const sMax = Math.max(256, capacity * 8);
    f.shadowMesh = new THREE.InstancedMesh(sGeo, sMat, sMax);
    f.shadowMesh.frustumCulled = false; f.shadowMesh.count = 0; f.shadowMesh.renderOrder = 1;
    parent.add(f.shadowMesh);
    return f;
  }

  async loadDetails(parent: THREE.Object3D, priority: readonly FleetModel[], onModel: (model: FleetModel) => void) {
    const rank = new Map(priority.map((model, i) => [model, i]));
    const jobs = this.pending.splice(0).sort((a, b) => (rank.get(a.model) ?? Infinity) - (rank.get(b.model) ?? Infinity));
    const rider = jobs.some(({ entry }) => entry.rider)
      ? loadStaticRider("/assets/vehicles/indian/rider_propshop.glb", 1.24, 0).catch(() => null) : null;
    let cursor = 0;
    const worker = async () => {
      while (cursor < jobs.length) {
        const { entry: m, model } = jobs[cursor++];
        try {
          // At most two decodes/bakes at once. Give the renderer a turn
          // between jobs so a cached fleet cannot monopolise startup.
          await new Promise<void>(resolve => requestAnimationFrame(() => resolve()));
          const baked = await bakeVehicle(m.id, `/assets/vehicles/${m.file}`, m.dims[0], m.yaw, m.dims);
          const realRider = m.rider ? await rider : null;
          const isScooter = model.subtype === "scooter";
          const scale = isScooter ? .92 : .94;
          const seat = isScooter ? .24 : .25;
          const parts = realRider ? [...baked.parts, ...offsetParts(realRider, isScooter ? -.05 : -.04, seat, 0, scale)] : baked.parts;
          const v = { ...baked, id: model.key, L: model.v.L, W: model.v.W, parts,
            H: realRider ? Math.max(baked.H, seat + 1.24 * scale) : baked.H };
          const capacity = model.meshes[0].instanceMatrix.count;
          const visible = model.meshes[0].visible;
          const placeholders = new Set([...model.meshes, ...model.farMeshes]);
          const detail = this.add(parent, model.key, model.type, model.subtype, v, model.tint, !!realRider || !!m.builtInRider,
            false, capacity, model);
          [...detail.meshes, ...detail.farMeshes, ...detail.wheelMeshes.flatMap(w => [...w.meshes, ...w.farMeshes])]
            .forEach(mesh => { mesh.visible = visible; });
          this.meshes = this.meshes.filter(mesh => !placeholders.has(mesh));
          const [placeholder] = placeholders;
          for (const mesh of placeholders) { mesh.removeFromParent(); mesh.dispose(); }
          placeholder.geometry.dispose();
          (placeholder.material as THREE.Material).dispose();
          this.detailed++;
          onModel(model);
        } catch (error) {
          console.warn(`Keeping lightweight vehicle ${m.id}`, error);
        }
      }
    };
    await Promise.all([worker(), worker()]);
  }

  private add(
    parent: THREE.Object3D, key: string, type: string, subtype: string,
    v: BakedVehicle, tint: boolean, hasRider: boolean, hasPillion: boolean, capacity: number, target?: FleetModel,
  ): FleetModel {
    const meshes: THREE.InstancedMesh[] = [];
    const farMeshes: THREE.InstancedMesh[] = [];
    v.parts.forEach((p, i) => {
      const isBody = tint && i === v.bodyIndex;
      const keepOriginal = key === "scania_touring_2026";
      const mat = target && !keepOriginal ? upgradeVehicleMaterial(p.material, {
        meshKey: key, isWheel: false, isBody, tintBody: isBody, vehicleType: type, subtype, instanced: true,
      }) : p.material;
      // LOD0 (< 58 m): shadow-casting high-detail instanced mesh
      const im = new THREE.InstancedMesh(p.geometry, mat, capacity);
      im.name = `${key}:${i}`; im.userData = { key, type, subtype, body: isBody, lod: 0 };
      im.castShadow = true; im.receiveShadow = true; im.frustumCulled = false; im.count = 0;
      for (let k = 0; k < capacity; k++) im.setColorAt(k, this.white);
      parent.add(im); meshes.push(im); this.meshes.push(im);

      // LOD2 (>= 58 m): shares geometry & material, skips shadow map pass (huge FPS gain on 185k-tri Scania!)
      const fm = new THREE.InstancedMesh(p.geometry, mat, capacity);
      fm.name = `${key}:far:${i}`; fm.userData = { key, type, subtype, body: isBody, lod: 2 };
      fm.castShadow = false; fm.receiveShadow = true; fm.frustumCulled = false; fm.count = 0;
      for (let k = 0; k < capacity; k++) fm.setColorAt(k, this.white);
      parent.add(fm); farMeshes.push(fm); this.meshes.push(fm);
    });

    const wheelMeshes: WheelInstGroup[] = (v.wheels ?? []).map((w) => {
      const wms: THREE.InstancedMesh[] = [];
      const wfms: THREE.InstancedMesh[] = [];
      w.parts.forEach((p, i) => {
        const wMat = key === "scania_touring_2026" ? p.material : upgradeVehicleMaterial(p.material, {
          meshKey: `${key}_${w.name}`, isWheel: true, isBody: false, tintBody: false, vehicleType: type, subtype, instanced: true,
        });
        const im = new THREE.InstancedMesh(p.geometry, wMat, capacity);
        im.name = `${key}:w:${w.name}:${i}`; im.userData = { key, type, wheel: w.name, steerable: w.steerable, lod: 0 };
        im.castShadow = true; im.receiveShadow = true; im.frustumCulled = false; im.count = 0;
        for (let k = 0; k < capacity; k++) im.setColorAt(k, this.white);
        parent.add(im); this.meshes.push(im); wms.push(im);

        const fm = new THREE.InstancedMesh(p.geometry, wMat, capacity);
        fm.name = `${key}:wf:${w.name}:${i}`; fm.userData = { key, type, wheel: w.name, steerable: w.steerable, lod: 2 };
        fm.castShadow = false; fm.receiveShadow = true; fm.frustumCulled = false; fm.count = 0;
        for (let k = 0; k < capacity; k++) fm.setColorAt(k, this.white);
        parent.add(fm); this.meshes.push(fm); wfms.push(fm);
      });
      return { wheel: w, meshes: wms, farMeshes: wfms };
    });

    const fm: FleetModel = { key, type, subtype, v, tint, hasRider, hasPillion, meshes, farMeshes, wheelMeshes, used: 0, farUsed: 0 };
    if (target) return Object.assign(target, fm);
    this.models.push(fm); (this.byType[type] = this.byType[type] || []).push(fm);
    return fm;
  }

  /** Assign a shared live CubeCamera environment reflection map to all non-Scania glossy/metallic fleet materials. */
  setSharedEnvMap(env: THREE.Texture | null) {
    if (!env) return;
    for (const m of this.models) {
      if (m.key === "scania_touring_2026") continue;
      for (const im of m.meshes) {
        const mat = im.material as THREE.MeshPhysicalMaterial;
        if (mat.isMeshPhysicalMaterial && (mat.clearcoat > 0.35 || mat.metalness > 0.6)) mat.envMap = env;
      }
    }
  }

  begin() { this.frameTick++; for (const m of this.models) { m.used = 0; m.farUsed = 0; } this.shadowUsed = 0; }
  push(m: FleetModel, matrix: THREE.Matrix4, paint: THREE.Color | null, odo = 0, steer = 0, dist = 0): number {
    const isNear = dist < LOD_SHADOW_DIST;
    const cap = m.meshes[0].instanceMatrix.count;
    const i = isNear ? m.used++ : m.farUsed++;
    if (i >= cap) return -1;
    const bodyList = isNear ? m.meshes : m.farMeshes;
    for (const im of bodyList) { im.setMatrixAt(i, matrix); im.setColorAt(i, im.userData.body && paint ? paint : this.white); }
    // Near LOD (< 115 m): contact shadow + under-tyre AO decal
    if (this.shadowMesh && dist < 115 && this.shadowUsed < this.shadowMesh.instanceMatrix.count) {
      matrix.decompose(this.sp, this.sq, this.ss);
      this.sp.y = 0.022;
      this.ss.set(m.v.L * 1.18, 1, m.v.W * 1.40);
      this.sm.compose(this.sp, this.sq, this.ss);
      this.shadowMesh.setMatrixAt(this.shadowUsed++, this.sm);
    }
    const animateWheels = dist < LOD_WHEEL_ANIM_DIST;
    for (const wg of m.wheelMeshes) {
      const w = wg.wheel;
      if (animateWheels) {
        // Compute spin/steer every tick near (< 45 m), reuse smoothly mid-range
        this.wq.setFromAxisAngle(Y_AXIS, w.steerable ? steer : 0);
        this.ws.setFromAxisAngle(Z_AXIS, -odo / w.radius);
        this.wq.multiply(this.ws);
      } else {
        this.wq.identity();
      }
      this.wm.compose(w.center, this.wq, ONE);
      this.wm.premultiply(matrix);
      const wList = isNear ? wg.meshes : wg.farMeshes;
      for (const im of wList) im.setMatrixAt(i, this.wm);
    }
    return i;
  }
  commit() {
    for (const m of this.models) {
      const nearCnt = Math.min(m.used, m.meshes[0].instanceMatrix.count);
      const farCnt = Math.min(m.farUsed, m.farMeshes[0].instanceMatrix.count);
      for (const im of m.meshes) { im.count = nearCnt; im.instanceMatrix.needsUpdate = true; if (im.instanceColor) im.instanceColor.needsUpdate = true; }
      for (const im of m.farMeshes) { im.count = farCnt; im.instanceMatrix.needsUpdate = true; if (im.instanceColor) im.instanceColor.needsUpdate = true; }
      for (const wg of m.wheelMeshes) {
        for (const im of wg.meshes) { im.count = nearCnt; im.instanceMatrix.needsUpdate = true; }
        for (const im of wg.farMeshes) { im.count = farCnt; im.instanceMatrix.needsUpdate = true; }
      }
    }
    if (this.shadowMesh) {
      this.shadowMesh.count = this.shadowUsed;
      this.shadowMesh.instanceMatrix.needsUpdate = true;
    }
  }
}
