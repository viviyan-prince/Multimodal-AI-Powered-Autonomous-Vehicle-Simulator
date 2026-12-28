// Instanced fleet of GLB vehicle models (web/public/assets/vehicles/manifest.json) + the lofted auto-rickshaw.
// One InstancedMesh per model part; visible instances are packed at the front every frame (count = used),
// so hidden vehicles cost nothing on the GPU. Body paint is tinted per instance where the model allows it.
import * as THREE from "three";
import { bakeVehicle, type BakedVehicle, type BakedWheel } from "./assets";
import { autoRickshaw, riderParts } from "./procedural";

export interface ManifestEntry { id: string; type: string; file: string; dims: number[]; tint: boolean; rider: boolean; yaw: number;
  title: string; author: string; license: string; source: string }
export interface WheelInstGroup { wheel: BakedWheel; meshes: THREE.InstancedMesh[] }
export interface FleetModel { key: string; type: string; v: BakedVehicle; tint: boolean; meshes: THREE.InstancedMesh[]; wheelMeshes: WheelInstGroup[]; used: number }

const Y_AXIS = new THREE.Vector3(0, 1, 0);
const Z_AXIS = new THREE.Vector3(0, 0, 1);
const ONE = new THREE.Vector3(1, 1, 1);

export class GlbFleet {
  models: FleetModel[] = [];
  byType: Record<string, FleetModel[]> = {};
  meshes: THREE.InstancedMesh[] = [];
  private white = new THREE.Color(1, 1, 1);
  private wq = new THREE.Quaternion();
  private ws = new THREE.Quaternion();
  private wm = new THREE.Matrix4();

  static async load(parent: THREE.Object3D, capacity = 40): Promise<GlbFleet> {
    const f = new GlbFleet();
    const manifest: ManifestEntry[] = await (await fetch("/assets/vehicles/manifest.json")).json();
    const baked = await Promise.all(manifest.map(async (m) => {
      const v = await bakeVehicle(m.id, `/assets/vehicles/${m.file}`, m.dims[0], m.yaw, m.dims);
      if (m.rider) v.parts.push(...riderParts(-0.28 * (m.dims[0] / 2), m.dims[2] * 0.62, 0.55));
      return { m, v };
    }));
    for (const { m, v } of baked) f.add(parent, m.id, m.type, v, m.tint, capacity);
    f.add(parent, "auto_rickshaw_proc", "auto_rickshaw", autoRickshaw(), true, capacity);
    return f;
  }

  private add(parent: THREE.Object3D, key: string, type: string, v: BakedVehicle, tint: boolean, capacity: number) {
    const meshes: THREE.InstancedMesh[] = [];
    v.parts.forEach((p, i) => {
      const mat = p.material.clone();
      const isBody = tint && i === v.bodyIndex;
      if (isBody) mat.color.set(0xffffff);            // instance colour becomes the paint
      const im = new THREE.InstancedMesh(p.geometry, mat, capacity);
      im.name = `${key}:${i}`; im.userData = { key, type, body: isBody };
      im.castShadow = true; im.receiveShadow = true; im.frustumCulled = false; im.count = 0;
      for (let k = 0; k < capacity; k++) im.setColorAt(k, this.white);
      parent.add(im); meshes.push(im); this.meshes.push(im);
    });
    const wheelMeshes: WheelInstGroup[] = (v.wheels ?? []).map((w) => {
      const wms = w.parts.map((p, i) => {
        const im = new THREE.InstancedMesh(p.geometry, p.material, capacity);
        im.name = `${key}:w:${w.name}:${i}`; im.userData = { key, type, wheel: w.name, steerable: w.steerable };
        im.castShadow = true; im.receiveShadow = true; im.frustumCulled = false; im.count = 0;
        parent.add(im); this.meshes.push(im);
        return im;
      });
      return { wheel: w, meshes: wms };
    });
    const fm: FleetModel = { key, type, v, tint, meshes, wheelMeshes, used: 0 };
    this.models.push(fm); (this.byType[type] = this.byType[type] || []).push(fm);
  }

  begin() { for (const m of this.models) m.used = 0; }
  push(m: FleetModel, matrix: THREE.Matrix4, paint: THREE.Color | null, odo = 0, steer = 0): number {
    const i = m.used++;
    if (i >= m.meshes[0].instanceMatrix.count) return -1;
    for (const im of m.meshes) { im.setMatrixAt(i, matrix); im.setColorAt(i, im.userData.body && paint ? paint : this.white); }
    for (const wg of m.wheelMeshes) {
      const w = wg.wheel;
      this.wq.setFromAxisAngle(Y_AXIS, w.steerable ? steer : 0);
      this.ws.setFromAxisAngle(Z_AXIS, -odo / w.radius);
      this.wq.multiply(this.ws);
      this.wm.compose(w.center, this.wq, ONE);
      this.wm.premultiply(matrix);
      for (const im of wg.meshes) im.setMatrixAt(i, this.wm);
    }
    return i;
  }
  commit() {
    for (const m of this.models) {
      const cnt = Math.min(m.used, m.meshes[0].instanceMatrix.count);
      for (const im of m.meshes) {
        im.count = cnt; im.instanceMatrix.needsUpdate = true;
        if (im.instanceColor) im.instanceColor.needsUpdate = true;
      }
      for (const wg of m.wheelMeshes) for (const im of wg.meshes) {
        im.count = cnt; im.instanceMatrix.needsUpdate = true;
      }
    }
  }
}
