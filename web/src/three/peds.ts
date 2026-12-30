// Pedestrian traffic: animated CC0 characters (Quaternius, web/public/assets/pedestrians, see LICENSES.md) walking
// the footpaths of the 3 x 3 junction grid and crossing on the zebra crossings only at the start of the red phase
// of the road they cross (they finish before it turns green). Scenario pedestrians (tests) step into the road.
// Pedestrians are physical: LiDAR targets, collision boxes for the player, and obstacles NPC traffic yields to.
// Nothing here is sent to the AI stack: the autopilot must see them with the camera and LiDAR.
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import * as SkeletonUtils from "three/examples/jsm/utils/SkeletonUtils.js";
import { ROADS, KERB_H, CYCLE } from "./street";
import { rnd } from "./kit";

const NODE = 10.0;                     // corner node offset from the junction centre (on the footpath, inside the zebra band)
interface PedModel { scene: THREE.Object3D; walk: THREE.AnimationClip; idle: THREE.AnimationClip; scale: number; file: string }
interface Node { key: string; ix: number; iz: number; sx: number; sz: number; x: number; z: number; edges: Edge[] }
interface Edge { to: Node; cross: null | { i: number; j: number; axis: 0 | 1 } }
export interface ScriptedWalk { x0: number; z0: number; dx: number; dz: number; dist: number; speed: number; trigger: (ego: { x: number; z: number }) => boolean; started: boolean; done: number }
export interface Ped {
  id: number; model: PedModel; obj: THREE.Object3D; mixer: THREE.AnimationMixer; walk: THREE.AnimationAction; idle: THREE.AnimationAction;
  from: Node | null; to: Node | null; prev: Node | null; edge: Edge | null; d: number; len: number; speed: number; lat: number;
  x: number; z: number; h: number; moving: boolean; visible: boolean; active: boolean; script?: ScriptedWalk;
  prevX: number; prevZ: number; prevDispH: number; dispH: number; curSpeed: number; curY: number;
}
function lerpAng(a: number, b: number, t: number): number {
  let d = b - a;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return a + d * t;
}

/** seconds since the vehicles on `axis` at junction (i, j) turned red (null if not red); mirrors street.signalState */
function redElapsed(i: number, j: number, axis: 0 | 1, t: number): number | null {
  const p = (t + i * 7.3 + j * 4.1) % CYCLE, q = axis ? (p + CYCLE / 2) % CYCLE : p;
  return q >= 14 ? q - 14 : null;
}

export class Pedestrians {
  peds: Ped[] = [];
  nodes: Node[] = [];
  models: PedModel[] = [];
  group = new THREE.Group();
  private matCache = new Map<string, THREE.MeshStandardMaterial>();
  private shadowGeo: THREE.PlaneGeometry | null = null;
  private shadowMat: THREE.MeshBasicMaterial | null = null;

  static async loadModels(count: number): Promise<PedModel[]> {
    if (count <= 0) return [];
    const manifest: { file: string }[] = await (await fetch("/assets/pedestrians/manifest.json")).json();
    const loader = new GLTFLoader();
    const results = await Promise.allSettled(manifest.map(async (m): Promise<PedModel | null> => {
      const g = await loader.loadAsync(`/assets/pedestrians/${m.file}`);
      const walk = g.animations.find((a) => /(^|\|)(Female_|Man_)?Walk$/.test(a.name));
      const idle = g.animations.find((a) => /(^|\|)(Female_|Man_)?(Idle|Idle_Neutral|Standing)$/.test(a.name));
      if (!walk || !idle) return null;
      const box = new THREE.Box3().setFromObject(g.scene), h = box.max.y - box.min.y;
      return { scene: g.scene, walk, idle, scale: 1 / Math.max(h, 1e-3), file: m.file };
    }));
    return results.flatMap(result => result.status === "fulfilled" && result.value ? [result.value] : []);
  }

  static create(parent: THREE.Object3D, count: number, models: PedModel[]): Pedestrians {
    const p = new Pedestrians();
    p.models = models;
    if (models.length) {
      p.buildGraph();
      for (let k = 0; k < count; k++) p.spawn(k);
    }
    parent.add(p.group);
    return p;
  }

  private buildGraph() {
    const key = (ix: number, iz: number, sx: number, sz: number) => `${ix},${iz},${sx},${sz}`;
    const map = new Map<string, Node>();
    for (let ix = 0; ix < ROADS.length; ix++) for (let iz = 0; iz < ROADS.length; iz++) for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
      const n: Node = { key: key(ix, iz, sx, sz), ix, iz, sx, sz, x: ROADS[ix] + sx * NODE, z: ROADS[iz] + sz * NODE, edges: [] };
      map.set(n.key, n); this.nodes.push(n);
    }
    for (const n of this.nodes) {
      const add = (k: string, cross: Edge["cross"]) => { const to = map.get(k); if (to) n.edges.push({ to, cross }); };
      add(key(n.ix + n.sx, n.iz, -n.sx, n.sz), null);                       // footpath along the E-W road
      add(key(n.ix, n.iz + n.sz, n.sx, -n.sz), null);                       // footpath along the N-S road
      add(key(n.ix, n.iz, n.sx, -n.sz), { i: n.ix, j: n.iz, axis: 0 });     // zebra across the E-W road
      add(key(n.ix, n.iz, -n.sx, n.sz), { i: n.ix, j: n.iz, axis: 1 });     // zebra across the N-S road
    }
  }

  private spawn(id: number) {
    const model = this.models[id % this.models.length];
    const obj = SkeletonUtils.clone(model.scene);
    const s = model.scale * (1.58 + rnd() * 0.27);
    obj.scale.setScalar(s);
    // frustum culling with a generous bind-pose sphere (walk/idle stay close to the bind pose): off-screen
    // pedestrians are skipped in the main, AI-camera and shadow passes instead of being skinned every pass
    // Diverse subtle clothing tint variation so crowd figures don't look cloned
    const clothTints = [0xffffff, 0xe8dfd1, 0xd8e2ec, 0xf0d8d2, 0xdce6d4, 0xccc6be];
    const tintIdx = id % clothTints.length;
    const pTint = new THREE.Color(clothTints[tintIdx]);
    obj.updateMatrixWorld(true);
    obj.traverse((o) => {
      const m = o as THREE.SkinnedMesh; if (!(m as THREE.Mesh).isMesh) return;
      m.castShadow = true; m.frustumCulled = true;
      if (m.material && (m.material as THREE.MeshStandardMaterial).isMeshStandardMaterial) {
        const orig = m.material as THREE.MeshStandardMaterial;
        const cKey = `${model.file}|${orig.uuid}|${tintIdx}`;
        let cached = this.matCache.get(cKey);
        if (!cached) { cached = orig.clone(); cached.color.multiply(pTint); this.matCache.set(cKey, cached); }
        m.material = cached;
      }
      if (m.isSkinnedMesh) { m.computeBoundingSphere(); m.boundingSphere!.radius *= 1.6; }
      else { m.geometry.computeBoundingSphere(); }
    });
    const mixer = new THREE.AnimationMixer(obj);
    const walk = mixer.clipAction(model.walk), idle = mixer.clipAction(model.idle);
    walk.play(); idle.play(); idle.weight = 0;
    walk.time = rnd() * model.walk.duration;
    idle.time = rnd() * model.idle.duration;
    // Shared soft contact shadow disc across all pedestrians (one texture, material, and geometry)
    if (!this.shadowGeo || !this.shadowMat) {
      const sc = document.createElement("canvas"); sc.width = sc.height = 64;
      const sx = sc.getContext("2d")!;
      const sg = sx.createRadialGradient(32, 32, 4, 32, 32, 30);
      sg.addColorStop(0, "rgba(8,8,10,0.55)"); sg.addColorStop(1, "rgba(8,8,10,0)");
      sx.fillStyle = sg; sx.fillRect(0, 0, 64, 64);
      const tex = new THREE.CanvasTexture(sc);
      this.shadowMat = new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false, opacity: 0.72, polygonOffset: true, polygonOffsetFactor: -4 });
      this.shadowGeo = new THREE.PlaneGeometry(0.95, 0.95);
      this.shadowGeo.rotateX(-Math.PI / 2);
    }
    const disc = new THREE.Mesh(this.shadowGeo, this.shadowMat);
    disc.scale.setScalar(1 / s); disc.position.y = 0.025 / s; obj.add(disc);
    const starts = this.nodes.filter((n) => n.edges.some((e) => !e.cross));     // grid-edge corners only have crossings
    const from = starts[Math.floor(rnd() * starts.length)];
    const edges = from.edges.filter((e) => !e.cross);
    const edge = edges[Math.floor(rnd() * edges.length)];
    const initH = Math.atan2(-(edge.to.z - from.z), edge.to.x - from.x);
    const ped: Ped = { id: 100000 + id, model, obj, mixer, walk, idle, from, to: edge.to, prev: null, edge, d: 0, len: 1, speed: 1.15 + rnd() * 0.35,
      lat: (rnd() - 0.5) * 1.2, x: from.x, z: from.z, h: initH, moving: true, visible: true, active: true,
      prevX: from.x, prevZ: from.z, prevDispH: initH, dispH: initH, curSpeed: 0, curY: KERB_H };
    ped.len = Math.hypot(edge.to.x - from.x, edge.to.z - from.z); ped.d = rnd() * ped.len;
    const ux = (edge.to.x - from.x) / ped.len, uz = (edge.to.z - from.z) / ped.len;
    ped.x = ped.prevX = from.x + ux * ped.d; ped.z = ped.prevZ = from.z + uz * ped.d;
    ped.curSpeed = ped.speed;
    this.group.add(obj); this.peds.push(ped);
  }

  private nextEdge(p: Ped, t: number, ego?: { x: number; z: number }): Edge | null {
    const at = p.from!;
    const back = (e: Edge) => e.to === p.prev;
    let opts = at.edges.filter((e) => !back(e));
    if (!opts.length) opts = at.edges;
    const pick = opts[Math.floor(rnd() * opts.length)];
    if (pick.cross) {
      const el = redElapsed(pick.cross.i, pick.cross.j, pick.cross.axis, t);
      if (el === null || el > 3.5) return null;                      // wait at the kerb for the next pedestrian phase
      // Check approaching ego vehicle before stepping off the kerb!
      if (ego && Math.hypot(ego.x - p.x, ego.z - p.z) < 16) return null;
    }
    return pick;
  }

  /** advance all pedestrians on the simulation step; call render() per display frame for interpolation */
  step(dt: number, t: number, ego: { x: number; z: number }, cam: THREE.Vector3, maxDist = 110, updateVisual = true) {
    for (const p of this.peds) {
      if (!p.active) { p.obj.visible = false; continue; }
      p.prevX = p.x; p.prevZ = p.z; p.prevDispH = p.dispH;
      let moving = false;
      let targetSpeed = 0;
      if (p.script) {
        const s = p.script;
        if (!s.started && s.trigger(ego)) s.started = true;
        if (s.started && s.done < s.dist) { targetSpeed = s.speed; moving = true; }
        p.curSpeed += (targetSpeed - p.curSpeed) * Math.min(1, dt * 6);
        if (moving) s.done = Math.min(s.dist, s.done + p.curSpeed * dt);
        p.x = s.x0 + s.dx * s.done; p.z = s.z0 + s.dz * s.done; p.h = Math.atan2(-s.dz, s.dx);
      } else if (p.edge) {
        targetSpeed = p.edge.cross ? Math.max(p.speed, 1.55) : p.speed;
        moving = true;
        p.curSpeed += (targetSpeed - p.curSpeed) * Math.min(1, dt * 5);
        p.d += p.curSpeed * dt;
        if (p.d >= p.len) {
          p.prev = p.from; p.from = p.to; p.d = 0; p.edge = null;
        }
      } else {
        p.curSpeed += (0 - p.curSpeed) * Math.min(1, dt * 6);
      }
      if (!p.script && !p.edge) {
        const e = this.nextEdge(p, t, ego);
        if (e) { p.edge = e; p.to = e.to; p.len = Math.hypot(e.to.x - p.from!.x, e.to.z - p.from!.z); p.d = 0; }
      }
      if (!p.script && p.edge && p.from && p.to) {
        const ux = (p.to.x - p.from.x) / p.len, uz = (p.to.z - p.from.z) / p.len, lx = uz, lz = -ux;
        const lat = p.edge.cross ? p.lat * 0.8 : p.lat;
        p.x = p.from.x + ux * p.d + lx * lat; p.z = p.from.z + uz * p.d + lz * lat; p.h = Math.atan2(-uz, ux);
      } else if (!p.script && p.from) { p.x = p.from.x; p.z = p.from.z; }
      p.dispH = lerpAng(p.dispH, p.h, Math.min(1, dt * 6.5));
      p.moving = moving;
      if (updateVisual) this.updatePedVisual(p, 1, dt, cam, maxDist);
    }
  }

  /** interpolate pedestrian poses and advance blend/walk animations once per display frame */
  render(cam: THREE.Vector3, alpha: number, dt: number, maxDist = 110) {
    const t = Math.max(0, Math.min(1, alpha));
    for (const p of this.peds) {
      if (!p.active) { p.obj.visible = false; continue; }
      this.updatePedVisual(p, t, dt, cam, maxDist);
    }
  }

  private updatePedVisual(p: Ped, alpha: number, dt: number, cam: THREE.Vector3, maxDist: number) {
    const rx = p.prevX + (p.x - p.prevX) * alpha;
    const rz = p.prevZ + (p.z - p.prevZ) * alpha;
    const rh = lerpAng(p.prevDispH, p.dispH, alpha);
    const near = Math.hypot(rx - cam.x, rz - cam.z) < maxDist;
    p.visible = near; p.obj.visible = near;
    if (!near) return;
    const onRoadNow = this.onCarriageway(rx, rz);
    const targetY = onRoadNow ? 0 : KERB_H;
    p.curY += (targetY - p.curY) * (dt > 0 ? Math.min(1, dt * 10) : 1);
    p.obj.position.set(rx, p.curY, rz); p.obj.rotation.y = rh + Math.PI / 2;     // models face +Z
    const speedRatio = Math.min(1.5, Math.max(0, p.curSpeed / 1.3));
    const wTarget = p.moving ? Math.min(1, speedRatio + 0.15) : 0;
    p.walk.weight += (wTarget - p.walk.weight) * Math.min(1, dt * 6);
    p.idle.weight = 1 - p.walk.weight;
    p.walk.timeScale = Math.max(0.2, speedRatio);
    p.mixer.update(dt);
  }

  private onCarriageway(x: number, z: number) {
    for (const c of ROADS) if (Math.abs(z - c) < 7.5 || Math.abs(x - c) < 7.5) return true;
    return false;
  }

  /** oriented boxes (LiDAR targets / collisions / NPC yielding) of active pedestrians */
  boxes(): { x: number; z: number; h: number; hl: number; hw: number; id: number; type: string; kind: "pedestrian"; v: number }[] {
    return this.peds.filter((p) => p.active).map((p) => ({ x: p.x, z: p.z, h: p.h, hl: 0.22, hw: 0.28, id: p.id, type: "pedestrian", v: p.moving ? p.curSpeed : 0, kind: "pedestrian" as const }));
  }

  setAll(active: boolean) { for (const p of this.peds) { p.active = active; p.script = undefined; if (active && !p.edge) { p.from = this.nodes[Math.floor(rnd() * this.nodes.length)]; } } }

  /** scenario pedestrian: stands at (x0, z0) and walks `dist` m along (dx, dz) once trigger(ego) fires */
  script(k: number, w: Omit<ScriptedWalk, "started" | "done">) {
    const p = this.peds[k % this.peds.length];
    p.active = true; p.edge = null; p.script = { ...w, started: false, done: 0 };
    p.x = w.x0; p.z = w.z0;
    return p;
  }
}
