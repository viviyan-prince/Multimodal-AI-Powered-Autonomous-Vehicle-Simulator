// Day and night from the local system clock (or a manual time for testing): sun / moon position, sky, fog,
// ambient and sun light, exposure, street lights (lamp heads, light pools on the road, a few real point
// lights around the car), lit building windows and shop signs, vehicle head / tail light glows, and the
// player's automatic headlights. Everything is interpolated continuously from the solar elevation, and a
// manual time change is eased over a few seconds, so lighting never jumps.
import * as THREE from "three";
import type { Sky } from "three/examples/jsm/objects/Sky.js";

export interface DayNightDeps {
  scene: THREE.Scene; renderer: THREE.WebGLRenderer; sky: Sky; sunLight: THREE.DirectionalLight; hemi: THREE.HemisphereLight;
  fog: THREE.Fog | THREE.FogExp2; lampMat: THREE.MeshBasicMaterial; poolMat: THREE.MeshBasicMaterial; windowMats: THREE.MeshStandardMaterial[];
  signMats: THREE.MeshStandardMaterial[]; lamps: { x: number; z: number; hx: number; hz: number }[];
  onEnvUpdate?: (elevDeg: number, azRad: number, night: number, golden: number, sunDir: THREE.Vector3) => boolean;
}
const C = (h: number) => new THREE.Color(h);
const lerpC = (a: THREE.Color, b: THREE.Color, t: number, out = new THREE.Color()) => out.copy(a).lerp(b, THREE.MathUtils.clamp(t, 0, 1));
const smooth = (a: number, b: number, x: number) => { const t = THREE.MathUtils.clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };

// Warm slightly hazy Indian urban daylight + realistic moody lamp-lit night (no washed-out fog or flat crushes)
const DAY = { fog: C(0xd6d1c3), hemiSky: C(0xdbe6f2), hemiGnd: C(0x5c5346), sun: C(0xffedd0) };
const DUSK = { fog: C(0xc29372), sun: C(0xff9850), hemiSky: C(0xc49f92) };
const NIGHT = { fog: C(0x0d121d), hemiSky: C(0x283652), hemiGnd: C(0x141216), moon: C(0x88a4de), bg: C(0x080c15) };

/** solar elevation (deg) and azimuth (rad, three.js spherical theta) for a local hour (simple tropical model) */
export function solar(hour: number): { elev: number; az: number } {
  const rise = 6.1, set = 18.4, noonElev = 72;
  const dayFrac = (hour - rise) / (set - rise);
  let elev: number;
  if (dayFrac >= 0 && dayFrac <= 1) elev = noonElev * Math.sin(Math.PI * dayFrac);
  else { const nf = ((hour - set + 24) % 24) / (24 - (set - rise)); elev = -40 * Math.sin(Math.PI * nf); }
  const az = THREE.MathUtils.degToRad(80 + 200 * THREE.MathUtils.clamp(dayFrac, -0.2, 1.2));   // east -> south -> west
  return { elev, az };
}

export class DayNight {
  mode: "auto" | "manual" = "auto";
  hour = 12;                         // displayed / applied hour
  private target = 12;
  night = 0;                         // 0 day .. 1 night (for other systems: headlights, glows)
  private applied = -99;
  private sunDir = new THREE.Vector3();
  private points: THREE.PointLight[] = [];
  private pointT = 0;
  private bgColor = new THREE.Color();
  onChange: ((hour: number, mode: "auto" | "manual") => void) | null = null;

  constructor(private d: DayNightDeps, pointLights = 4) {
    for (let i = 0; i < pointLights; i++) {
      const p = new THREE.PointLight(0xffd9a0, 0, 26, 1.6); p.position.set(0, 7.6, 0); d.scene.add(p); this.points.push(p);
    }
    const q = new URLSearchParams(location.search).get("time");
    if (q != null && Number.isFinite(Number(q))) this.setManual(Number(q), true);
    else { this.hour = this.target = DayNight.clock(); }
  }
  static clock() { const t = new Date(); return t.getHours() + t.getMinutes() / 60 + t.getSeconds() / 3600; }
  setManual(hour: number, instant = false) {
    this.mode = "manual"; this.target = ((hour % 24) + 24) % 24; if (instant) this.hour = this.target;
    this.onChange?.(this.target, this.mode);
  }
  setAuto() { this.mode = "auto"; this.target = DayNight.clock(); this.onChange?.(this.target, this.mode); }
  get sun() { return this.sunDir; }
  refreshEnvironment() { this.apply(); }

  /** call every frame */
  update(dt: number, egoX: number, egoZ: number) {
    if (this.mode === "auto") this.target = DayNight.clock();
    // ease towards the target along the shorter way round the clock (manual changes: ~4 s)
    let diff = this.target - this.hour; if (diff > 12) diff -= 24; if (diff < -12) diff += 24;
    if (Math.abs(diff) > 1e-4) this.hour = (this.hour + diff * Math.min(1, dt * (this.mode === "auto" ? 5 : 0.9)) + 24) % 24;
    if (Math.abs(this.hour - this.applied) > 0.003) this.apply();
    // a few real lights at the street lamps nearest to the car (night only)
    this.pointT -= dt;
    if (this.pointT <= 0) {
      this.pointT = 0.4;
      const on = this.night > 0.05;
      const near = on ? this.d.lamps.map((l) => [Math.hypot(l.hx - egoX, l.hz - egoZ), l] as const).filter(([dd]) => dd < 90).sort((a, b) => a[0] - b[0]).slice(0, this.points.length) : [];
      this.points.forEach((p, i) => {
        const l = near[i]?.[1];
        p.intensity = l ? 26 * this.night : 0; p.visible = !!l;
        if (l) p.position.set(l.hx, 7.4, l.hz);
      });
    }
  }

  private apply() {
    this.applied = this.hour;
    const { elev, az } = solar(this.hour);
    const d = this.d;
    const day = smooth(-7, 10, elev);                   // 0 night .. 1 day
    const golden = smooth(22, 2, elev) * smooth(-6, 2, elev); // low sun: warm colours
    this.night = 1 - smooth(-6, 4, elev);
    // sun / moon direction (moon: opposite azimuth, fixed 35 deg altitude at night)
    if (elev > -3) this.sunDir.setFromSphericalCoords(1, THREE.MathUtils.degToRad(90 - Math.max(elev, 2)), az);
    else this.sunDir.setFromSphericalCoords(1, THREE.MathUtils.degToRad(90 - 35), az + Math.PI);
    Object.assign(d.sky.material.uniforms.sunPosition.value, new THREE.Vector3().setFromSphericalCoords(1, THREE.MathUtils.degToRad(90 - elev), az));
    d.sky.material.uniforms.turbidity.value = 5.2 + golden * 5.0; d.sky.material.uniforms.rayleigh.value = 1.2 + golden * 1.4;
    const hasEnvironment = d.onEnvUpdate?.(elev, az, this.night, golden, this.sunDir);
    if (hasEnvironment) {
      d.sky.visible = false;
    } else {
      d.sky.visible = elev > -9;
      this.bgColor.copy(NIGHT.bg); d.scene.background = d.sky.visible ? null : this.bgColor;
    }
    // lights: crisp sunlit Indian contrast by day, genuinely moody street-lamp pools at night
    const sunCol = lerpC(DAY.sun, DUSK.sun, golden);
    if (elev > -3) { d.sunLight.color.copy(sunCol); d.sunLight.intensity = 3.1 * smooth(-3, 14, elev); }
    else { d.sunLight.color.copy(NIGHT.moon); d.sunLight.intensity = 0.24; }
    d.hemi.intensity = 0.24 + 0.50 * day;
    lerpC(NIGHT.hemiSky, lerpC(DAY.hemiSky, DUSK.hemiSky, golden), day, d.hemi.color);
    lerpC(NIGHT.hemiGnd, DAY.hemiGnd, day, d.hemi.groundColor);
    if (!hasEnvironment) d.scene.environmentIntensity = 0.2 + 0.45 * day;
    lerpC(NIGHT.fog, lerpC(DAY.fog, DUSK.fog, golden), day, d.fog.color);
    if ("density" in d.fog) d.fog.density = 0.0026 + 0.0014 * golden + 0.0012 * this.night;
    d.renderer.toneMappingExposure = 0.84 + 0.22 * this.night;
    // street lights, windows, shop signs (controlled intensity so bloom never blows out)
    const n = this.night;
    d.lampMat.color.setRGB(0.54 + n * 1.9, 0.54 + n * 1.55, 0.5 + n * 1.1);
    d.poolMat.opacity = 0.22 * smooth(0.15, 0.85, n);
    for (const m of d.windowMats) m.emissiveIntensity = 0.46 * smooth(0.1, 0.8, n);
    for (const m of d.signMats) m.emissiveIntensity = 0.36 * smooth(0.2, 0.9, n);
    this.onChange?.(this.hour, this.mode);
  }
}

/** additive head / tail / brake / indicator glows for the instanced traffic fleet */
export class VehicleGlow {
  private head: THREE.InstancedMesh; private tail: THREE.InstancedMesh;
  private brake: THREE.InstancedMesh; private blink: THREE.InstancedMesh;
  private m = new THREE.Matrix4(); private q = new THREE.Quaternion(); private e = new THREE.Euler(); private p = new THREE.Vector3(); private s = new THREE.Vector3();
  constructor(scene: THREE.Scene, max: number) {
    const tex = (() => {
      const c = document.createElement("canvas"); c.width = c.height = 64; const x = c.getContext("2d")!;
      const g = x.createRadialGradient(32, 32, 2, 32, 32, 32); g.addColorStop(0, "rgba(255,255,255,1)"); g.addColorStop(0.25, "rgba(255,255,255,.55)"); g.addColorStop(1, "rgba(255,255,255,0)");
      x.fillStyle = g; x.fillRect(0, 0, 64, 64); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
    })();
    const mk = (col: number) => new THREE.MeshBasicMaterial({ map: tex, color: col, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, toneMapped: false });
    const geo = new THREE.PlaneGeometry(1, 1).rotateY(Math.PI / 2);               // faces +x (vehicle forward in local frame)
    const rear = geo.clone().rotateY(Math.PI);
    this.head = new THREE.InstancedMesh(geo, mk(0xfff4dc), max * 2);
    this.tail = new THREE.InstancedMesh(rear, mk(0xff2a1a), max * 2);
    this.brake = new THREE.InstancedMesh(rear, mk(0xff2414), max * 2);
    this.blink = new THREE.InstancedMesh(geo, mk(0xffa41b), max * 2);
    for (const im of [this.head, this.tail, this.brake, this.blink]) { im.frustumCulled = false; im.count = 0; im.renderOrder = 2; scene.add(im); }
  }
  update(cars: { id?: number; x: number; z: number; h: number; L: number; W: number; visible: boolean; type: string; braking?: boolean; turnSignal?: -1 | 0 | 1 }[], ex: number, ez: number, night: number, simT = 0) {
    let nh = 0, nt = 0, nb = 0, nk = 0;
    const showNight = night >= 0.05;
    (this.head.material as THREE.MeshBasicMaterial).opacity = (this.tail.material as THREE.MeshBasicMaterial).opacity = Math.min(1, night * 1.3);
    (this.brake.material as THREE.MeshBasicMaterial).opacity = showNight ? 1.0 : 0.72;
    (this.blink.material as THREE.MeshBasicMaterial).opacity = showNight ? 1.0 : 0.85;
    for (const c of cars) {
      if (!c.visible || Math.abs(c.x - ex) > 180 || Math.abs(c.z - ez) > 180) continue;
      const one = c.type === "motorcycle" || c.type === "auto_rickshaw";
      const isHeavy = c.type === "bus" || c.type === "truck";
      const hw = one ? 0 : c.W / 2 - 0.24, rhw = c.type === "motorcycle" ? 0 : c.W / 2 - 0.26, size = c.type === "motorcycle" ? 0.48 : c.type === "auto_rickshaw" ? 0.50 : isHeavy ? 0.72 : 0.58;
      const ly = isHeavy ? 0.98 : 0.72;
      this.q.setFromEuler(this.e.set(0, c.h, 0));
      const fx = Math.cos(c.h), fz = -Math.sin(c.h), lx = fz, lz = -fx;
      if (showNight) {
        for (const side of one ? [0] : [-1, 1]) {
          this.s.set(size, size * 0.8, size);
          this.p.set(c.x + fx * (c.L / 2 + 0.05) + lx * side * hw, ly, c.z + fz * (c.L / 2 + 0.05) + lz * side * hw);
          this.head.setMatrixAt(nh++, this.m.compose(this.p, this.q, this.s));
        }
        for (const side of c.type === "motorcycle" ? [0] : [-1, 1]) {
          this.s.set(size * 0.75, size * 0.6, size * 0.75);
          this.p.set(c.x - fx * (c.L / 2 + 0.05) + lx * side * rhw, ly + 0.08, c.z - fz * (c.L / 2 + 0.05) + lz * side * rhw);
          this.tail.setMatrixAt(nt++, this.m.compose(this.p, this.q, this.s));
        }
      }
      if (c.braking) {
        for (const side of c.type === "motorcycle" ? [0] : [-1, 1]) {
          this.s.set(size * 0.92, size * 0.72, size * 0.92);
          this.p.set(c.x - fx * (c.L / 2 + 0.08) + lx * side * rhw, ly + 0.08, c.z - fz * (c.L / 2 + 0.08) + lz * side * rhw);
          this.brake.setMatrixAt(nb++, this.m.compose(this.p, this.q, this.s));
        }
      }
      if (c.turnSignal && (((simT + (c.id ?? 0) * 0.37) % 0.68) < 0.34)) {
        const side = c.turnSignal < 0 ? 1 : -1;
        const bhw = c.type === "motorcycle" ? 0.16 : c.W / 2 - 0.18;
        this.s.set(0.46, 0.42, 0.46);
        this.p.set(c.x + fx * (c.L / 2 + 0.08) + lx * side * bhw, 0.72, c.z + fz * (c.L / 2 + 0.08) + lz * side * bhw);
        this.blink.setMatrixAt(nk++, this.m.compose(this.p, this.q, this.s));
        this.p.set(c.x - fx * (c.L / 2 + 0.08) + lx * side * bhw, 0.78, c.z - fz * (c.L / 2 + 0.08) + lz * side * bhw);
        this.q.setFromEuler(this.e.set(0, c.h + Math.PI, 0));
        this.blink.setMatrixAt(nk++, this.m.compose(this.p, this.q, this.s));
      }
    }
    this.head.count = nh; this.tail.count = nt; this.brake.count = nb; this.blink.count = nk;
    this.head.instanceMatrix.needsUpdate = this.tail.instanceMatrix.needsUpdate = true;
    this.brake.instanceMatrix.needsUpdate = this.blink.instanceMatrix.needsUpdate = true;
  }
}
