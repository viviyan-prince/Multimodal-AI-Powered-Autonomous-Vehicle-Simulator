// Dynamic weather system: clear | cloudy | rain.
// - Exports shared shader uniforms (WEATHER_TIME, WEATHER_WETNESS) consumed by road/paving/foliage materials.
// - Renders falling rain streaks, wet tyre spray / dry dust plumes, and drifting high clouds.
// - Mounts functional windshield wipers + raindrop glass film strictly on EGO_LAYER (never seen by AI camera or mirrors).
import * as THREE from "three";
import { EGO_LAYER } from "./sensors";

export type WeatherMode = "clear" | "cloudy" | "rain";

/** Shared uniforms injected into PBR road/paving/foliage materials for puddles, wetness & wind sway. */
export const WEATHER_TIME = { value: 0 };
export const WEATHER_WETNESS = { value: 0 };

const SPRAY_COUNT = 220;

interface SprayParticle {
  x: number; y: number; z: number;
  vx: number; vy: number; vz: number;
  life: number; maxLife: number;
}

function makeSprayTex(): THREE.CanvasTexture {
  const c = document.createElement("canvas"); c.width = c.height = 64;
  const x = c.getContext("2d")!;
  const g = x.createRadialGradient(32, 32, 2, 32, 32, 30);
  g.addColorStop(0, "rgba(235,235,232,0.55)");
  g.addColorStop(0.5, "rgba(215,212,205,0.22)");
  g.addColorStop(1, "rgba(200,198,192,0)");
  x.fillStyle = g; x.fillRect(0, 0, 64, 64);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

function makeDropletTex(): THREE.CanvasTexture {
  const c = document.createElement("canvas"); c.width = 512; c.height = 256;
  const x = c.getContext("2d")!;
  x.clearRect(0, 0, 512, 256);
  // Crisp tiny refractive raindrops + fine vertical run-off streaks (no fuzzy bokeh blobs!)
  for (let i = 0; i < 380; i++) {
    const px = Math.random() * 512, py = Math.random() * 256;
    const r = 0.65 + Math.random() * 1.45;
    // Slight dark lower refraction rim
    x.fillStyle = `rgba(18,26,36,${(0.20 + Math.random() * 0.22).toFixed(2)})`;
    x.beginPath(); x.ellipse(px, py + r * 0.2, r * 0.72, r * 1.05, 0, 0, Math.PI * 2); x.fill();
    // Crisp tiny sky glint highlight
    x.fillStyle = `rgba(238,246,255,${(0.42 + Math.random() * 0.30).toFixed(2)})`;
    x.beginPath(); x.arc(px - r * 0.22, py - r * 0.22, Math.max(0.45, r * 0.42), 0, Math.PI * 2); x.fill();
  }
  for (let i = 0; i < 52; i++) {
    const px = Math.random() * 512, py = Math.random() * 210, len = 14 + Math.random() * 38;
    const g = x.createLinearGradient(px, py, px, py + len);
    g.addColorStop(0, "rgba(215,228,242,0.02)");
    g.addColorStop(0.75, "rgba(215,228,242,0.18)");
    g.addColorStop(1, "rgba(240,248,255,0.42)");
    x.strokeStyle = g; x.lineWidth = 0.8 + Math.random() * 0.8;
    x.beginPath(); x.moveTo(px, py);
    x.quadraticCurveTo(px + (Math.random() - 0.5) * 4, py + len * 0.5, px + (Math.random() - 0.5) * 3, py + len);
    x.stroke();
  }
  // Faint cleared wiper-arc transparency mask so the driver's forward sightline stays crisp
  x.globalCompositeOperation = "destination-out";
  for (const cx of [145, 345]) {
    const wg = x.createRadialGradient(cx, 275, 25, cx, 275, 195);
    wg.addColorStop(0, "rgba(0,0,0,0.88)");
    wg.addColorStop(0.78, "rgba(0,0,0,0.72)");
    wg.addColorStop(1, "rgba(0,0,0,0)");
    x.fillStyle = wg;
    x.beginPath(); x.arc(cx, 275, 195, Math.PI * 1.05, Math.PI * 1.88); x.lineTo(cx, 275); x.closePath(); x.fill();
  }
  x.globalCompositeOperation = "source-over";
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

function makeCloudTex(): THREE.CanvasTexture {
  const c = document.createElement("canvas"); c.width = 512; c.height = 512;
  const x = c.getContext("2d")!;
  x.clearRect(0, 0, 512, 512);
  for (let i = 0; i < 75; i++) {
    const px = Math.random() * 512, py = Math.random() * 512, rx = 38 + Math.random() * 88, ry = 18 + Math.random() * 44;
    const g = x.createRadialGradient(px, py, 2, px, py, rx);
    g.addColorStop(0, "rgba(225,228,234,0.22)");
    g.addColorStop(0.6, "rgba(195,202,212,0.08)");
    g.addColorStop(1, "rgba(180,188,200,0)");
    x.fillStyle = g;
    x.save(); x.translate(px, py); x.scale(1, ry / rx); x.beginPath(); x.arc(0, 0, rx, 0, Math.PI * 2); x.fill(); x.restore();
  }
  const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(3, 3);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

export class WeatherSystem {
  mode: WeatherMode = "clear";
  wetness = 0;
  cloudiness = 0;
  private rainLines: THREE.LineSegments;
  private rainPos: Float32Array;
  private rainSeeds: Float32Array;
  private sprayPts: THREE.Points;
  private sprayPos: Float32Array;
  private sprayMat: THREE.PointsMaterial;
  private spray: SprayParticle[] = [];
  private sprayCursor = 0;
  private cloudDome: THREE.Mesh;
  private cloudMat: THREE.MeshBasicMaterial;
  private wipers: THREE.Group[] = [];
  private wipersEnabled = true;
  private dropPlane: THREE.Mesh;
  private dropTex: THREE.CanvasTexture;
  private dropMat: THREE.MeshBasicMaterial;
  private wiperPhase = 0;

  constructor(scene: THREE.Scene, carTilt: THREE.Group, quality: "low" | "med" | "high" | "ultra") {
    const q = new URLSearchParams(location.search).get("weather");
    if (q === "cloudy" || q === "rain" || q === "clear") this.mode = q;
    this.wetness = this.mode === "rain" ? 0.92 : this.mode === "cloudy" ? 0.12 : 0;
    this.cloudiness = this.mode === "rain" ? 1 : this.mode === "cloudy" ? 0.72 : 0.18;
    WEATHER_WETNESS.value = this.wetness;

    // Rain streaks (slanted natural monsoon density, soft translucent streaks)
    const count = quality === "low" ? 600 : quality === "med" ? 1200 : 2200;
    this.rainPos = new Float32Array(count * 6);
    this.rainSeeds = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      this.rainSeeds[i * 3] = (Math.random() - 0.5) * 44;
      this.rainSeeds[i * 3 + 1] = Math.random() * 22;
      this.rainSeeds[i * 3 + 2] = (Math.random() - 0.5) * 44;
    }
    const rGeo = new THREE.BufferGeometry();
    rGeo.setAttribute("position", new THREE.BufferAttribute(this.rainPos, 3));
    const rMat = new THREE.LineBasicMaterial({ color: 0xc2d0df, transparent: true, opacity: 0.24, depthWrite: false });
    this.rainLines = new THREE.LineSegments(rGeo, rMat);
    this.rainLines.frustumCulled = false;
    this.rainLines.visible = this.mode === "rain";
    // Keep rain on EGO_LAYER? No — visible in screen & exterior chase, keep subtle so AI camera stays realistic
    scene.add(this.rainLines);

    // 2. Tyre spray (wet mist) & light dust puffs (dry speed)
    this.sprayPos = new Float32Array(SPRAY_COUNT * 3);
    for (let i = 0; i < SPRAY_COUNT; i++) {
      this.spray.push({ x: 0, y: -100, z: 0, vx: 0, vy: 0, vz: 0, life: 0, maxLife: 0.6 });
      this.sprayPos[i * 3 + 1] = -100;
    }
    const sGeo = new THREE.BufferGeometry();
    sGeo.setAttribute("position", new THREE.BufferAttribute(this.sprayPos, 3));
    this.sprayMat = new THREE.PointsMaterial({
      map: makeSprayTex(), size: 0.72, transparent: true, opacity: 0.32,
      depthWrite: false, color: 0xc8c0ae, sizeAttenuation: true,
    });
    this.sprayPts = new THREE.Points(sGeo, this.sprayMat);
    this.sprayPts.frustumCulled = false;
    scene.add(this.sprayPts);

    // 3. Drifting cloud ceiling layer
    this.cloudMat = new THREE.MeshBasicMaterial({
      map: makeCloudTex(), transparent: true, opacity: 0.14, depthWrite: false, side: THREE.DoubleSide, fog: true,
    });
    const cGeo = new THREE.PlaneGeometry(1800, 1800); cGeo.rotateX(Math.PI / 2);
    this.cloudDome = new THREE.Mesh(cGeo, this.cloudMat);
    this.cloudDome.position.y = 140;
    scene.add(this.cloudDome);

    // 4. Functional windshield wipers + driver-view droplet layer (strictly EGO_LAYER — AI camera never sees!)
    // Match exact petalCar WIND rake: x 0.98->0.30, y 0.955->1.44 => lean BACK by atan2(0.68, 0.485) = 0.95 rad
    const armMat = new THREE.MeshStandardMaterial({ color: 0x151618, roughness: 0.45, metalness: 0.65 });
    const bladeGeo = new THREE.BoxGeometry(0.016, 0.54, 0.020);
    const armGeo = new THREE.BoxGeometry(0.012, 0.34, 0.012);
    for (const wz of [-0.42, 0.14]) {
      const pivot = new THREE.Group();
      pivot.position.set(0.96, 0.975, wz);
      pivot.rotation.order = "ZYX"; // lean onto windshield FIRST, then sweep in glass plane around local X
      pivot.rotation.z = 0.95;
      const arm = new THREE.Mesh(armGeo, armMat);
      arm.position.set(0.018, 0.17, 0);
      const blade = new THREE.Mesh(bladeGeo, armMat);
      blade.position.set(0.028, 0.34, 0);
      pivot.add(arm, blade);
      pivot.layers.set(EGO_LAYER); arm.layers.set(EGO_LAYER); blade.layers.set(EGO_LAYER);
      carTilt.add(pivot);
      this.wipers.push(pivot);
    }

    this.dropTex = makeDropletTex();
    this.dropMat = new THREE.MeshBasicMaterial({
      map: this.dropTex, transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide,
    });
    // Positioned cleanly inside the glass pane (above the dashboard), tilted BACKWARD (-0.95 rad) to match WIND!
    this.dropPlane = new THREE.Mesh(new THREE.PlaneGeometry(1.32, 0.72), this.dropMat);
    this.dropPlane.position.set(0.69, 1.24, 0);
    this.dropPlane.rotation.order = "YXZ";
    this.dropPlane.rotation.set(-0.95, Math.PI / 2, 0);
    this.dropPlane.layers.set(EGO_LAYER);
    this.dropPlane.renderOrder = 4;
    carTilt.add(this.dropPlane);
  }

  setMode(m: WeatherMode, instant = false) {
    this.mode = m;
    if (instant) {
      this.wetness = m === "rain" ? 0.92 : m === "cloudy" ? 0.12 : 0;
      this.cloudiness = m === "rain" ? 1 : m === "cloudy" ? 0.72 : 0.18;
      WEATHER_WETNESS.value = this.wetness;
    }
  }

  setWipersVisible(on: boolean) {
    this.wipersEnabled = on;
    for (const w of this.wipers) w.visible = on;
  }

  cycle(): WeatherMode {
    const next: WeatherMode = this.mode === "clear" ? "cloudy" : this.mode === "cloudy" ? "rain" : "clear";
    this.setMode(next);
    return next;
  }

  update(
    dt: number,
    t: number,
    camPos: THREE.Vector3,
    ego: { x: number; z: number; h: number; v: number },
    nightFrac: number,
    interiorView: boolean,
  ) {
    WEATHER_TIME.value = t;
    const targetWet = this.mode === "rain" ? 0.94 : this.mode === "cloudy" ? 0.12 : 0.0;
    const targetCloud = this.mode === "rain" ? 1.0 : this.mode === "cloudy" ? 0.74 : 0.16;
    const k = Math.min(1, dt * (this.mode === "rain" ? 0.45 : 0.25));
    this.wetness += (targetWet - this.wetness) * k;
    this.cloudiness += (targetCloud - this.cloudiness) * k;
    WEATHER_WETNESS.value = this.wetness;

    // Drifting clouds overhead
    this.cloudDome.position.x = camPos.x;
    this.cloudDome.position.z = camPos.z;
    const cm = this.cloudMat.map!;
    cm.offset.set(t * 0.004, t * 0.0018);
    this.cloudMat.opacity = (0.06 + 0.54 * this.cloudiness) * (1 - 0.55 * nightFrac);
    this.cloudMat.color.setHex(this.mode === "rain" ? 0x6c737c : 0xe4e6ea).multiplyScalar(1 - 0.65 * nightFrac);

    // Rain streaks
    const raining = this.mode === "rain";
    this.rainLines.visible = raining;
    if (raining) {
      const n = this.rainSeeds.length / 3;
      const windX = 1.8, fallY = 18.0;
      for (let i = 0; i < n; i++) {
        let sx = this.rainSeeds[i * 3] + windX * dt;
        let sy = this.rainSeeds[i * 3 + 1] - fallY * dt;
        const sz = this.rainSeeds[i * 3 + 2];
        if (sy < -1.5) { sy += 22; sx = (Math.random() - 0.5) * 44; }
        if (sx > 22) sx -= 44;
        this.rainSeeds[i * 3] = sx; this.rainSeeds[i * 3 + 1] = sy;
        const wx = camPos.x + sx, wy = camPos.y - 3 + sy, wz = camPos.z + sz;
        const o = i * 6;
        this.rainPos[o] = wx; this.rainPos[o + 1] = wy; this.rainPos[o + 2] = wz;
        this.rainPos[o + 3] = wx - 0.18; this.rainPos[o + 4] = wy + 0.92; this.rainPos[o + 5] = wz + 0.04;
      }
      this.rainLines.geometry.attributes.position.needsUpdate = true;
    }

    // Functional wipers + interior windshield droplets (never rendered on AI camera!)
    const showWipers = this.wipersEnabled;
    for (const w of this.wipers) w.visible = showWipers;
    if (raining) {
      this.wiperPhase += dt * 4.4;
      const sweep = Math.sin(this.wiperPhase) * 0.5 + 0.5; // 0..1
      const ang = -1.18 + sweep * 1.15;
      for (const w of this.wipers) w.rotation.x = ang;
    } else {
      this.wiperPhase = 0;
      for (const w of this.wipers) w.rotation.x += (-1.22 - w.rotation.x) * Math.min(1, dt * 6);
    }
    this.dropPlane.visible = interiorView && this.wetness > 0.08;
    if (this.dropPlane.visible) {
      this.dropMat.opacity = Math.min(0.68, this.wetness * 0.64) * (raining ? 1 : 0.4);
      this.dropTex.offset.y = 0; // keep wiper-swept arc aligned to actual blade pivots!
    }

    // Tyre spray behind ego rear wheels (wet mist in rain, subtle dusty puff at speed when dry)
    const sp = Math.abs(ego.v);
    const fx = Math.cos(ego.h), fz = -Math.sin(ego.h), lx = fz, lz = -fx;
    if ((raining && sp > 3.5) || (!raining && sp > 6.5)) {
      const rate = raining ? 3 : 1;
      for (let e = 0; e < rate; e++) {
        for (const side of [-0.76, 0.76]) {
          const p = this.spray[this.sprayCursor++ % SPRAY_COUNT];
          p.x = ego.x - fx * 1.55 + lx * side + (Math.random() - 0.5) * 0.16;
          p.y = 0.14 + Math.random() * 0.12;
          p.z = ego.z - fz * 1.55 + lz * side + (Math.random() - 0.5) * 0.16;
          p.vx = -fx * (0.8 + Math.random() * 1.2) + (Math.random() - 0.5) * 0.6;
          p.vy = (raining ? 0.9 : 0.45) + Math.random() * 0.5;
          p.vz = -fz * (0.8 + Math.random() * 1.2) + (Math.random() - 0.5) * 0.6;
          p.life = 0; p.maxLife = raining ? 0.55 + Math.random() * 0.3 : 0.65 + Math.random() * 0.3;
        }
      }
    }
    this.sprayMat.color.setHex(raining ? 0xd4dce6 : 0xb5a68e);
    this.sprayMat.opacity = raining ? 0.34 : 0.14;
    this.sprayMat.size = raining ? 0.78 : 0.92;
    for (let i = 0; i < SPRAY_COUNT; i++) {
      const p = this.spray[i];
      if (p.life < p.maxLife) {
        p.life += dt;
        p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
        this.sprayPos[i * 3] = p.x; this.sprayPos[i * 3 + 1] = p.y; this.sprayPos[i * 3 + 2] = p.z;
      } else {
        this.sprayPos[i * 3 + 1] = -100;
      }
    }
    this.sprayPts.geometry.attributes.position.needsUpdate = true;
  }
}
