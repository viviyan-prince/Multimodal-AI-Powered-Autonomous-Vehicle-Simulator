// 150 m Hero Street upgrade (Marina Avenue, x = -205 .. -55, z = 0, outside Temple St mouth x = -120 +/- 12).
// Purely visual: leaves city/network.ts lane geometry, signals, and AI colliders 100% untouched.
// All decorative street props sit strictly off the driving lanes (|z| >= 7.75 m) and are NOT added to colliders.
// Static meshes sharing a material are merged at the end to keep draw calls minimal (high FPS).
import * as THREE from "three";
import { mergeGeometries } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import { canvasTex, rnd, setSeed } from "./kit";
import { WEATHER_TIME, WEATHER_WETNESS } from "./weather";

export const HERO_X0 = -205;
export const HERO_X1 = -55;
export const HERO_HALF_ROAD = 7.5;
export const HERO_KERB_H = 0.15;
export const HERO_WALK = 3.5;

/** Skip plain procedural buildings only inside the 150 m hero street frontage. */
export function isHeroFrontage(x: number, z: number): boolean {
  if (x < HERO_X0 - 2 || x > HERO_X1 + 2) return false;
  if (Math.abs(x + 120) < 12) return false;
  return Math.abs(z) > 10.2 && Math.abs(z) < 34;
}

export interface HeroStreetHandle {
  group: THREE.Group;
  windowEmissiveMats: THREE.MeshStandardMaterial[];
  signEmissiveMats: THREE.MeshStandardMaterial[];
  shopEmissiveMats: THREE.MeshStandardMaterial[];
  poolMat: THREE.MeshBasicMaterial;
  updateNight: (night: number) => void;
}

function loadPbrSet(tl: THREE.TextureLoader, dir: string, maxAniso: number, repeatX: number, repeatY: number) {
  const mk = (file: string, srgb: boolean) => {
    const t = tl.load(`${dir}/${file}`);
    t.wrapS = t.wrapT = THREE.RepeatWrapping;
    t.repeat.set(repeatX, repeatY);
    t.anisotropy = maxAniso;
    t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
    t.generateMipmaps = true;
    t.minFilter = THREE.LinearMipmapLinearFilter;
    return t;
  };
  return {
    map: mk("diff.jpg", true),
    normalMap: mk("nor_gl.jpg", false),
    roughnessMap: mk("rough.jpg", false),
  };
}

/** Dual-blended Poly Haven 2K asphalt: dark Indian tarmac, polished tyre tracks, dusty kerb edges, zero tiling. */
function makeHeroAsphaltMat(tl: THREE.TextureLoader, maxAniso: number): THREE.MeshStandardMaterial {
  const a1 = loadPbrSet(tl, "/assets/pbr/asphalt_02", maxAniso, 1, 1);
  const a2 = loadPbrSet(tl, "/assets/pbr/asphalt_04", maxAniso, 1, 1);
  const mat = new THREE.MeshStandardMaterial({
    map: a1.map,
    normalMap: a1.normalMap,
    normalScale: new THREE.Vector2(1.45, 1.45),
    roughnessMap: a1.roughnessMap,
    roughness: 0.96,
    metalness: 0.01,
    color: 0x575654, // dry matte dark Indian tarmac (no wet-ice night glare!)
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uMap2 = { value: a2.map };
    shader.uniforms.uRough2 = { value: a2.roughnessMap };
    shader.uniforms.uWetness = WEATHER_WETNESS;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vWorldPos;")
      .replace("#include <worldpos_vertex>", "#include <worldpos_vertex>\nvWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform sampler2D uMap2;\nuniform sampler2D uRough2;\nuniform float uWetness;\nvarying vec3 vWorldPos;\nfloat h21(vec2 p){ return fract(sin(dot(p, vec2(127.1,311.7)))*43758.5453); }\nfloat vnoise(vec2 p){ vec2 i=floor(p), f=fract(p); f=f*f*(3.0-2.0*f); return mix(mix(h21(i),h21(i+vec2(1,0)),f.x),mix(h21(i+vec2(0,1)),h21(i+vec2(1,1)),f.x),f.y); }")
      .replace(
        "#include <map_fragment>",
        `#include <map_fragment>
        {
          vec2 wp = vWorldPos.xz;
          float nMacro = vnoise(wp * 0.075) * 0.65 + vnoise(wp * 0.024 + 4.3) * 0.35;
          float nMid = vnoise(wp * 0.34 + 1.7);
          vec3 c2 = texture2D(uMap2, wp * 0.17).rgb * vec3(0.42, 0.41, 0.39);
          vec3 base = mix(diffuseColor.rgb, c2, smoothstep(0.28, 0.72, nMacro));
          base *= 0.84 + 0.28 * nMid;
          float az = abs(wp.y);
          float track = max(
            exp(-pow((abs(az - 1.75) - 0.78) / 0.36, 2.0)),
            exp(-pow((abs(az - 5.25) - 0.78) / 0.36, 2.0))
          );
          base *= (1.0 - 0.28 * track);
          float edgeDust = smoothstep(5.6, 7.46, az) * (0.45 + 0.55 * vnoise(wp * 0.52 + 9.2));
          base = mix(base, vec3(0.38, 0.33, 0.24), edgeDust * 0.78);
          // Dynamic wet asphalt darkening during rain
          base *= mix(1.0, 0.48, uWetness);
          diffuseColor.rgb = base;
        }`,
      )
      .replace(
        "#include <roughnessmap_fragment>",
        `#include <roughnessmap_fragment>
        {
          vec2 wp = vWorldPos.xz;
          float r2 = texture2D(uRough2, wp * 0.17).g;
          roughnessFactor = mix(roughnessFactor, r2, 0.45);
          float az = abs(wp.y);
          float track = max(
            exp(-pow((abs(az - 1.75) - 0.78) / 0.36, 2.0)),
            exp(-pow((abs(az - 5.25) - 0.78) / 0.36, 2.0))
          );
          roughnessFactor = mix(roughnessFactor, 0.62, track * 0.58);
          float edgeDust = smoothstep(5.8, 7.46, az);
          roughnessFactor = mix(roughnessFactor, 0.98, edgeDust * 0.88);
          float damp = vnoise(wp * 0.25 + 12.1) * vnoise(wp * 0.73 + 3.4);
          roughnessFactor = mix(roughnessFactor, 0.52, smoothstep(0.47, 0.59, damp) * 0.30);
          // Glossy puddles reflecting sky, signs & lamps during rain
          float puddle = smoothstep(0.46, 0.68, vnoise(wp * 0.16 + 2.3) * 0.65 + vnoise(wp * 0.51 + 7.1) * 0.35);
          roughnessFactor = mix(roughnessFactor, mix(0.24, 0.06, puddle), uWetness);
        }`,
      );
  };
  mat.customProgramCacheKey = () => "hero_asphalt_blend_v3";
  return mat;
}

function makeHeroPavingMat(tl: THREE.TextureLoader, maxAniso: number): THREE.MeshStandardMaterial {
  const pv = loadPbrSet(tl, "/assets/pbr/concrete_pavers", maxAniso, 1, 1);
  const mat = new THREE.MeshStandardMaterial({
    map: pv.map,
    normalMap: pv.normalMap,
    normalScale: new THREE.Vector2(1.0, 1.0),
    roughnessMap: pv.roughnessMap,
    roughness: 0.94,
    metalness: 0.0,
    color: 0xa89f90,
  });
  mat.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vWorldPos;")
      .replace("#include <worldpos_vertex>", "#include <worldpos_vertex>\nvWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vWorldPos;\nfloat hp(vec2 p){ return fract(sin(dot(p, vec2(127.1,311.7)))*43758.5453); }\nfloat vnp(vec2 p){ vec2 i=floor(p), f=fract(p); f=f*f*(3.0-2.0*f); return mix(mix(hp(i),hp(i+vec2(1,0)),f.x),mix(hp(i+vec2(0,1)),hp(i+vec2(1,1)),f.x),f.y); }")
      .replace("#include <map_fragment>", `#include <map_fragment>
        {
          vec2 wp = vWorldPos.xz;
          float n = vnp(wp * 0.30) * 0.6 + vnp(wp * 0.95 + 3.1) * 0.4;
          diffuseColor.rgb *= 0.78 + 0.32 * n;
          float dirt = smoothstep(8.3, 7.6, abs(wp.y)) * 0.52 + smoothstep(9.8, 11.2, abs(wp.y)) * 0.44;
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.35, 0.30, 0.23), dirt * (0.4 + 0.6 * n));
        }`);
  };
  mat.customProgramCacheKey = () => "hero_paving_v2";
  return mat;
}

function makePlasterWallMat(tl: THREE.TextureLoader, maxAniso: number, damaged: boolean): THREE.MeshStandardMaterial {
  const dir = damaged ? "/assets/pbr/damaged_plaster" : "/assets/pbr/plastered_wall_02";
  const set = loadPbrSet(tl, dir, maxAniso, 1, 1);
  const mat = new THREE.MeshStandardMaterial({
    map: set.map,
    normalMap: set.normalMap,
    // Softened normal relief on damaged_plaster so it reads like peeling sun-baked stucco (not dark stone!)
    normalScale: new THREE.Vector2(damaged ? 0.28 : 0.52, damaged ? 0.28 : 0.52),
    roughnessMap: set.roughnessMap,
    roughness: 0.95,
    metalness: 0.0,
    color: 0xffffff,
  });
  mat.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vWP;")
      .replace("#include <worldpos_vertex>", "#include <worldpos_vertex>\nvWP = (modelMatrix * vec4(transformed, 1.0)).xyz;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vWP;\nfloat hw(vec2 p){ return fract(sin(dot(p, vec2(127.1,311.7)))*43758.5453); }\nfloat vnw(vec2 p){ vec2 i=floor(p), f=fract(p); f=f*f*(3.0-2.0*f); return mix(mix(hw(i),hw(i+vec2(1,0)),f.x),mix(hw(i+vec2(0,1)),hw(i+vec2(1,1)),f.x),f.y); }")
      .replace("#include <map_fragment>", `#include <map_fragment>
        {
          float streak = vnw(vec2((vWP.x + vWP.z) * 1.1, vWP.y * 0.14));
          float macro = vnw(vec2((vWP.x + vWP.z) * 0.18, vWP.y * 0.11));
          float baseGrime = smoothstep(2.2, 0.05, vWP.y);
          float damp = smoothstep(0.58, 0.88, streak) * 0.16;
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.86, 0.83, 0.78), ${damaged ? "0.42" : "0.10"});
          diffuseColor.rgb *= 0.90 + 0.18 * macro;
          diffuseColor.rgb = mix(diffuseColor.rgb, diffuseColor.rgb * vec3(0.64, 0.60, 0.54), damp + baseGrime * 0.36);
        }`);
  };
  mat.customProgramCacheKey = () => `hero_plaster_${damaged ? "dmg" : "clean"}_v3`;
  return mat;
}

function makeFadedPaintTex(colHex: string): THREE.CanvasTexture {
  return canvasTex(256, 64, (x, w, h) => {
    x.fillStyle = colHex; x.fillRect(0, 0, w, h);
    // Tyre wear scuffs & chipped paint edges so road markings don't look freshly painted
    for (let i = 0; i < 420; i++) {
      x.clearRect(rnd() * w, rnd() * h, 2 + rnd() * 6, 1 + rnd() * 4);
    }
    for (let i = 0; i < 160; i++) {
      x.fillStyle = "rgba(42,38,32,0.28)";
      x.fillRect(rnd() * w, rnd() * h, 3 + rnd() * 14, 2 + rnd() * 8);
    }
  }, true, true);
}

function makeContactShadowTex(): THREE.CanvasTexture {
  return canvasTex(128, 128, (x, w, h) => {
    const g = x.createRadialGradient(w / 2, h / 2, 4, w / 2, h / 2, w / 2);
    g.addColorStop(0, "rgba(8,8,10,0.62)");
    g.addColorStop(0.55, "rgba(8,8,10,0.24)");
    g.addColorStop(1, "rgba(8,8,10,0)");
    x.fillStyle = g; x.fillRect(0, 0, w, h);
  }, false, false);
}

function makeRoadDecalMat(kind: "pothole" | "oil" | "crack" | "patch"): THREE.MeshStandardMaterial {
  const t = canvasTex(256, 256, (x, w, h) => {
    x.clearRect(0, 0, w, h);
    if (kind === "pothole") {
      x.save(); x.translate(w / 2, h / 2);
      x.fillStyle = "rgba(136,120,96,0.82)";
      x.beginPath();
      for (let i = 0; i < 16; i++) {
        const a = (i / 16) * Math.PI * 2, r = 74 + rnd() * 34;
        if (i === 0) x.moveTo(Math.cos(a) * r, Math.sin(a) * r * 0.72); else x.lineTo(Math.cos(a) * r, Math.sin(a) * r * 0.72);
      }
      x.closePath(); x.fill();
      x.fillStyle = "rgba(16,16,18,0.95)";
      x.beginPath();
      for (let i = 0; i < 16; i++) {
        const a = (i / 16) * Math.PI * 2, r = 52 + rnd() * 24;
        if (i === 0) x.moveTo(Math.cos(a) * r, Math.sin(a) * r * 0.65); else x.lineTo(Math.cos(a) * r, Math.sin(a) * r * 0.65);
      }
      x.closePath(); x.fill();
      for (let i = 0; i < 200; i++) {
        const a = rnd() * 6.28, r = rnd() * 64;
        x.fillStyle = rnd() < 0.5 ? "rgba(96,88,78,0.72)" : "rgba(38,35,30,0.78)";
        x.fillRect(Math.cos(a) * r, Math.sin(a) * r * 0.65, 3 + rnd() * 4, 2 + rnd() * 3);
      }
      x.restore();
    } else if (kind === "oil") {
      const g = x.createRadialGradient(w / 2, h / 2, 6, w / 2, h / 2, 112);
      g.addColorStop(0, "rgba(8,8,10,0.75)");
      g.addColorStop(0.55, "rgba(14,12,10,0.38)");
      g.addColorStop(1, "rgba(14,12,10,0)");
      x.fillStyle = g; x.fillRect(0, 0, w, h);
    } else if (kind === "crack") {
      // Hairline organic branching tar-sealed asphalt cracks (no cartoon zigzag!)
      x.strokeStyle = "rgba(18,18,20,0.48)"; x.lineCap = "round";
      const branch = (px: number, py: number, ang: number, len: number, width: number, depth: number) => {
        x.lineWidth = width;
        x.beginPath(); x.moveTo(px, py);
        let cx = px, cy = py, a = ang;
        for (let s = 0; s < len; s++) {
          a += (rnd() - 0.5) * 0.65;
          cx += Math.cos(a) * 6; cy += Math.sin(a) * 6;
          x.lineTo(cx, cy);
          if (depth > 0 && s > 2 && rnd() < 0.22) branch(cx, cy, a + (rnd() < 0.5 ? 0.65 : -0.65), 6 + Math.floor(rnd() * 6), Math.max(0.8, width * 0.65), depth - 1);
        }
        x.stroke();
      };
      branch(24 + rnd() * 32, 90 + rnd() * 76, (rnd() - 0.5) * 0.5, 22, 2.2, 2);
      branch(60 + rnd() * 80, 110 + rnd() * 40, (rnd() - 0.5) * 1.1, 14, 1.5, 1);
    } else {
      // Feathered irregular bitumen repair patch (no sharp rectangular edge!)
      const px = w * 0.5, py = h * 0.5;
      const g = x.createRadialGradient(px, py, Math.min(w, h) * 0.14, px, py, Math.min(w, h) * 0.48);
      g.addColorStop(0, "rgba(32,33,36,0.72)");
      g.addColorStop(0.68, "rgba(36,37,40,0.48)");
      g.addColorStop(1, "rgba(36,37,40,0)");
      x.save(); x.beginPath();
      for (let i = 0; i < 20; i++) {
        const a = (i / 20) * Math.PI * 2;
        const rx = w * (0.34 + rnd() * 0.12), ry = h * (0.28 + rnd() * 0.14);
        const vx = px + Math.cos(a) * rx, vy = py + Math.sin(a) * ry;
        if (i === 0) x.moveTo(vx, vy); else x.lineTo(vx, vy);
      }
      x.closePath(); x.clip();
      x.fillStyle = g; x.fillRect(0, 0, w, h);
      for (let i = 0; i < 900; i++) {
        const sx = 18 + rnd() * (w - 36), sy = 18 + rnd() * (h - 36);
        const d = Math.hypot((sx - px) / (w * 0.45), (sy - py) / (h * 0.42));
        if (d > 1) continue;
        const a = (1 - d) * 0.28;
        x.fillStyle = rnd() < 0.5 ? `rgba(18,18,20,${a.toFixed(2)})` : `rgba(88,88,92,${(a * 0.7).toFixed(2)})`;
        x.fillRect(sx, sy, 2 + rnd() * 2, 2 + rnd() * 2);
      }
      x.restore();
    }
  }, true, false);
  return new THREE.MeshStandardMaterial({
    map: t, transparent: true, depthWrite: false,
    roughness: kind === "oil" ? 0.18 : kind === "patch" ? 0.65 : 0.96,
    metalness: kind === "oil" ? 0.2 : 0.0,
    polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -3,
  });
}

function makeDrainGrateTex(): THREE.CanvasTexture {
  return canvasTex(128, 256, (x, w, h) => {
    x.fillStyle = "#2b2a29"; x.fillRect(0, 0, w, h);
    x.strokeStyle = "#5d5852"; x.lineWidth = 8; x.strokeRect(4, 4, w - 8, h - 8);
    x.fillStyle = "#0a0b0c";
    for (let y = 18; y < h - 18; y += 22) x.fillRect(14, y, w - 28, 12);
    for (let i = 0; i < 220; i++) {
      x.fillStyle = rnd() < 0.5 ? "rgba(116,74,44,0.38)" : "rgba(136,118,92,0.32)";
      x.fillRect(rnd() * w, rnd() * h, 4, 4);
    }
  }, true, false);
}

/** Realistic painted Indian shop interior (shelves, colorful packets, display counter, ceiling tube light).
 *  Replaces pitch-black voids by day AND prevents nuclear white bloom slabs at night! */
function makeShopInteriorTex(variant: number, lit: boolean): { map: THREE.CanvasTexture; emissive: THREE.CanvasTexture } {
  const c = document.createElement("canvas"); c.width = 256; c.height = 192;
  const e = document.createElement("canvas"); e.width = 256; e.height = 192;
  const x = c.getContext("2d")!, ex = e.getContext("2d")!;
  ex.fillStyle = "#000000"; ex.fillRect(0, 0, 256, 192);
  // Warm realistic recessed Indian shop walls (muted cream/grey/brown, no neon rainbow pixels!)
  const wallTop = lit ? (variant % 2 === 0 ? "#665947" : "#555754") : "#2e2a25";
  const wallBot = lit ? "#2e271f" : "#181512";
  const bg = x.createLinearGradient(0, 0, 0, 192);
  bg.addColorStop(0, wallTop); bg.addColorStop(0.55, lit ? "#42382c" : "#221e1a"); bg.addColorStop(1, wallBot);
  x.fillStyle = bg; x.fillRect(0, 0, 256, 192);
  // Muted wood/metal shelving & natural neutral goods (cream sacks, cardboard, tins, brown jars, glass bottles)
  const palette = ["#9b8b72", "#7a6852", "#b3a68e", "#6c5d4d", "#8c745c", "#586058", "#8f5442", "#c2b8a3", "#4e565e"];
  for (let row = 0; row < 4; row++) {
    const sy = 42 + row * 26;
    x.fillStyle = "#3f3327"; x.fillRect(10, sy, 236, 3);
    x.fillStyle = "rgba(0,0,0,0.28)"; x.fillRect(10, sy + 3, 236, 4);
    for (let px = 14; px < 236; px += 12 + ((px * 7 + variant * 11 + row * 5) % 14)) {
      const h = 10 + ((px * 3 + row * 9 + variant * 5) % 11);
      const w = 8 + ((px + row) % 7);
      x.fillStyle = palette[(px + row * 3 + variant * 2) % palette.length];
      x.fillRect(px, sy - h, w, h);
      x.fillStyle = "rgba(0,0,0,0.22)"; x.fillRect(px + w - 2, sy - h, 2, h);
    }
  }
  // Subtle shop counter & glass showcase front
  x.fillStyle = variant % 2 === 0 ? "#695642" : "#52575c";
  x.fillRect(0, 134, 256, 58);
  x.fillStyle = "rgba(195,205,212,0.16)";
  x.fillRect(16, 142, 162, 22);
  x.strokeStyle = "rgba(25,22,18,0.4)"; x.lineWidth = 2; x.strokeRect(16, 142, 162, 22);
  // Subtle ambient shadow from shutter lintel across top
  const sh = x.createLinearGradient(0, 0, 0, 48);
  sh.addColorStop(0, "rgba(0,0,0,0.52)"); sh.addColorStop(1, "rgba(0,0,0,0)");
  x.fillStyle = sh; x.fillRect(0, 0, 256, 48);
  if (lit) {
    x.fillStyle = "#f2e6cc"; x.fillRect(68, 12, 120, 6);
    ex.fillStyle = "#f5dcb0"; ex.fillRect(68, 12, 120, 6);
    const eg = ex.createLinearGradient(0, 16, 0, 170);
    eg.addColorStop(0, "rgba(255,214,150,0.34)");
    eg.addColorStop(0.55, "rgba(255,198,125,0.10)");
    eg.addColorStop(1, "rgba(255,190,120,0.02)");
    ex.fillStyle = eg; ex.fillRect(0, 16, 256, 160);
  }
  const map = new THREE.CanvasTexture(c); map.colorSpace = THREE.SRGBColorSpace;
  const emissive = new THREE.CanvasTexture(e); emissive.colorSpace = THREE.SRGBColorSpace;
  return { map, emissive };
}

const SHOP_NAMES = [
  "SRI LAKSHMI STORES", "NEW CITY MEDICALS", "ANNAPOORNA TIFFIN", "ANNAI BAKERY",
  "BALAJI ELECTRICALS", "KUMAR HARDWARES", "SELVAM TEXTILES", "ROYAL TAILORS",
  "GANESH SWEETS", "SAKTHI AUTO SPARES", "STAR XEROX & PRINTS", "FRESH VEG MART",
  "MOBILE ZONE", "PHARMACY 24x7", "VISION OPTICALS", "RAJ CHAI & SNACKS",
  "SRI DEVI JEWELLERS", "CITY DENTAL CARE", "KAVERI BOOK SHOP", "METRO TYRES",
  "LAKSHMI MILK DEPOT", "OM MURUGAN AGENCIES", "NATIONAL CYCLES", "SRINIVASA HARDWARE",
];
const SIGN_COLORS = [
  ["#8c261f", "#f0ead8"], ["#1e4066", "#f0ede6"], ["#c29724", "#18191c"],
  ["#215232", "#edeae0"], ["#dfd7c8", "#1d2228"], ["#542c57", "#f0ebe1"],
  ["#b8571c", "#f4f0e6"], ["#1d2329", "#dec048"], ["#175960", "#eeebe2"],
];

function makeSignTex(name: string, bg: string, fg: string): THREE.CanvasTexture {
  return canvasTex(512, 128, (x, w, h) => {
    x.fillStyle = bg; x.fillRect(0, 0, w, h);
    x.strokeStyle = fg; x.globalAlpha = 0.6; x.lineWidth = 5; x.strokeRect(8, 8, w - 16, h - 16); x.globalAlpha = 1;
    for (let i = 0; i < 180; i++) {
      x.fillStyle = rnd() < 0.5 ? "rgba(0,0,0,0.07)" : "rgba(255,245,220,0.05)";
      x.fillRect(rnd() * w, rnd() * h, 6 + rnd() * 24, 4 + rnd() * 14);
    }
    x.fillStyle = fg; x.textAlign = "center"; x.textBaseline = "middle";
    let fs = 44; x.font = `bold ${fs}px Arial`;
    while (x.measureText(name).width > w - 48 && fs > 20) { fs -= 2; x.font = `bold ${fs}px Arial`; }
    x.fillText(name, w / 2, h / 2 + 2);
  }, true, false);
}

function makeShutterTex(tint: string): THREE.CanvasTexture {
  return canvasTex(128, 256, (x, w, h) => {
    x.fillStyle = tint; x.fillRect(0, 0, w, h);
    for (let y = 0; y < h; y += 8) {
      x.fillStyle = "rgba(0,0,0,0.22)"; x.fillRect(0, y, w, 2);
      x.fillStyle = "rgba(255,255,255,0.09)"; x.fillRect(0, y + 2, w, 2);
    }
    const g = x.createLinearGradient(0, h * 0.55, 0, h);
    g.addColorStop(0, "rgba(85,68,48,0)"); g.addColorStop(1, "rgba(85,68,48,0.48)");
    x.fillStyle = g; x.fillRect(0, 0, w, h);
  }, true, false);
}

function makeAcTex(): THREE.CanvasTexture {
  return canvasTex(128, 96, (x, w, h) => {
    x.fillStyle = "#c8c5bc"; x.fillRect(0, 0, w, h);
    x.strokeStyle = "#8a857c"; x.lineWidth = 4; x.strokeRect(2, 2, w - 4, h - 4);
    x.fillStyle = "#222426"; x.beginPath(); x.arc(46, 48, 32, 0, Math.PI * 2); x.fill();
    x.strokeStyle = "#6a6964"; x.lineWidth = 2;
    for (let r = 8; r <= 30; r += 6) { x.beginPath(); x.arc(46, 48, r, 0, Math.PI * 2); x.stroke(); }
    for (let y = 14; y < h - 14; y += 10) { x.fillStyle = "#7a766e"; x.fillRect(88, y, 28, 4); }
  }, true, false);
}

function makePosterTex(hue: number): THREE.CanvasTexture {
  return canvasTex(128, 176, (x, w, h) => {
    x.fillStyle = `hsl(${hue}, 32%, 64%)`; x.fillRect(0, 0, w, h);
    x.fillStyle = `hsl(${(hue + 140) % 360}, 40%, 30%)`; x.fillRect(8, 10, w - 16, 44);
    x.fillStyle = "#e8e2d8"; x.font = "bold 20px Arial"; x.textAlign = "center"; x.fillText("OFFER", w / 2, 40);
    x.fillStyle = "#24221f"; x.fillRect(16, 68, w - 32, 62);
    x.fillStyle = "#d8d0c0"; x.fillRect(24, 140, w - 48, 14);
    for (let i = 0; i < 60; i++) {
      x.fillStyle = "rgba(110,98,78,0.28)";
      x.fillRect(rnd() * w, rnd() * h, 4 + rnd() * 14, 3 + rnd() * 10);
    }
  }, true, false);
}

function addMesh(parent: THREE.Object3D, geo: THREE.BufferGeometry, mat: THREE.Material, x: number, y: number, z: number, sx = 1, sy = 1, sz = 1, rx = 0, ry = 0, rz = 0, shadow = true) {
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x, y, z); m.scale.set(sx, sy, sz); m.rotation.set(rx, ry, rz);
  m.castShadow = shadow; m.receiveShadow = true;
  m.userData.staticMerge = true;
  parent.add(m); return m;
}

/** Merge static meshes sharing the exact same material into 1 draw call each (slashes 1200+ draw calls -> ~40!). */
function mergeStaticByMaterial(root: THREE.Group) {
  root.updateMatrixWorld(true);
  const buckets = new Map<string, { mat: THREE.Material; cast: boolean; recv: boolean; geos: THREE.BufferGeometry[] }>();
  const toRemove: THREE.Mesh[] = [];
  root.traverse((o) => {
    const me = o as THREE.Mesh;
    if (!me.isMesh || !me.userData.staticMerge || Array.isArray(me.material)) return;
    const mat = me.material;
    const key = `${mat.uuid}|${me.castShadow ? 1 : 0}|${me.receiveShadow ? 1 : 0}`;
    let g = me.geometry.index ? me.geometry.toNonIndexed() : me.geometry.clone();
    g.applyMatrix4(me.matrixWorld);
    if (!g.attributes.normal) g.computeVertexNormals();
    if (!g.attributes.uv) g.setAttribute("uv", new THREE.BufferAttribute(new Float32Array((g.attributes.position.count) * 2), 2));
    // Keep standard attributes only so mergeGeometries never fails
    for (const attr of Object.keys(g.attributes)) {
      if (attr !== "position" && attr !== "normal" && attr !== "uv") g.deleteAttribute(attr);
    }
    const b = buckets.get(key) ?? { mat, cast: me.castShadow, recv: me.receiveShadow, geos: [] };
    b.geos.push(g);
    buckets.set(key, b);
    toRemove.push(me);
  });
  for (const me of toRemove) me.parent?.remove(me);
  const merged = new THREE.Group();
  merged.name = "HeroStaticMerged";
  for (const b of buckets.values()) {
    const mg = mergeGeometries(b.geos, false);
    if (!mg) continue;
    mg.computeBoundingSphere();
    const mm = new THREE.Mesh(mg, b.mat);
    mm.castShadow = b.cast; mm.receiveShadow = b.recv;
    mm.matrixAutoUpdate = false;
    merged.add(mm);
    b.geos.forEach((g) => g.dispose());
  }
  root.add(merged);
}

interface ScooterMats {
  paints: Map<number, THREE.MeshPhysicalMaterial>;
  tire: THREE.MeshStandardMaterial; rim: THREE.MeshStandardMaterial; seat: THREE.MeshStandardMaterial;
  chrome: THREE.MeshStandardMaterial; plastic: THREE.MeshStandardMaterial; tailM: THREE.MeshStandardMaterial;
  lampM: THREE.MeshStandardMaterial; torusTire: THREE.TorusGeometry;
  fg: THREE.CylinderGeometry; bodyGeo: THREE.CapsuleGeometry; apronGeo: THREE.CylinderGeometry;
  headGeo: THREE.SphereGeometry; lampGeo: THREE.SphereGeometry; seatGeo: THREE.CapsuleGeometry;
}
function makeScooterMats(): ScooterMats {
  const fg = new THREE.CylinderGeometry(0.255, 0.255, 0.14, 12, 1, true, -Math.PI * 0.42, Math.PI * 0.84);
  fg.rotateZ(Math.PI / 2); fg.rotateY(Math.PI / 2);
  const bodyGeo = new THREE.CapsuleGeometry(0.20, 0.56, 6, 10);
  bodyGeo.rotateZ(Math.PI / 2); bodyGeo.scale(1.0, 0.88, 0.92);
  const apronGeo = new THREE.CylinderGeometry(0.14, 0.21, 0.72, 10);
  apronGeo.scale(0.62, 1.0, 1.12);
  const seatGeo = new THREE.CapsuleGeometry(0.125, 0.48, 5, 8);
  seatGeo.rotateZ(Math.PI / 2); seatGeo.scale(1.0, 0.45, 1.05);
  return {
    paints: new Map(),
    tire: new THREE.MeshStandardMaterial({ color: 0x191a1c, roughness: 0.92, metalness: 0.0 }),
    rim: new THREE.MeshStandardMaterial({ color: 0xb5bbc2, roughness: 0.28, metalness: 0.85 }),
    seat: new THREE.MeshStandardMaterial({ color: 0x22201e, roughness: 0.88 }),
    chrome: new THREE.MeshStandardMaterial({ color: 0xc9ced4, roughness: 0.2, metalness: 0.92 }),
    plastic: new THREE.MeshStandardMaterial({ color: 0x202226, roughness: 0.72 }),
    tailM: new THREE.MeshStandardMaterial({ color: 0x8f1a18, roughness: 0.3 }),
    lampM: new THREE.MeshStandardMaterial({ color: 0xe6e4da, roughness: 0.2, metalness: 0.2 }),
    torusTire: new THREE.TorusGeometry(0.185, 0.055, 8, 16),
    fg, bodyGeo, apronGeo,
    headGeo: new THREE.SphereGeometry(0.125, 8, 7),
    lampGeo: new THREE.SphereGeometry(0.068, 7, 6),
    seatGeo,
  };
}
/** Sculpted commuter scooter sharing materials & geometries so mergeStaticByMaterial batches all scooters together. */
function buildSculptedScooter(parent: THREE.Group, x: number, z: number, ry: number, bodyHex: number, unitBox: THREE.BufferGeometry, unitCyl: THREE.BufferGeometry, sm: ScooterMats) {
  const g = new THREE.Group();
  g.position.set(x, HERO_KERB_H, z); g.rotation.y = ry;
  let paint = sm.paints.get(bodyHex);
  if (!paint) { paint = new THREE.MeshPhysicalMaterial({ color: bodyHex, roughness: 0.30, metalness: 0.45, clearcoat: 0.8 }); sm.paints.set(bodyHex, paint); }
  const { tire, rim, seat, chrome, plastic, tailM, lampM, torusTire, fg, bodyGeo, apronGeo, headGeo, lampGeo, seatGeo } = sm;
  for (const wx of [-0.62, 0.60]) {
    const t = new THREE.Mesh(torusTire, tire); t.position.set(wx, 0.24, 0); t.castShadow = true; t.userData.staticMerge = true; g.add(t);
    addMesh(g, unitCyl, rim, wx, 0.24, 0, 0.135, 0.045, 0.135, Math.PI / 2);
  }
  const fmg = new THREE.Mesh(fg, paint); fmg.position.set(0.60, 0.24, 0); fmg.userData.staticMerge = true; fmg.castShadow = true; g.add(fmg);
  addMesh(g, bodyGeo, paint, -0.34, 0.56, 0, 1, 1, 1, 0, 0, -0.08);
  addMesh(g, unitBox, plastic, 0.16, 0.30, 0, 0.46, 0.07, 0.34);
  addMesh(g, apronGeo, paint, 0.45, 0.65, 0, 1, 1, 1, 0, 0, 0.22);
  for (const fz of [-0.07, 0.07]) addMesh(g, unitCyl, chrome, 0.55, 0.46, fz, 0.018, 0.48, 0.018, 0, 0, 0.24);
  addMesh(g, headGeo, paint, 0.38, 1.03, 0, 0.85, 0.85, 1.25);
  addMesh(g, lampGeo, lampM, 0.47, 1.02, 0, 0.45, 0.85, 1.1, 0, 0, 0, false);
  addMesh(g, unitCyl, plastic, 0.36, 1.04, 0, 0.02, 0.68, 0.02, Math.PI / 2);
  for (const mz of [-0.30, 0.30]) {
    addMesh(g, unitCyl, chrome, 0.37, 1.13, mz * 0.85, 0.008, 0.18, 0.008, mz < 0 ? -0.25 : 0.25, 0, 0, false);
    addMesh(g, unitBox, plastic, 0.37, 1.22, mz, 0.025, 0.065, 0.095, 0, 0.18 * Math.sign(mz), 0, false);
  }
  addMesh(g, seatGeo, seat, -0.24, 0.77, 0);
  addMesh(g, unitCyl, chrome, -0.45, 0.30, 0.16, 0.045, 0.56, 0.045, 0, 0, Math.PI / 2 + 0.16);
  addMesh(g, unitBox, tailM, -0.78, 0.60, 0, 0.05, 0.08, 0.16, 0, 0, 0, false);
  addMesh(g, unitBox, lampM, -0.78, 0.44, 0, 0.02, 0.09, 0.16, 0, 0, 0, false);
  g.rotation.x = 0.08;
  parent.add(g);
}

export function buildHeroStreet(
  renderer: THREE.WebGLRenderer,
  scene: THREE.Scene,
  worldColliders: { cx: number; cz: number; hx: number; hz: number; h: number }[] = [],
): HeroStreetHandle {
  setSeed(2026);
  const group = new THREE.Group();
  group.name = "HeroStreet150m";
  scene.add(group);
  const tl = new THREE.TextureLoader();
  const maxAniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  const windowEmissiveMats: THREE.MeshStandardMaterial[] = [];
  const signEmissiveMats: THREE.MeshStandardMaterial[] = [];
  const shopEmissiveMats: THREE.MeshStandardMaterial[] = [];
  const bladeMatCache = new Map<string, THREE.MeshStandardMaterial>();

  const unitBox = new THREE.BoxGeometry(1, 1, 1);
  const unitCyl = new THREE.CylinderGeometry(1, 1, 1, 12);
  const unitCyl8 = new THREE.CylinderGeometry(1, 1, 1, 8);
  const contactTex = makeContactShadowTex();
  const contactMat = new THREE.MeshBasicMaterial({ map: contactTex, transparent: true, depthWrite: false, opacity: 0.72, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
  const addShadowDecal = (x: number, z: number, sx: number, sz: number, y = HERO_KERB_H + 0.008) => {
    const q = new THREE.Mesh(new THREE.PlaneGeometry(sx, sz), contactMat);
    q.rotation.x = -Math.PI / 2; q.position.set(x, y, z); q.renderOrder = 1; q.userData.staticMerge = true; group.add(q);
  };

  // ---------------- 1. ROAD PBR SURFACE (exact lanes untouched!) ----------------
  const roadLen = HERO_X1 - HERO_X0;
  const roadMid = (HERO_X0 + HERO_X1) * 0.5;
  const roadMat = makeHeroAsphaltMat(tl, maxAniso);
  const roadGeo = new THREE.PlaneGeometry(roadLen, HERO_HALF_ROAD * 2, 1, 1);
  roadGeo.rotateX(-Math.PI / 2);
  const ruv = roadGeo.attributes.uv;
  for (let i = 0; i < ruv.count; i++) ruv.setXY(i, ruv.getX(i) * (roadLen / 4.2), ruv.getY(i) * ((HERO_HALF_ROAD * 2) / 4.2));
  const roadMesh = new THREE.Mesh(roadGeo, roadMat);
  roadMesh.position.set(roadMid, 0.005, 0);
  roadMesh.receiveShadow = true;
  group.add(roadMesh);

  // Textured worn/faded chipped lane paint
  const fadedWhiteMat = new THREE.MeshStandardMaterial({
    map: makeFadedPaintTex("#ccc5b0"), transparent: true, opacity: 0.62, roughness: 0.88, metalness: 0.0,
    polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
  });
  const fadedYellowMat = new THREE.MeshStandardMaterial({
    map: makeFadedPaintTex("#b88e28"), transparent: true, opacity: 0.64, roughness: 0.88, metalness: 0.0,
    polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
  });
  for (const [s0, s1] of [[HERO_X0, -133], [-107, HERO_X1]]) {
    for (let x = s0 + 0.5; x < s1 - 1; x += 2.2) {
      if (rnd() < 0.08) continue;
      const segLen = 2.0 + rnd() * 0.25;
      for (const dz of [-0.18, 0.18]) {
        addMesh(group, new THREE.PlaneGeometry(segLen, 0.11), fadedYellowMat, x + segLen / 2, 0.015, dz, 1, 1, 1, -Math.PI / 2, 0, 0, false);
      }
    }
    for (let x = s0 + 2; x < s1 - 4; x += 9) {
      for (const dz of [-3.5, 3.5]) {
        if (rnd() < 0.11) continue;
        addMesh(group, new THREE.PlaneGeometry(2.6 + rnd() * 0.5, 0.11), fadedWhiteMat, x, 0.015, dz, 1, 1, 1, -Math.PI / 2, 0, 0, false);
      }
    }
  }

  // Potholes, patches, oil stains, tar cracks (visual decals only)
  const patchMat = makeRoadDecalMat("patch");
  const oilMat = makeRoadDecalMat("oil");
  const crackMat = makeRoadDecalMat("crack");
  const holeMat = makeRoadDecalMat("pothole");
  for (let i = 0; i < 20; i++) {
    const x = HERO_X0 + 6 + rnd() * (roadLen - 12);
    if (Math.abs(x + 120) < 12) continue;
    const z = (rnd() - 0.5) * 12.2;
    const kind = i < 5 ? patchMat : i < 11 ? crackMat : i < 16 ? oilMat : holeMat;
    const sx = i < 5 ? 3.8 + rnd() * 4.5 : i < 11 ? 2.4 + rnd() * 2.0 : i < 16 ? 1.6 + rnd() * 1.2 : 0.8 + rnd() * 0.55;
    const sz = i < 5 ? 2.2 + rnd() * 2.4 : i < 11 ? 1.5 + rnd() * 1.0 : i < 16 ? 1.1 + rnd() * 0.8 : 0.58 + rnd() * 0.35;
    const dm = addMesh(group, new THREE.PlaneGeometry(sx, sz), kind, x, 0.014, z, 1, 1, 1, -Math.PI / 2, 0, (rnd() - 0.5) * 0.6, false);
    dm.renderOrder = 1;
  }

  // ---------------- 2. KERBS, DRAINS & PBR FOOTPATHS ----------------
  const pavMat = makeHeroPavingMat(tl, maxAniso);
  const kerbBlack = new THREE.MeshStandardMaterial({ color: 0x242320, roughness: 0.9, metalness: 0.0 });
  const kerbYellow = new THREE.MeshStandardMaterial({ color: 0xba952c, roughness: 0.88, metalness: 0.0 });
  const kerbBare = new THREE.MeshStandardMaterial({ color: 0x827b6e, roughness: 0.95, metalness: 0.0 });
  const drainMat = new THREE.MeshStandardMaterial({ map: makeDrainGrateTex(), roughness: 0.78, metalness: 0.55, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -3 });

  for (const sgn of [-1, 1] as const) {
    for (const [s0, s1] of [[HERO_X0, -131.5], [-108.5, HERO_X1]]) {
      const len = s1 - s0, mid = (s0 + s1) * 0.5;
      const pGeo = new THREE.BoxGeometry(len, HERO_KERB_H + 0.008, HERO_WALK - 0.22);
      const puv = pGeo.attributes.uv, ppos = pGeo.attributes.position;
      for (let i = 0; i < ppos.count; i++) puv.setXY(i, (ppos.getX(i) + mid) / 2.2, (ppos.getZ(i) + sgn * 9.36) / 2.2);
      addMesh(group, pGeo, pavMat, mid, (HERO_KERB_H + 0.008) / 2, sgn * (HERO_HALF_ROAD + 0.22 + (HERO_WALK - 0.22) * 0.5));

      let kx = s0, idx = 0;
      while (kx < s1) {
        const kw = Math.min(s1 - kx, 0.95 + rnd() * 0.15);
        const chipped = rnd() < 0.18;
        const km = chipped ? kerbBare : (idx % 2 === 0 ? kerbBlack : kerbYellow);
        const kh = HERO_KERB_H + (chipped ? -0.025 : 0.018);
        // Inner face strictly flush at |z| = 7.50 m (matches city/network.ts HALF collision edge!)
        addMesh(group, unitBox, km, kx + kw * 0.5, kh * 0.5, sgn * (HERO_HALF_ROAD + 0.115), kw - 0.02, kh, 0.22, 0, 0, chipped ? (rnd() - 0.5) * 0.03 : 0);
        kx += kw; idx++;
      }

      for (let dx = s0 + 9; dx < s1 - 5; dx += 18 + rnd() * 3) {
        addMesh(group, new THREE.PlaneGeometry(0.68, 1.05), drainMat, dx, 0.017, sgn * (HERO_HALF_ROAD - 0.36), 1, 1, 1, -Math.PI / 2, Math.PI / 2, 0, false);
      }
    }
  }

  // ---------------- 3. HERO 2-5 STOREY INDIAN BUILDINGS (zero plain boxes, realistic shop interiors!) ----------------
  const plasterClean = makePlasterWallMat(tl, maxAniso, false);
  const plasterDmg = makePlasterWallMat(tl, maxAniso, true);
  const wallTints = [0xe4d7be, 0xdcb88e, 0xd8c3b2, 0xc7ced1, 0xddd9ce, 0xcbd1c0, 0xd6a888, 0xb8c2c7, 0xd9cbb0, 0xe1d0b2];
  const trimMat = new THREE.MeshStandardMaterial({ color: 0xbcb6aa, roughness: 0.92, metalness: 0.0 });
  const darkMetal = new THREE.MeshStandardMaterial({ color: 0x26282b, roughness: 0.52, metalness: 0.68 });
  const rustMetal = new THREE.MeshStandardMaterial({ color: 0x5c412e, roughness: 0.85, metalness: 0.45 });
  const glassDark = new THREE.MeshStandardMaterial({ color: 0x24313b, roughness: 0.08, metalness: 0.45, envMapIntensity: 1.25 });
  const tankBlack = new THREE.MeshStandardMaterial({ color: 0x1e2022, roughness: 0.58, metalness: 0.05 });
  const tankBlue = new THREE.MeshStandardMaterial({ color: 0x23527c, roughness: 0.55, metalness: 0.05 });
  const acMat = new THREE.MeshStandardMaterial({ map: makeAcTex(), roughness: 0.72, metalness: 0.25 });
  const posterMats = [18, 52, 195, 338].map((h) => new THREE.MeshStandardMaterial({ map: makePosterTex(h), roughness: 0.92 }));
  const shutterMats = ["#6c757d", "#415d75", "#4c6a55", "#7a6354", "#8a857a"].map((c) => new THREE.MeshStandardMaterial({ map: makeShutterTex(c), roughness: 0.66, metalness: 0.55 }));
  const litColors = [0xffcf82, 0xffe4b0, 0xd6e6ff, 0xffb960];
  const shopIntMats = [0, 1, 2, 3].map((v) => {
    const t = makeShopInteriorTex(v, v < 3);
    const m = new THREE.MeshStandardMaterial({
      map: t.map, emissiveMap: t.emissive, emissive: v < 3 ? 0xffdfa8 : 0x000000, emissiveIntensity: 0, roughness: 0.85,
    });
    if (v < 3) shopEmissiveMats.push(m);
    return m;
  });
  const awningMats = [0x244c6e, 0x8d2d25, 0x2c6140, 0xb87e22, 0x6b7075].map((c, idx) =>
    new THREE.MeshStandardMaterial({ color: c, roughness: 0.86, metalness: idx % 2 === 0 ? 0.35 : 0.0 }));
  const potMat = new THREE.MeshStandardMaterial({ color: 0x9c5534, roughness: 0.9 });
  const plantMat = new THREE.MeshStandardMaterial({ color: 0x3b5d34, roughness: 0.88 });
  const winLitMats = litColors.map((c) => {
    const m = new THREE.MeshStandardMaterial({ color: 0x3b4146, emissive: c, emissiveIntensity: 0, roughness: 0.12, metalness: 0.4 });
    windowEmissiveMats.push(m); return m;
  });
  const wallMatsPool = wallTints.flatMap((t) => [false, true].map((dmg) => {
    const m = (dmg ? plasterDmg : plasterClean).clone();
    m.color.setHex(t);
    return m;
  }));

  // Shuffle shop names deck so adjacent shops never repeat identically!
  const shopDeck = SHOP_NAMES.slice();
  for (let i = shopDeck.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [shopDeck[i], shopDeck[j]] = [shopDeck[j], shopDeck[i]]; }
  let shopCursor = 0;
  const nextShopName = () => shopDeck[shopCursor++ % shopDeck.length];

  const buildHeroBuilding = (xMid: number, frontZ: number, facing: 1 | -1, width: number, depth: number) => {
    const bg = new THREE.Group();
    const GF = 4.1, FL = 3.25;
    const floors = 2 + Math.floor(rnd() * 3.9);
    const H = GF + (floors - 1) * FL;
    const baseMat = wallMatsPool[Math.floor(rnd() * wallMatsPool.length)];
    const centerZ = frontZ - facing * (depth * 0.5);
    addMesh(bg, unitBox, baseMat, xMid, H * 0.5, centerZ, width, H, depth);

    // Concrete plinth, roof parapet & horizontal cornice bands
    addMesh(bg, unitBox, trimMat, xMid, 0.22, centerZ, width + 0.08, 0.44, depth + 0.08);
    addMesh(bg, unitBox, trimMat, xMid, H + 0.45, frontZ - facing * 0.14, width + 0.26, 0.9, 0.28);
    addMesh(bg, unitBox, trimMat, xMid, H + 0.45, frontZ - facing * (depth - 0.14), width + 0.26, 0.9, 0.28);
    addMesh(bg, unitBox, trimMat, xMid - width / 2 + 0.14, H + 0.45, centerZ, 0.28, 0.9, depth);
    addMesh(bg, unitBox, trimMat, xMid + width / 2 - 0.14, H + 0.45, centerZ, 0.28, 0.9, depth);
    for (let fl = 1; fl < floors; fl++) {
      addMesh(bg, unitBox, trimMat, xMid, GF + (fl - 1) * FL, frontZ + facing * 0.14, width + 0.14, 0.18, 0.34);
    }

    // Ground floor Indian shops
    const nShops = Math.max(1, Math.round(width / 4.4));
    const sw = width / nShops;
    for (let s = 0; s < nShops; s++) {
      const sx = xMid - width * 0.5 + sw * (s + 0.5);
      // Detailed painted shop interior with shelves, counter & subtle tube light (NOT a flat black or white slab!)
      const intMat = shopIntMats[Math.floor(rnd() * shopIntMats.length)];
      addMesh(bg, unitBox, intMat, sx, 1.5, frontZ + facing * 0.02, sw - 0.45, 2.75, 0.06, 0, 0, 0, false);

      // Rolling shutter (some fully down, most half-open)
      const shutMat = shutterMats[Math.floor(rnd() * shutterMats.length)];
      const closedFrac = rnd() < 0.25 ? 0.96 : 0.22 + rnd() * 0.28;
      const shH = 2.68 * closedFrac;
      addMesh(bg, unitBox, shutMat, sx, 2.84 - shH * 0.5, frontZ + facing * 0.09, sw - 0.42, shH, 0.05, 0, 0, 0, false);

      // Unique generic signboard
      const name = nextShopName();
      const [bgCol, fgCol] = SIGN_COLORS[Math.floor(rnd() * SIGN_COLORS.length)];
      const sTex = makeSignTex(name, bgCol, fgCol);
      const sMat = new THREE.MeshStandardMaterial({ map: sTex, emissiveMap: sTex, emissive: 0xffeed0, emissiveIntensity: 0, roughness: 0.68 });
      signEmissiveMats.push(sMat);
      addMesh(bg, unitBox, sMat, sx, 3.45, frontZ + facing * 0.16, sw - 0.24, 0.88, 0.08);

      // Awning
      if (rnd() < 0.72) {
        const awMat = awningMats[Math.floor(rnd() * awningMats.length)];
        addMesh(bg, unitBox, awMat, sx, 2.74, frontZ + facing * 0.76, sw - 0.16, 0.06, 1.38, facing * 0.28);
        for (const side of [-1, 1]) {
          addMesh(bg, unitBox, rustMetal, sx + side * (sw * 0.42), 2.48, frontZ + facing * 0.55, 0.04, 0.04, 1.1, facing * -0.45);
        }
      }

      // Blade sign tucked cleanly at the edge (material cached by colour for draw-call batching)
      if (rnd() < 0.24) {
        let bMat = bladeMatCache.get(bgCol);
        if (!bMat) {
          bMat = new THREE.MeshStandardMaterial({ color: bgCol, emissive: bgCol, emissiveIntensity: 0, roughness: 0.62 });
          bladeMatCache.set(bgCol, bMat);
          signEmissiveMats.push(bMat);
        }
        addMesh(bg, unitBox, bMat, sx + sw * 0.49, 3.45, frontZ + facing * 0.48, 0.07, 0.66, 0.48);
      }

      if (rnd() < 0.42) {
        addMesh(bg, unitBox, posterMats[Math.floor(rnd() * posterMats.length)], sx - sw * 0.47, 1.25 + rnd() * 0.5, frontZ + facing * 0.08, 0.48, 0.68, 0.02, 0, 0, (rnd() - 0.5) * 0.05, false);
      }
    }

    // Upper floors: inset windows, chhajjas, grilles, balconies, AC units
    const nBays = Math.max(2, Math.floor(width / 3.1));
    const bw = width / nBays;
    for (let fl = 1; fl < floors; fl++) {
      const yBase = GF + (fl - 1) * FL, yWin = yBase + 1.52;
      const hasBalcony = rnd() < 0.55 && fl <= 4;
      for (let b = 0; b < nBays; b++) {
        const bx = xMid - width * 0.5 + bw * (b + 0.5);
        addMesh(bg, unitBox, trimMat, bx, yWin + 0.72, frontZ + facing * 0.09, 1.52, 0.14, 0.22);
        addMesh(bg, unitBox, trimMat, bx, yWin - 0.74, frontZ + facing * 0.12, 1.58, 0.12, 0.28);
        addMesh(bg, unitBox, trimMat, bx - 0.7, yWin, frontZ + facing * 0.08, 0.12, 1.48, 0.2);
        addMesh(bg, unitBox, trimMat, bx + 0.7, yWin, frontZ + facing * 0.08, 0.12, 1.48, 0.2);
        addMesh(bg, unitBox, trimMat, bx, yWin + 0.88, frontZ + facing * 0.34, 1.78, 0.10, 0.66, facing * 0.08);
        const isLit = rnd() < 0.34;
        addMesh(bg, unitBox, isLit ? winLitMats[Math.floor(rnd() * winLitMats.length)] : glassDark, bx, yWin, frontZ - facing * 0.01, 1.28, 1.34, 0.06, 0, 0, 0, false);
        for (const gx of [-0.42, -0.14, 0.14, 0.42]) addMesh(bg, unitBox, darkMetal, bx + gx, yWin, frontZ + facing * 0.08, 0.025, 1.34, 0.025, 0, 0, 0, false);
        for (const gy of [-0.34, 0.0, 0.34]) addMesh(bg, unitBox, darkMetal, bx, yWin + gy, frontZ + facing * 0.08, 1.28, 0.025, 0.025, 0, 0, 0, false);
        if (rnd() < 0.38) {
          const ax = bx + (rnd() < 0.5 ? -0.95 : 0.95);
          addMesh(bg, unitBox, acMat, ax, yWin - 0.35, frontZ + facing * 0.24, 0.72, 0.52, 0.32);
          addMesh(bg, unitBox, rustMetal, ax - 0.28, yWin - 0.63, frontZ + facing * 0.22, 0.05, 0.05, 0.42);
          addMesh(bg, unitBox, rustMetal, ax + 0.28, yWin - 0.63, frontZ + facing * 0.22, 0.05, 0.05, 0.42);
        }
      }
      if (hasBalcony) {
        const bSpan = Math.min(width - 0.8, 3.2 + rnd() * (width * 0.45));
        const bx = xMid + (rnd() - 0.5) * (width - bSpan - 0.4);
        addMesh(bg, unitBox, trimMat, bx, yBase + 0.08, frontZ + facing * 0.58, bSpan, 0.14, 1.15);
        addMesh(bg, unitBox, darkMetal, bx, yBase + 1.02, frontZ + facing * 1.12, bSpan, 0.05, 0.05);
        addMesh(bg, unitBox, darkMetal, bx, yBase + 0.25, frontZ + facing * 1.12, bSpan, 0.04, 0.04);
        for (let rx = -bSpan / 2 + 0.1; rx <= bSpan / 2 - 0.1; rx += 0.26) {
          addMesh(bg, unitBox, darkMetal, bx + rx, yBase + 0.62, frontZ + facing * 1.12, 0.025, 0.82, 0.025, 0, 0, 0, false);
        }
        if (rnd() < 0.55) {
          const px = bx + (rnd() - 0.5) * (bSpan - 0.8);
          addMesh(bg, unitCyl8, potMat, px, yBase + 0.28, frontZ + facing * 0.78, 0.16, 0.26, 0.16);
          addMesh(bg, unitCyl8, plantMat, px, yBase + 0.52, frontZ + facing * 0.78, 0.22, 0.34, 0.22);
        }
      }
    }

    // Rooftop water tanks, stairwell mumty & satellite dish
    const nTanks = 1 + Math.floor(rnd() * 2.5);
    for (let t = 0; t < nTanks; t++) {
      const tx = xMid + (rnd() - 0.5) * (width - 2.4), tz = frontZ - facing * (2.0 + rnd() * (depth * 0.45));
      const tm = rnd() < 0.7 ? tankBlack : tankBlue;
      addMesh(bg, unitBox, trimMat, tx, H + 0.35, tz, 1.35, 0.7, 1.35);
      addMesh(bg, unitCyl, tm, tx, H + 1.35, tz, 0.58, 1.35, 0.58);
      addMesh(bg, unitCyl, tm, tx, H + 2.04, tz, 0.22, 0.14, 0.22);
    }
    if (rnd() < 0.65) addMesh(bg, unitBox, baseMat, xMid + (rnd() - 0.5) * (width - 4.5), H + 1.4, centerZ - facing * 1.5, 2.8, 2.8, 3.0);
    if (rnd() < 0.7) {
      const dx = xMid + (rnd() - 0.5) * (width - 2), dz = frontZ - facing * 1.4;
      addMesh(bg, unitCyl8, darkMetal, dx, H + 1.15, dz, 0.04, 0.8, 0.04);
      addMesh(bg, new THREE.SphereGeometry(0.45, 10, 6, 0, Math.PI * 2, 0, 1.1), trimMat, dx, H + 1.55, dz, 1, 1, 1, 0.8, rnd() * 6.28, 0, false);
    }
    group.add(bg);
  };

  for (const sgn of [-1, 1] as const) {
    for (const [s0, s1] of [[HERO_X0, -132], [-108, HERO_X1]]) {
      let x = s0 + 0.5;
      while (x < s1 - 5.5) {
        const w = Math.min(s1 - x, 8.2 + rnd() * 5.6);
        const depth = 13 + rnd() * 6;
        const frontZ = sgn * (HERO_HALF_ROAD + HERO_WALK + 0.35 + rnd() * 0.65);
        buildHeroBuilding(x + w * 0.5, frontZ, sgn > 0 ? -1 : 1, w - 0.18, depth);
        x += w + (rnd() < 0.15 ? 0.9 : 0.2);
      }
    }
  }

  // ---------------- 4. ELECTRIC POLES + SAGGING CATENARY OVERHEAD WIRES + NIGHT LAMP POOLS ----------------
  const poleMat = new THREE.MeshStandardMaterial({ color: 0x76726a, roughness: 0.94, metalness: 0.05 });
  const wireMat = new THREE.MeshStandardMaterial({ color: 0x18191b, roughness: 0.65, metalness: 0.4 });
  const insMat = new THREE.MeshStandardMaterial({ color: 0xd0cac0, roughness: 0.35, metalness: 0.1 });
  const poolTex = canvasTex(128, 128, (x, w, h) => {
    const g = x.createRadialGradient(w / 2, h / 2, 2, w / 2, h / 2, w / 2);
    g.addColorStop(0, "rgba(255,204,132,0.52)"); g.addColorStop(0.5, "rgba(255,188,110,0.18)"); g.addColorStop(1, "rgba(255,180,100,0)");
    x.fillStyle = g; x.fillRect(0, 0, w, h);
  }, false, false);
  const poolMat = new THREE.MeshBasicMaterial({ map: poolTex, transparent: true, opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
  const poleGeo = new THREE.CylinderGeometry(0.11, 0.17, 8.4, 8);
  for (const sgn of [-1, 1] as const) {
    const pts: THREE.Vector3[] = [];
    for (const [s0, s1] of [[HERO_X0 + 4, -133], [-107, HERO_X1 - 4]]) {
      for (let px = s0; px <= s1; px += 26) {
        const pz = sgn * (HERO_HALF_ROAD + 0.62);
        addMesh(group, poleGeo, poleMat, px, HERO_KERB_H + 4.2, pz);
        addMesh(group, unitBox, darkMetal, px, 7.65, pz, 0.12, 0.12, 1.55);
        addMesh(group, unitBox, darkMetal, px, 6.85, pz, 0.10, 0.10, 1.15);
        for (const iz of [-0.62, 0, 0.62]) addMesh(group, unitCyl8, insMat, px, 7.8, pz + iz, 0.07, 0.18, 0.07, 0, 0, 0, false);
        pts.push(new THREE.Vector3(px, 7.8, pz));
        addShadowDecal(px, pz, 1.2, 1.2);
        // Subtle warm sodium streetlamp pool on asphalt under pole at night
        const pq = new THREE.Mesh(new THREE.PlaneGeometry(18, 14), poolMat);
        pq.rotation.x = -Math.PI / 2; pq.position.set(px, 0.02, sgn * 4.4); pq.renderOrder = 2; pq.userData.staticMerge = true; group.add(pq);
      }
      for (let i = 0; i < pts.length - 1; i++) {
        const a = pts[i], b = pts[i + 1];
        if (Math.abs(b.x - a.x) > 40) continue;
        const strands: [number, number, number, number][] = [
          [-0.62, 0, 0.58, 0.022], [0, 0, 0.65, 0.022], [0.62, 0, 0.55, 0.022],
          [-0.45, -0.95, 0.92, 0.030], [0.35, -1.05, 1.12, 0.024],
        ];
        for (const [oz, oy, sag, rad] of strands) {
          const p0 = new THREE.Vector3(a.x, a.y + oy, a.z + oz);
          const p1 = new THREE.Vector3((a.x + b.x) * 0.5, a.y + oy - sag, (a.z + b.z) * 0.5 + oz + (rnd() - 0.5) * 0.15);
          const p2 = new THREE.Vector3(b.x, b.y + oy, b.z + oz);
          const wm = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3([p0, p1, p2]), 12, rad, 4, false), wireMat);
          wm.castShadow = false; wm.receiveShadow = false; wm.userData.staticMerge = true; group.add(wm);
        }
      }
      pts.length = 0;
    }
  }
  // Transformer box on north pole + thin conduit drop cables & kerbside dust drift strips
  addMesh(group, unitBox, new THREE.MeshStandardMaterial({ color: 0x455259, roughness: 0.72, metalness: 0.55 }), -162, 4.6, -(HERO_HALF_ROAD + 0.95), 1.05, 1.1, 0.78);
  for (const iz of [-0.32, 0, 0.32]) {
    addMesh(group, unitCyl8, insMat, -162, 5.26, -(HERO_HALF_ROAD + 0.95) + iz, 0.055, 0.22, 0.055, 0, 0, 0, false);
    addMesh(group, unitCyl8, wireMat, -162, 6.45, -(HERO_HALF_ROAD + 0.85) + iz, 0.015, 2.35, 0.015, 0.14, 0, 0, false);
  }
  // Subtle sandy kerbside dust drift strips (soft blend between road and black-yellow kerb)
  const sandTex = canvasTex(256, 32, (x, w, h) => {
    const g = x.createLinearGradient(0, 0, 0, h);
    g.addColorStop(0, "rgba(130,114,88,0.58)"); g.addColorStop(0.55, "rgba(130,114,88,0.22)"); g.addColorStop(1, "rgba(130,114,88,0)");
    x.fillStyle = g; x.fillRect(0, 0, w, h);
  }, true, true);
  const sandMat = new THREE.MeshStandardMaterial({ map: sandTex, transparent: true, depthWrite: false, roughness: 0.98, polygonOffset: true, polygonOffsetFactor: -2 });
  for (const sgn of [-1, 1] as const) {
    for (const [s0, s1] of [[HERO_X0, -132], [-108, HERO_X1]]) {
      const len = s1 - s0;
      const sg = new THREE.PlaneGeometry(len, 1.1);
      addMesh(group, sg, sandMat, (s0 + s1) * 0.5, 0.012, sgn * (HERO_HALF_ROAD - 0.54), 1, 1, 1, -Math.PI / 2, 0, sgn > 0 ? Math.PI : 0, false);
    }
  }
  // Layered lush neem/rain trees along hero footpath (replaces sparse flat look near foreground)
  const heroBarkMat = new THREE.MeshStandardMaterial({ color: 0x4b3d2e, roughness: 0.96 });
  const leafTex = canvasTex(256, 256, (x) => {
    x.clearRect(0, 0, 256, 256);
    for (let i = 0; i < 650; i++) {
      const a = rnd() * 6.28, rr = Math.pow(rnd(), 0.65) * 108, px = 128 + Math.cos(a) * rr, py = 128 + Math.sin(a) * rr * 0.85;
      const g = (68 + rnd() * 58) | 0; // authentic dusty olive-neem green (not cartoon emerald!)
      x.save(); x.translate(px, py); x.rotate(rnd() * 6.28);
      x.fillStyle = `rgb(${(g * 0.72) | 0},${g},${(g * 0.44) | 0})`;
      x.beginPath(); x.ellipse(0, 0, 7 + rnd() * 5, 3 + rnd() * 2, 0, 0, 7); x.fill(); x.restore();
    }
  }, true, false);
  const heroLeafMat = new THREE.MeshStandardMaterial({ map: leafTex, alphaTest: 0.42, side: THREE.DoubleSide, roughness: 0.88 });
  // Gentle breeze sway animated by WEATHER_TIME
  heroLeafMat.onBeforeCompile = (shader) => {
    shader.uniforms.uTime = WEATHER_TIME;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nuniform float uTime;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\n{ vec4 wp = modelMatrix * vec4(transformed, 1.0); float sway = sin(uTime * 1.45 + wp.x * 0.35 + wp.z * 0.28) * 0.085; transformed.x += sway * (0.4 + 0.6 * uv.y); transformed.z += sway * 0.45; }");
  };
  heroLeafMat.customProgramCacheKey = () => "hero_leaf_wind_v1";
  // Bus-stop route map / civic ad board panel on the north footpath (blends shelter glass visually, zero collider)
  const stopTex = canvasTex(512, 224, (x, w, h) => {
    x.fillStyle = "#e6e2d8"; x.fillRect(0, 0, w, h);
    x.fillStyle = "#1d436f"; x.fillRect(0, 0, w, 46);
    x.fillStyle = "#f4f2ec"; x.font = "bold 24px Arial"; x.fillText("MARINA AVE · BUS STOP 14", 18, 31);
    x.fillStyle = "#3a454f"; x.fillRect(18, 66, 210, 134);
    x.strokeStyle = "#e0b52a"; x.lineWidth = 4; x.beginPath(); x.moveTo(30, 135); x.lineTo(215, 135); x.stroke();
    x.fillStyle = "#222426"; x.font = "bold 18px Arial"; x.fillText("ROUTES: 21G · 5C · 12B", 246, 94);
    x.fillStyle = "#565a5e"; x.font = "15px Arial"; x.fillText("Central Station · 12 min", 246, 126); x.fillText("Banyan Circle · 8 min", 246, 152); x.fillText("IT Corridor · 22 min", 246, 178);
  }, true, false);
  const stopBoardMat = new THREE.MeshStandardMaterial({ map: stopTex, roughness: 0.72 });
  // Snap board flush inside the actual procedural bus shelter back glass (avoiding blue sign pole overlap!)
  const heroShelter = worldColliders.find((c) => c.cx > HERO_X0 && c.cx < HERO_X1 && Math.abs(c.cz + 10.05) < 1.2 && Math.abs(c.hx - 2.1) < 0.08 && Math.abs(c.h - 2.6) < 0.1);
  if (heroShelter) {
    addMesh(group, unitBox, stopBoardMat, heroShelter.cx + 0.05, HERO_KERB_H + 1.38, heroShelter.cz - 0.80, 3.6, 1.48, 0.05, 0, 0, 0, false);
  } else {
    addMesh(group, unitBox, stopBoardMat, -168.0, HERO_KERB_H + 1.38, -10.82, 3.6, 1.48, 0.05, 0, 0, 0, false);
  }
  const addHeroTree = (tx: number, sgn: 1 | -1, sc: number) => {
    const tz = sgn * 9.85;
    addMesh(group, unitCyl8, heroBarkMat, tx, HERO_KERB_H + 2.3 * sc, tz, 0.22 * sc, 4.6 * sc, 0.22 * sc, (rnd() - 0.5) * 0.08, 0, (rnd() - 0.5) * 0.08);
    // 3 angled main limbs + 16 soft olive-leaf spray cards
    for (let b = 0; b < 3; b++) {
      const ang = (b / 3) * 6.28 + rnd() * 0.6;
      addMesh(group, unitCyl8, heroBarkMat, tx + Math.cos(ang) * 0.7 * sc, HERO_KERB_H + 4.3 * sc, tz + Math.sin(ang) * 0.7 * sc, 0.09 * sc, 2.2 * sc, 0.09 * sc, Math.sin(ang) * 0.65, 0, -Math.cos(ang) * 0.65);
    }
    for (let k = 0; k < 16; k++) {
      const a = rnd() * 6.28, r = (0.3 + rnd() * 1.9) * sc, h = HERO_KERB_H + (4.2 + rnd() * 2.4) * sc, s = (1.6 + rnd() * 1.1) * sc;
      addMesh(group, new THREE.PlaneGeometry(s, s * 0.85), heroLeafMat, tx + Math.cos(a) * r, h, tz + Math.sin(a) * r, 1, 1, 1, (rnd() - 0.5) * 1.3, rnd() * 6.28, (rnd() - 0.5) * 0.8, true);
    }
    addShadowDecal(tx, tz, 3.8 * sc, 3.4 * sc);
  };
  addHeroTree(-198, -1, 0.95);
  addHeroTree(-141, 1, 1.02);
  addHeroTree(-80, -1, 0.92);

  // ---------------- 5. TEA STALL, PRODUCE CART, SCULPTED SCOOTERS, BARRICADES & LITTER ----------------
  const woodMat = new THREE.MeshStandardMaterial({ color: 0x6b4b32, roughness: 0.9 });
  const tarpBlue = new THREE.MeshStandardMaterial({ color: 0x265480, roughness: 0.82, side: THREE.DoubleSide });
  const tarpOrange = new THREE.MeshStandardMaterial({ color: 0xa85525, roughness: 0.84, side: THREE.DoubleSide });
  const steelMat = new THREE.MeshStandardMaterial({ color: 0xbac0c4, roughness: 0.25, metalness: 0.88 });
  const jarMats = [0xc48b2d, 0x8f2b22, 0xd8d2c0].map((c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.4 }));
  const stoolMats = [new THREE.MeshStandardMaterial({ color: 0x9b2d26, roughness: 0.5 }), new THREE.MeshStandardMaterial({ color: 0x265480, roughness: 0.5 })];
  const addTeaStall = (x: number, sgn: 1 | -1) => {
    const z = sgn * 9.55, y0 = HERO_KERB_H;
    addMesh(group, unitBox, woodMat, x, y0 + 0.48, z, 2.2, 0.96, 0.95);
    addMesh(group, unitBox, steelMat, x - 0.5, y0 + 1.05, z, 0.34, 0.28, 0.34);
    for (let j = 0; j < 4; j++) addMesh(group, unitCyl8, jarMats[j % 3], x + 0.1 + j * 0.24, y0 + 1.08, z + 0.15, 0.08, 0.2, 0.08);
    for (const dx of [-1.15, 1.15]) for (const dz of [-0.65, 0.65]) addMesh(group, unitCyl8, woodMat, x + dx, y0 + 1.15, z + dz, 0.035, 2.3, 0.035);
    addMesh(group, new THREE.PlaneGeometry(2.8, 2.0), sgn < 0 ? tarpBlue : tarpOrange, x, y0 + 2.32, z - sgn * 0.1, 1, 1, 1, -Math.PI / 2 + sgn * 0.18, 0, 0);
    for (const [si, sx] of [[-0.6, 0], [0.55, 1]] as const) addMesh(group, unitCyl8, stoolMats[sx], x + si, y0 + 0.24, z - sgn * 0.85, 0.16, 0.48, 0.16);
    addShadowDecal(x, z, 3.0, 2.4);
  };
  addTeaStall(-182, -1);
  addTeaStall(-92, 1);

  const prodMats = [0xc95f24, 0x3f7a38, 0xd4a428, 0x9c2c24, 0x6c4282].map((c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.85 }));
  const addCart = (x: number, sgn: 1 | -1) => {
    const z = sgn * 8.95, y0 = HERO_KERB_H;
    addMesh(group, unitBox, woodMat, x, y0 + 0.78, z, 1.85, 0.14, 1.05);
    for (const wx of [-0.72, 0.72]) for (const wz of [-0.46, 0.46]) addMesh(group, unitCyl8, darkMetal, x + wx, y0 + 0.36, z + wz, 0.34, 0.07, 0.34, Math.PI / 2);
    for (let i = 0; i < 6; i++) {
      addMesh(group, new THREE.SphereGeometry(0.18 + rnd() * 0.08, 8, 6), prodMats[i % prodMats.length], x - 0.65 + i * 0.26, y0 + 0.96, z + (rnd() - 0.5) * 0.38, 1.2, 0.75, 1.2);
    }
    addShadowDecal(x, z, 2.3, 1.5);
  };
  addCart(-148, -1);
  addCart(-72, -1);

  // Sculpted parked scooters (shared materials & geometries, avoiding busShelter around x=-168!)
  const scooterMats = makeScooterMats();
  const bikeColors = [0x2a2d32, 0x802a24, 0xd2d0c8, 0x28476e, 0x5d6268];
  for (const [bx, bz, ry] of [
    [-193, -8.85, 0.45], [-191.2, -8.85, 0.42], [-189.4, -8.8, 0.38],
    [-101, -8.85, 0.5], [-99.2, -8.8, 0.45],
    [-82, 8.85, -2.7], [-80.1, 8.85, -2.65],
    [-156, 8.85, 2.75], [-154.2, 8.85, 2.72],
  ] as [number, number, number][]) {
    buildSculptedScooter(group, bx, bz, ry, bikeColors[Math.floor(rnd() * bikeColors.length)], unitBox, unitCyl, scooterMats);
    addShadowDecal(bx, bz, 1.85, 0.9);
  }

  const addBarricade = (x: number, z: number, ry: number) => {
    const g = new THREE.Group(); g.position.set(x, HERO_KERB_H, z); g.rotation.y = ry;
    addMesh(g, unitBox, kerbYellow, 0, 0.92, 0, 1.85, 0.24, 0.06);
    addMesh(g, unitBox, kerbBlack, 0, 0.58, 0, 1.85, 0.14, 0.05);
    for (const lx of [-0.78, 0.78]) {
      addMesh(g, unitBox, kerbBlack, lx, 0.5, 0, 0.06, 1.0, 0.06);
      addMesh(g, unitBox, darkMetal, lx, 0.04, 0, 0.08, 0.06, 0.55);
    }
    group.add(g);
    addShadowDecal(x, z, 2.0, 0.7);
  };
  addBarricade(-134, -8.35, 0.12);
  addBarricade(-106, -8.35, -0.15);

  const litterMats = [0xc9c2b2, 0x7c6a52, 0x9c8260, 0xd4cbc0, 0x665846].map((c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.95 }));
  for (let i = 0; i < 70; i++) {
    const sgn = rnd() < 0.5 ? -1 : 1;
    const x = HERO_X0 + 4 + rnd() * (roadLen - 8);
    if (Math.abs(x + 120) < 12) continue;
    const z = sgn * (HERO_HALF_ROAD - 0.15 + (rnd() - 0.35) * 0.55);
    const y = Math.abs(z) > HERO_HALF_ROAD ? HERO_KERB_H + 0.015 : 0.025;
    addMesh(group, unitBox, litterMats[Math.floor(rnd() * litterMats.length)], x, y, z, 0.1 + rnd() * 0.22, 0.02 + rnd() * 0.05, 0.08 + rnd() * 0.16, (rnd() - 0.5) * 0.3, rnd() * 3.14, (rnd() - 0.5) * 0.3, false);
  }

  // Collapse 1,200+ static hero meshes down to ~45 material-batched meshes!
  mergeStaticByMaterial(group);

  return {
    group,
    windowEmissiveMats,
    signEmissiveMats,
    shopEmissiveMats,
    poolMat,
    updateNight: (night: number) => {
      const wOn = Math.max(0, (night - 0.12) / 0.78);
      for (const m of windowEmissiveMats) m.emissiveIntensity = 0.65 * wOn;
      for (const m of shopEmissiveMats) m.emissiveIntensity = 0.42 * wOn;
      for (const m of signEmissiveMats) m.emissiveIntensity = 0.35 * wOn;
      poolMat.opacity = 0.22 * wOn;
    },
  };
}
