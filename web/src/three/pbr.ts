// Complete procedural PBR material & reflection-probe system for the entire vehicle fleet.
// Supplies cached normal/roughness maps (automotive micro-flake clearcoat, vulcanized tyre tread,
// brushed alloy rims, canvas/vinyl canopy), smart pixel-level atlas PBR classification for
// Bus Simulator India textures, anisotropic filtering, rain-wetness response, and a shared
// real-time CubeCamera environment probe so vehicles reflect surrounding buildings & traffic.
import * as THREE from "three";
import { WEATHER_WETNESS } from "./weather";
import { EGO_LAYER } from "./sensors";

export interface PbrTextureBank {
  flakeNormal: THREE.CanvasTexture;
  rubberNormal: THREE.CanvasTexture;
  rubberRough: THREE.CanvasTexture;
  rimNormal: THREE.CanvasTexture;
  canvasNormal: THREE.CanvasTexture;
}

let cachedBank: PbrTextureBank | null = null;
let globalAniso = 8;

export function setMaxAnisotropy(aniso: number) {
  globalAniso = Math.max(1, Math.min(16, aniso));
}

export function getMaxAnisotropy(): number {
  return globalAniso;
}

/** Apply max anisotropic filtering and proper mipmap sampling to every texture map on a material. */
export function applyAnisotropy(mat: THREE.Material) {
  const m = mat as THREE.MeshStandardMaterial;
  const maps = [m.map, m.normalMap, m.roughnessMap, m.metalnessMap, m.emissiveMap, m.aoMap];
  for (const t of maps) {
    if (!t) continue;
    t.anisotropy = globalAniso;
    t.generateMipmaps = true;
    t.minFilter = THREE.LinearMipmapLinearFilter;
    t.magFilter = THREE.LinearFilter;
    t.needsUpdate = true;
  }
}

function makeNormalFromHeight(size: number, sampleH: (u: number, v: number) => number, strength: number): THREE.CanvasTexture {
  const c = document.createElement("canvas");
  c.width = c.height = size;
  const ctx = c.getContext("2d")!;
  const img = ctx.createImageData(size, size);
  const d = img.data;
  const h = new Float32Array(size * size);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      h[y * size + x] = sampleH(x / size, y / size);
    }
  }
  for (let y = 0; y < size; y++) {
    const ym = (y - 1 + size) % size;
    const yp = (y + 1) % size;
    for (let x = 0; x < size; x++) {
      const xm = (x - 1 + size) % size;
      const xp = (x + 1) % size;
      const dx = (h[y * size + xp] - h[y * size + xm]) * strength;
      const dy = (h[yp * size + x] - h[ym * size + x]) * strength;
      const nz = 1.0;
      const inv = 1.0 / Math.hypot(dx, dy, nz);
      const o = (y * size + x) * 4;
      d[o] = Math.round((-dx * inv * 0.5 + 0.5) * 255);
      d[o + 1] = Math.round((-dy * inv * 0.5 + 0.5) * 255);
      d[o + 2] = Math.round((nz * inv * 0.5 + 0.5) * 255);
      d[o + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.NoColorSpace;
  t.anisotropy = globalAniso;
  t.generateMipmaps = true;
  t.minFilter = THREE.LinearMipmapLinearFilter;
  return t;
}

function hash2(x: number, y: number): number {
  const s = Math.sin(x * 127.1 + y * 311.7) * 43758.5453123;
  return s - Math.floor(s);
}

/** Generate and cache procedural PBR micro-detail normal & roughness maps once per session. */
export function getPbrBank(): PbrTextureBank {
  if (cachedBank) return cachedBank;

  // 1. Subtle automotive paint metallic flake + micro orange-peel normal
  const flakeNormal = makeNormalFromHeight(256, (u, v) => {
    const peel = Math.sin(u * Math.PI * 16) * Math.sin(v * Math.PI * 16) * 0.14;
    const flake = hash2(Math.floor(u * 128), Math.floor(v * 128)) * 0.22;
    return peel + flake;
  }, 0.55);
  flakeNormal.repeat.set(8, 8);

  // 2. Vulcanized commercial & passenger tyre tread + siping normal map
  const rubberNormal = makeNormalFromHeight(256, (u, v) => {
    const groove = Math.abs(((u * 8) % 1) - 0.5) < 0.09 ? -0.8 : 0.0;
    const rib = Math.sin((v * 28 + Math.floor(u * 8) * 0.35) * Math.PI * 2) > 0.2 ? 0.35 : -0.35;
    const micro = hash2(Math.floor(u * 96), Math.floor(v * 96)) * 0.12;
    return groove + rib * 0.65 + micro;
  }, 2.4);
  rubberNormal.repeat.set(4, 2);

  // 3. Matte vulcanized tyre roughness map (0.84..0.96)
  const rc = document.createElement("canvas");
  rc.width = rc.height = 128;
  const rctx = rc.getContext("2d")!;
  const rimg = rctx.createImageData(128, 128);
  for (let y = 0; y < 128; y++) {
    for (let x = 0; x < 128; x++) {
      const base = 222 + Math.round((hash2(x, y) - 0.5) * 28);
      const o = (y * 128 + x) * 4;
      rimg.data[o] = rimg.data[o + 1] = rimg.data[o + 2] = Math.max(205, Math.min(248, base));
      rimg.data[o + 3] = 255;
    }
  }
  rctx.putImageData(rimg, 0, 0);
  const rubberRough = new THREE.CanvasTexture(rc);
  rubberRough.wrapS = rubberRough.wrapT = THREE.RepeatWrapping;
  rubberRough.colorSpace = THREE.NoColorSpace;
  rubberRough.anisotropy = globalAniso;

  // 4. Brushed metallic alloy / machined wheel rim normal map
  const rimNormal = makeNormalFromHeight(256, (u, v) => {
    const brush = Math.sin(u * Math.PI * 96) * 0.08 + hash2(Math.floor(u * 256), Math.floor(v * 24)) * 0.22;
    return brush;
  }, 0.75);
  rimNormal.repeat.set(2, 2);

  // 5. Tarpaulin / canvas weave normal map (trucks, auto-rickshaw canopies)
  const canvasNormal = makeNormalFromHeight(128, (u, v) => {
    return (Math.sin(u * Math.PI * 64) * 0.5 + 0.5) * 0.3 + (Math.sin(v * Math.PI * 64) * 0.5 + 0.5) * 0.3;
  }, 0.9);
  canvasNormal.repeat.set(6, 6);

  cachedBank = { flakeNormal, rubberNormal, rubberRough, rimNormal, canvasNormal };
  return cachedBank;
}

export type VehMatKind = "paint" | "glass" | "rubber" | "rim" | "chrome" | "light" | "fabric" | "atlas_body" | "atlas_component" | "atlas_light";

export function classifyMaterial(mat: THREE.MeshStandardMaterial, meshKey: string, isWheel: boolean, isBody: boolean): VehMatKind {
  const mn = (mat.name || "").toLowerCase();
  const kn = (meshKey || "").toLowerCase();
  if (mn.includes("light") || mn.includes("lamp") || mn.includes("emiss") || mn.includes("signal") || mn.includes("brake")) {
    return mat.map && mn.includes("in_traffic_") ? "atlas_light" : "light";
  }
  if (mn.includes("glass") || mn.includes("window") || mn.includes("windshield") || (mat.transparent && mat.opacity < 0.85)) return "glass";
  if (mn.includes("rubber") || mn.includes("tire") || mn.includes("tyre")) return "rubber";
  if (mn.includes("chrome") || mn.includes("mirror") || mn.includes("exhaust") || mn.includes("metal")) return "chrome";
  if (mn.includes("rim") || mn.includes("alloy") || mn.includes("hub") || mn.includes("lug")) return "rim";
  if (mn.includes("seat") || mn.includes("fabric") || mn.includes("canopy") || mn.includes("tarp") || mn.includes("cloth") || mn.includes("interior")) return "fabric";
  if (mn.includes("in_traffic_") && mn.includes("body")) return "atlas_body";
  if (mn.includes("in_traffic_") && mn.includes("component")) return "atlas_component";
  if (isWheel && !mat.map) {
    const lum = 0.2126 * mat.color.r + 0.7152 * mat.color.g + 0.0722 * mat.color.b;
    return lum < 0.14 ? "rubber" : "rim";
  }
  if (isBody) return "paint";
  if (mat.map && (kn.startsWith("in_") || kn.startsWith("hdr_"))) return isWheel ? "atlas_component" : "atlas_body";
  const lum = 0.2126 * mat.color.r + 0.7152 * mat.color.g + 0.0722 * mat.color.b;
  if (!mat.map && lum < 0.08 && !isWheel) return "glass";
  return "paint";
}

/** Inject road dust grime + rain wetness clearcoat response + smart pixel-level atlas PBR classification. */
function injectFleetPbrShader(mat: THREE.MeshPhysicalMaterial, kind: VehMatKind, opts: { isWheel: boolean; isBody: boolean; vehicleType: string; instanced: boolean }) {
  const { isWheel, isBody, instanced: hasInstanced } = opts;
  void isBody;
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uWetness = WEATHER_WETNESS;
    const posExpr = hasInstanced ? "(modelMatrix * instanceMatrix * vec4(transformed, 1.0)).y" : "(modelMatrix * vec4(transformed, 1.0)).y";
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying float vVehY;")
      .replace("#include <worldpos_vertex>", `#include <worldpos_vertex>\nvVehY = ${posExpr};`);

    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform float uWetness;\nvarying float vVehY;")
      .replace(
        "#include <color_fragment>",
        `#include <color_fragment>
        {
          // Subtle Indian road dust near wheels & lower sills; darkened glossy wet film during rain
          float dirt = smoothstep(0.60, 0.07, vVehY) * ${isWheel ? "0.26" : "0.18"};
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.42, 0.36, 0.28), dirt * (1.0 - 0.35 * uWetness));
          diffuseColor.rgb *= mix(1.0, 0.84, uWetness * ${kind === "glass" || kind === "light" ? "0.0" : "0.65"});
        }`,
      );

    if (kind === "atlas_body" || kind === "atlas_component") {
      const isMoto = opts.vehicleType === "motorcycle";
      const isAuto = opts.vehicleType === "auto_rickshaw";
      // Classify every texel of the vehicle atlas dynamically so paint gleams with clearcoat,
      // tinted windows reflect the sky/buildings, tyres stay matte rubber, rims shine brushed steel,
      // auto-rickshaw vinyl roofs stay matte, and motorcycle rider clothing stays natural fabric!
      shader.fragmentShader = shader.fragmentShader
        .replace(
          "#include <roughnessmap_fragment>",
          `#include <roughnessmap_fragment>
          {
            vec3 c0 = diffuseColor.rgb;
            float lum = dot(c0, vec3(0.2126, 0.7152, 0.0722));
            float mx = max(max(c0.r, c0.g), c0.b);
            float mn = min(min(c0.r, c0.g), c0.b);
            float sat = (mx - mn) / max(mx, 0.001);
            ${isWheel ? `
            float isRim = smoothstep(0.14, 0.30, lum);
            roughnessFactor = mix(0.92, 0.26, isRim);
            ` : isMoto ? `
            // Keep built-in motorcycle riders (above seat y > 0.90) matte cloth/denim, never shiny plastic!
            float isRider = smoothstep(0.84, 1.00, vVehY);
            float isTrim = smoothstep(0.12, 0.03, lum);
            roughnessFactor = mix(mix(0.32, 0.78, isTrim), 0.88, isRider);
            ` : isAuto ? `
            // Auto-rickshaw black vinyl/canvas canopy & lower trim stay matte; yellow/green metal shines gently
            float isRoof = smoothstep(1.18, 1.42, vVehY) * smoothstep(0.16, 0.06, lum);
            float isWin = smoothstep(0.14, 0.04, sat) * smoothstep(0.14, 0.30, lum) * smoothstep(0.55, 0.32, lum) * smoothstep(0.85, 1.15, vVehY);
            roughnessFactor = mix(mix(0.42, 0.88, max(isRoof, smoothstep(0.11, 0.03, lum))), 0.08, isWin);
            ` : `
            // Smooth transition on windshield texels prevents blocky quantization bands
            float isWin = smoothstep(0.18, 0.04, sat) * smoothstep(0.05, 0.20, lum) * smoothstep(0.48, 0.22, lum) * smoothstep(0.75, 1.15, vVehY);
            float isTrim = smoothstep(0.11, 0.03, lum) * (1.0 - isWin);
            float baseR = mix(0.28, 0.74, isTrim);
            roughnessFactor = mix(baseR, 0.07, isWin);
            `}
            roughnessFactor = mix(roughnessFactor, min(roughnessFactor, 0.14), uWetness * ${isWheel ? "0.22" : isMoto ? "0.35" : "0.68"});
          }`,
        )
        .replace(
          "#include <metalnessmap_fragment>",
          `#include <metalnessmap_fragment>
          {
            vec3 c0 = diffuseColor.rgb;
            float lum = dot(c0, vec3(0.2126, 0.7152, 0.0722));
            float mx = max(max(c0.r, c0.g), c0.b);
            float mn = min(min(c0.r, c0.g), c0.b);
            float sat = (mx - mn) / max(mx, 0.001);
            ${isWheel ? `
            metalnessFactor = mix(0.0, 0.84, smoothstep(0.14, 0.30, lum));
            ` : isMoto ? `
            float isRider = smoothstep(0.84, 1.00, vVehY);
            metalnessFactor = mix(0.22, 0.0, isRider);
            ` : isAuto ? `
            float isRoof = smoothstep(1.18, 1.42, vVehY) * smoothstep(0.16, 0.06, lum);
            metalnessFactor = mix(0.20, 0.0, isRoof);
            ` : `
            float isWin = smoothstep(0.18, 0.04, sat) * smoothstep(0.05, 0.20, lum) * smoothstep(0.48, 0.22, lum) * smoothstep(0.75, 1.15, vVehY);
            float isBrightMetal = smoothstep(0.14, 0.04, sat) * smoothstep(0.55, 0.82, lum);
            metalnessFactor = max(mix(0.24, 0.72, isBrightMetal), 0.18 * isWin);
            `}
          }`,
        );
    } else {
      shader.fragmentShader = shader.fragmentShader.replace(
        "#include <roughnessmap_fragment>",
        `#include <roughnessmap_fragment>
        roughnessFactor = mix(roughnessFactor, max(0.04, roughnessFactor * 0.45), uWetness * ${kind === "rubber" || kind === "fabric" ? "0.35" : "0.70"});`,
      );
    }
  };
  const keyTag = kind === "atlas_body" || kind === "atlas_component"
    ? `${isWheel ? "aw" : opts.vehicleType === "motorcycle" ? "am" : opts.vehicleType === "auto_rickshaw" ? "aa" : "ab"}`
    : kind === "rubber" || kind === "fabric" ? "m" : "g";
  mat.customProgramCacheKey = () => `veh_pbr_${keyTag}_i${hasInstanced ? 1 : 0}`;
}

/** Upgrade any loaded vehicle MeshStandardMaterial into a properly calibrated MeshPhysicalMaterial. */
export function upgradeVehicleMaterial(
  src: THREE.MeshStandardMaterial,
  opts: { meshKey: string; isWheel: boolean; isBody: boolean; tintBody: boolean; vehicleType: string; subtype: string; instanced: boolean },
): THREE.MeshPhysicalMaterial {
  const bank = getPbrBank();
  const kind = classifyMaterial(src, opts.meshKey, opts.isWheel, opts.isBody);
  const isHeavy = opts.vehicleType === "bus" || opts.vehicleType === "truck" || opts.subtype === "coach";
  const isAuto = opts.vehicleType === "auto_rickshaw";

  const mat = new THREE.MeshPhysicalMaterial({
    name: src.name,
    color: opts.tintBody ? new THREE.Color(0xffffff) : src.color.clone(),
    map: src.map,
    normalMap: src.normalMap,
    roughnessMap: src.roughnessMap,
    metalnessMap: src.metalnessMap,
    emissive: src.emissive.clone(),
    emissiveMap: src.emissiveMap,
    emissiveIntensity: src.emissiveIntensity,
    transparent: src.transparent,
    opacity: src.opacity,
    alphaTest: src.alphaTest,
    depthWrite: src.transparent && src.opacity < 0.98 ? false : src.depthWrite,
    vertexColors: src.vertexColors,
    side: isAuto || opts.vehicleType === "motorcycle" || opts.subtype === "coach" ? THREE.DoubleSide : THREE.FrontSide,
  });

  if (kind === "paint" || kind === "atlas_body") {
    // Automotive multi-layer paint with subtle clearcoat; matte/soft on bikes (built-in riders) & auto-rickshaw roofs
    const isMoto = opts.vehicleType === "motorcycle";
    mat.metalness = isMoto ? 0.12 : kind === "atlas_body" ? 0.26 : isHeavy ? 0.24 : 0.36;
    mat.roughness = isMoto ? 0.62 : kind === "atlas_body" ? 0.28 : isHeavy ? 0.30 : 0.22;
    mat.clearcoat = isMoto || isAuto ? 0.0 : isHeavy ? 0.78 : 1.0;
    mat.clearcoatRoughness = isHeavy ? 0.11 : 0.065;
    mat.reflectivity = isMoto || isAuto ? 0.45 : 0.9;
    mat.envMapIntensity = isMoto || isAuto ? 0.85 : 1.25;
    if (!mat.normalMap && kind === "paint" && !isMoto) {
      mat.normalMap = bank.flakeNormal;
      mat.normalScale.set(0.14, 0.14);
    }
  } else if (kind === "glass") {
    mat.color.setHex(0x16202c);
    mat.metalness = 0.18;
    mat.roughness = 0.04;
    mat.ior = 1.5;
    mat.reflectivity = 0.95;
    mat.clearcoat = 1.0;
    mat.clearcoatRoughness = 0.03;
    mat.envMapIntensity = 1.65;
    if (opts.subtype === "coach" || isAuto) {
      mat.transparent = true;
      mat.opacity = Math.min(mat.opacity || 1, 0.42);
      mat.depthWrite = false;
    }
  } else if (kind === "rubber") {
    mat.metalness = 0.0;
    mat.roughness = 0.92;
    mat.clearcoat = 0.0;
    mat.envMapIntensity = 0.45;
    if (!mat.normalMap) {
      mat.normalMap = bank.rubberNormal;
      mat.normalScale.set(0.55, 0.55);
    }
    if (!mat.roughnessMap) mat.roughnessMap = bank.rubberRough;
  } else if (kind === "rim" || kind === "chrome") {
    mat.metalness = kind === "chrome" ? 0.94 : 0.86;
    mat.roughness = kind === "chrome" ? 0.14 : 0.25;
    mat.clearcoat = kind === "chrome" ? 0.5 : 0.25;
    mat.clearcoatRoughness = 0.08;
    mat.envMapIntensity = 1.45;
    if (!mat.normalMap && kind === "rim") {
      mat.normalMap = bank.rimNormal;
      mat.normalScale.set(0.22, 0.22);
    }
  } else if (kind === "atlas_component") {
    mat.metalness = 0.3;
    mat.roughness = 0.55;
    mat.envMapIntensity = 1.1;
  } else if (kind === "fabric") {
    mat.metalness = 0.0;
    mat.roughness = 0.86;
    mat.envMapIntensity = 0.55;
    if (!mat.normalMap) {
      mat.normalMap = bank.canvasNormal;
      mat.normalScale.set(0.25, 0.25);
    }
  } else if (kind === "light" || kind === "atlas_light") {
    mat.roughness = 0.08;
    mat.metalness = 0.15;
    mat.clearcoat = 1.0;
    mat.clearcoatRoughness = 0.04;
    mat.envMapIntensity = 1.4;
  }

  applyAnisotropy(mat);
  injectFleetPbrShader(mat, kind, opts);
  return mat;
}

/** Shared real-time CubeCamera reflection probe: captures surrounding buildings, sky, signs & traffic
 *  strictly excluding EGO_LAYER so the Cybercab reflects the real city around it (zero per-car cameras!). */
export class LiveReflectionProbe {
  private cubeRT: THREE.WebGLCubeRenderTarget;
  private cubeCam: THREE.CubeCamera;
  private pmrem: THREE.PMREMGenerator;
  private lastX = 1e9;
  private lastZ = 1e9;
  private lastSlot = -1;
  private lastUpdateMs = 0;
  envMap: THREE.Texture | null = null;

  constructor(private renderer: THREE.WebGLRenderer, private scene: THREE.Scene, resolution = 256) {
    this.cubeRT = new THREE.WebGLCubeRenderTarget(resolution, {
      type: THREE.HalfFloatType,
      generateMipmaps: true,
      minFilter: THREE.LinearMipmapLinearFilter,
    });
    this.cubeCam = new THREE.CubeCamera(0.8, 380, this.cubeRT);
    this.cubeCam.layers.disable(EGO_LAYER); // never reflect inside of the ego car
    this.pmrem = new THREE.PMREMGenerator(renderer);
    this.pmrem.compileCubemapShader();
  }

  update(egoX: number, egoZ: number, slotKey: number, force = false): boolean {
    const now = performance.now();
    const moved = Math.hypot(egoX - this.lastX, egoZ - this.lastZ) > 8.0;
    const stale = now - this.lastUpdateMs > 6000;
    const changed = slotKey !== this.lastSlot;
    if (!force && !changed && !(moved && now - this.lastUpdateMs > 500) && !stale) return false;

    const prevRT = this.renderer.getRenderTarget();
    const prevAuto = this.renderer.shadowMap.autoUpdate;
    const prevTone = this.renderer.toneMapping;
    this.renderer.shadowMap.autoUpdate = false;
    this.renderer.toneMapping = THREE.NoToneMapping;

    this.cubeCam.position.set(egoX, 1.35, egoZ);
    this.cubeCam.update(this.renderer, this.scene);

    const prevEnv = this.envMap;
    this.envMap = this.pmrem.fromCubemap(this.cubeRT.texture).texture;
    if (prevEnv) prevEnv.dispose();

    this.renderer.toneMapping = prevTone;
    this.renderer.shadowMap.autoUpdate = prevAuto;
    this.renderer.setRenderTarget(prevRT);

    this.lastX = egoX;
    this.lastZ = egoZ;
    this.lastSlot = slotKey;
    this.lastUpdateMs = now;
    return true;
  }

  dispose() {
    this.envMap?.dispose();
    this.cubeRT.dispose();
    this.pmrem.dispose();
  }
}
