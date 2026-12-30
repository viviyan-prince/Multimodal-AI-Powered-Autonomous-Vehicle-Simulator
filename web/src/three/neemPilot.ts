// GPU-instanced Indian Neem (Azadirachta indica) forest with 3-tier distance LOD,
// matched cross-billboard shading, refined municipal red/white band paint, and
// independent per-tree 3-tier wind animation (trunk + branch + leaf flutter + rain gusts).
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { WEATHER_TIME, WEATHER_WETNESS } from "./weather";

type BoxCollider = { cx: number; cz: number; hx: number; hz: number; h: number };
export type NeemOpts = {
  scale?: number;
  rotY?: number;
  leanX?: number;
  leanZ?: number;
  paintedBand?: boolean;
  ironGrille?: boolean;
  hasPit?: boolean;
  isPilot?: boolean;
  tint?: number;
};

interface TreeEntry {
  x: number;
  baseY: number;
  z: number;
  pos: THREE.Vector3;
  matrix: THREE.Matrix4;
  phase: number;
  swayAmp: number;
  bandFlag: number;
  tintShift: number;
  hasPit: boolean;
  ironGrille: boolean;
  isPilot: boolean;
  scale: number;
}

const DIR = "/assets/trees/neem/";
const LOD0_MAX_DIST = 52;
const LOD1_MAX_DIST = 125;
const LOD0_MAX_COUNT = 22;
const LOD1_MAX_COUNT = 96;

const registry: TreeEntry[] = [];
let flushed = false;
let pilotEntry: TreeEntry | null = null;

function hash01(x: number, z: number, seed = 1): number {
  const s = Math.sin(x * 12.9898 + z * 78.233 + seed * 37.719) * 43758.5453;
  return s - Math.floor(s);
}

function loadTex(tl: THREE.TextureLoader, name: string, aniso: number, srgb: boolean, wrap = true) {
  const t = tl.load(DIR + name);
  t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
  t.anisotropy = aniso;
  if (wrap) t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.generateMipmaps = true;
  t.minFilter = THREE.LinearMipmapLinearFilter;
  return t;
}

function makeBarkMaterial(tl: THREE.TextureLoader, aniso: number) {
  const mat = new THREE.MeshStandardMaterial({
    map: loadTex(tl, "neem_bark_diff.jpg", aniso, true),
    normalMap: loadTex(tl, "neem_bark_nor.jpg", aniso, false),
    normalScale: new THREE.Vector2(1.35, 1.35),
    roughnessMap: loadTex(tl, "neem_bark_rough.jpg", aniso, false),
    roughness: 0.96,
    metalness: 0.0,
  });
  mat.onBeforeCompile = (s) => {
    s.uniforms.uTime = WEATHER_TIME;
    s.uniforms.uWet = WEATHER_WETNESS;
    s.vertexShader = s.vertexShader
      .replace(
        "#include <common>",
        `#include <common>
        uniform float uTime;
        uniform float uWet;
        attribute vec4 color;
        attribute vec4 aWindSeed;
        varying vec3 vLocalBark;
        varying float vBandFlag;`,
      )
      .replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vLocalBark = transformed;
        vBandFlag = aWindSeed.z;
        float ph = aWindSeed.x;
        float gust = 1.0 + uWet * 0.75 + 0.35 * sin(uTime * 0.38 + ph * 0.7);
        float amp = aWindSeed.y * gust;
        float sw = (sin(uTime * 0.95 + ph + transformed.y * 0.30) * 0.042 * color.r
          + sin(uTime * 1.48 + ph * 1.3 + transformed.x * 0.7 + transformed.z * 0.6) * 0.095 * color.g) * amp;
        transformed.x += sw;
        transformed.z += sw * 0.64 + cos(uTime * 0.78 + ph * 1.1) * 0.024 * color.r * amp;`,
      );
    s.fragmentShader = s.fragmentShader
      .replace(
        "#include <common>",
        `#include <common>
        varying vec3 vLocalBark;
        varying float vBandFlag;
        float bHash(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453);}
        float bNoise(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.0-2.0*f);return mix(mix(bHash(i),bHash(i+vec2(1,0)),f.x),mix(bHash(i+vec2(0,1)),bHash(i+vec2(1,1)),f.x),f.y);}
        float bFbm(vec2 p){return bNoise(p)*0.55 + bNoise(p*2.3+4.1)*0.30 + bNoise(p*5.1+9.7)*0.15;}`,
      )
      .replace(
        "#include <map_fragment>",
        `#include <map_fragment>
        if (vBandFlag > 0.5) {
          float y = vLocalBark.y;
          float ang = atan(vLocalBark.z, vLocalBark.x);
          float inW1 = smoothstep(0.62, 0.65, y) * (1.0 - smoothstep(0.92, 0.95, y));
          float inR  = smoothstep(0.94, 0.97, y) * (1.0 - smoothstep(1.25, 1.28, y));
          float inW2 = smoothstep(1.27, 1.30, y) * (1.0 - smoothstep(1.56, 1.59, y));
          float bandMask = max(max(inW1, inR), inW2);
          if (bandMask > 0.01) {
            float wear = bFbm(vec2(ang * 5.2, y * 14.0));
            // Let deep dark bark fissures show authentically through weathered limewash & red enamel
            float chip = smoothstep(0.30, 0.56, wear) * smoothstep(0.018, 0.075, diffuseColor.g);
            vec3 whiteCol = vec3(0.76, 0.74, 0.68);
            vec3 redCol = vec3(0.56, 0.11, 0.08);
            vec3 paint = mix(whiteCol, redCol, inR);
            diffuseColor.rgb = mix(diffuseColor.rgb, paint, bandMask * chip * 0.90);
          }
        }
        float dustB = smoothstep(1.1, 0.0, vLocalBark.y) * 0.24;
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.46, 0.39, 0.30), dustB);`,
      );
  };
  mat.customProgramCacheKey = () => "neem_bark_inst_v2";
  return mat;
}

function makeLeafMaterial(tl: THREE.TextureLoader, aniso: number) {
  const leafTex = loadTex(tl, "neem_leaf_atlas.png", aniso, true, false);
  const mat = new THREE.MeshStandardMaterial({
    map: leafTex,
    normalMap: loadTex(tl, "neem_leaf_nor.png", aniso, false, false),
    normalScale: new THREE.Vector2(0.75, 0.75),
    roughnessMap: loadTex(tl, "neem_leaf_rough.png", aniso, false, false),
    roughness: 1.0,
    metalness: 0.0,
    envMapIntensity: 0.28,
    alphaTest: 0.42,
    side: THREE.DoubleSide,
  });
  mat.onBeforeCompile = (s) => {
    s.uniforms.uTime = WEATHER_TIME;
    s.uniforms.uWet = WEATHER_WETNESS;
    s.vertexShader = s.vertexShader
      .replace(
        "#include <common>",
        `#include <common>
        uniform float uTime;
        uniform float uWet;
        attribute vec4 color;
        attribute vec4 aWindSeed;
        varying float vLeafH;
        varying float vTint;
        varying vec3 vLeafW;`,
      )
      .replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vLeafH = transformed.y;
        vTint = aWindSeed.w;
        float ph = aWindSeed.x;
        float gust = 1.0 + uWet * 0.75 + 0.38 * sin(uTime * 0.38 + ph * 0.7);
        float amp = aWindSeed.y * gust;
        float lph = ph + transformed.x * 0.88 + transformed.z * 0.82 + transformed.y * 0.42;
        float trunkS = sin(uTime * 0.95 + ph + transformed.y * 0.30) * 0.042 * color.r * amp;
        float branchS = sin(uTime * 1.48 + lph * 0.42) * 0.115 * color.g * amp;
        float flut = (sin(uTime * 4.4 + lph * 2.15) * 0.032 + cos(uTime * 6.8 + lph * 3.1) * 0.017) * color.b * amp;
        transformed.x += trunkS + branchS + flut;
        transformed.y += sin(uTime * 3.7 + lph * 1.8) * 0.020 * color.b * amp;
        transformed.z += trunkS * 0.64 + branchS * 0.70 + flut * 0.78 + cos(uTime * 0.78 + ph * 1.1) * 0.024 * color.r * amp;
        #ifdef USE_INSTANCING
          vLeafW = (modelMatrix * instanceMatrix * vec4(transformed, 1.0)).xyz;
        #else
          vLeafW = (modelMatrix * vec4(transformed, 1.0)).xyz;
        #endif`,
      );
    s.fragmentShader = s.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying float vLeafH;\nvarying float vTint;\nvarying vec3 vLeafW;")
      .replace(
        "#include <map_fragment>",
        `#include <map_fragment>
        // Subtle per-tree olive/emerald/warm-sage variation so avenues never look cloned
        vec3 treeShift = mix(vec3(0.88, 0.96, 0.86), vec3(1.10, 1.04, 0.84), vTint);
        diffuseColor.rgb *= treeShift;
        float dust = (1.0 - smoothstep(4.6, 6.2, vLeafH)) * 0.22;
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.45, 0.41, 0.30), dust);`,
      )
      .replace(
        "#include <roughnessmap_fragment>",
        `#include <roughnessmap_fragment>
        // Prevent mirror-like white sky glare on tilted DoubleSide leaf cards
        roughnessFactor = max(roughnessFactor, 0.86);`,
      )
      .replace(
        "#include <lights_fragment_end>",
        `#include <lights_fragment_end>
        vec3 sunDir = normalize(vec3(0.58, 0.64, -0.50));
        vec3 vDir = normalize(cameraPosition - vLeafW);
        float trans = pow(clamp(dot(-vDir, sunDir), 0.0, 1.0), 2.5) * 0.28 + 0.08;
        float crownAo = mix(0.68, 1.06, clamp((vLeafH - 4.7) / 4.2, 0.0, 1.0));
        reflectedLight.indirectDiffuse *= crownAo;
        reflectedLight.directDiffuse += diffuseColor.rgb * vec3(0.28, 0.36, 0.08) * trans;`,
      );
  };
  mat.customProgramCacheKey = () => "neem_leaf_inst_v3";
  const depthMat = new THREE.MeshDepthMaterial({
    depthPacking: THREE.RGBADepthPacking,
    map: leafTex,
    alphaTest: 0.42,
    side: THREE.DoubleSide,
  });
  return { mat, depthMat };
}

function makeBillboardMaterial(tl: THREE.TextureLoader, name: string, aniso: number) {
  const mat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: loadTex(tl, name, aniso, true, false),
    alphaTest: 0.45,
    side: THREE.DoubleSide,
    roughness: 0.96,
    metalness: 0.0,
  });
  mat.onBeforeCompile = (s) => {
    s.uniforms.uTime = WEATHER_TIME;
    s.uniforms.uWet = WEATHER_WETNESS;
    s.vertexShader = s.vertexShader
      .replace(
        "#include <common>",
        `#include <common>
        uniform float uTime;
        uniform float uWet;
        attribute vec4 aWindSeed;
        varying float vBbH;
        varying float vBbTint;
        varying vec3 vBbW;`,
      )
      .replace(
        "#include <beginnormal_vertex>",
        // Natural curved crown hemisphere normal using `position` (transformed is declared later in begin_vertex!)
        `#include <beginnormal_vertex>
        objectNormal = normalize(vec3(position.x * 0.34, clamp(position.y * 0.14, 0.15, 0.72), position.z * 0.34 + 0.25));`,
      )
      .replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vBbH = transformed.y;
        vBbTint = aWindSeed.w;
        float ph = aWindSeed.x;
        float gust = 1.0 + uWet * 0.75 + 0.35 * sin(uTime * 0.38 + ph * 0.7);
        float mask = smoothstep(0.6, 4.2, transformed.y);
        float sw = sin(uTime * 1.08 + ph + transformed.y * 0.28) * 0.11 * aWindSeed.y * gust * mask;
        transformed.x += sw;
        transformed.z += sw * 0.52;
        #ifdef USE_INSTANCING
          vBbW = (modelMatrix * instanceMatrix * vec4(transformed, 1.0)).xyz;
        #else
          vBbW = (modelMatrix * vec4(transformed, 1.0)).xyz;
        #endif`,
      );
    s.fragmentShader = s.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying float vBbH;\nvarying float vBbTint;\nvarying vec3 vBbW;")
      .replace(
        "#include <map_fragment>",
        `#include <map_fragment>
        // Correct Blender EEVEE baked sky-blue cast so LOD2 cross-billboards match LOD0/LOD1 richness & bark warmth
        float isLeaf = smoothstep(0.005, 0.045, diffuseColor.g - diffuseColor.r * 0.94);
        vec3 leafFixed = diffuseColor.rgb * vec3(0.68, 1.04, 0.32);
        vec3 barkFixed = diffuseColor.rgb * vec3(0.84, 0.70, 0.54);
        diffuseColor.rgb = mix(barkFixed, leafFixed, isLeaf);
        vec3 treeShift = mix(vec3(0.88, 0.96, 0.86), vec3(1.10, 1.04, 0.84), vBbTint);
        diffuseColor.rgb *= mix(vec3(1.0), treeShift, isLeaf);
        float crownAo = mix(0.60, 1.02, clamp((vBbH - 2.0) / 7.5, 0.0, 1.0));
        diffuseColor.rgb *= crownAo;`,
      )
      .replace(
        "#include <lights_fragment_end>",
        `#include <lights_fragment_end>
        vec3 sunDir = normalize(vec3(0.58, 0.64, -0.50));
        vec3 vDir = normalize(cameraPosition - vBbW);
        float trans = pow(clamp(dot(-vDir, sunDir), 0.0, 1.0), 2.2) * 0.36;
        reflectedLight.directDiffuse += diffuseColor.rgb * vec3(0.28, 0.38, 0.08) * trans * smoothstep(3.5, 6.0, vBbH);`,
      );
  };
  mat.customProgramCacheKey = () => `neem_bb_v3_${name}`;
  return mat;
}

function buildSoilPit(parent: THREE.Group, tl: THREE.TextureLoader, aniso: number, x: number, baseY: number, z: number, ironGrille: boolean) {
  const pit = new THREE.Group();
  pit.position.set(x, baseY, z);
  const soilMat = new THREE.MeshStandardMaterial({
    map: loadTex(tl, "neem_soil_diff.jpg", aniso, true),
    normalMap: loadTex(tl, "neem_soil_nor.jpg", aniso, false),
    normalScale: new THREE.Vector2(1.4, 1.4),
    roughness: 0.98,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });
  const soil = new THREE.Mesh(new THREE.PlaneGeometry(1.56, 1.56), soilMat);
  soil.rotation.x = -Math.PI / 2;
  soil.position.y = 0.012;
  soil.receiveShadow = true;
  pit.add(soil);

  const kerbMat = new THREE.MeshStandardMaterial({ color: 0x8b867d, roughness: 0.94, metalness: 0.0 });
  const ironMat = new THREE.MeshStandardMaterial({ color: 0x2c2f33, roughness: 0.62, metalness: 0.78 });
  const bGeo = new THREE.BoxGeometry(1, 1, 1);

  if (ironGrille) {
    for (let i = -3; i <= 3; i++) {
      if (Math.abs(i) < 2) continue;
      const barA = new THREE.Mesh(bGeo, ironMat);
      barA.scale.set(1.58, 0.025, 0.04); barA.position.set(0, 0.03, i * 0.22); barA.receiveShadow = true; pit.add(barA);
      const barB = new THREE.Mesh(bGeo, ironMat);
      barB.scale.set(0.04, 0.025, 1.58); barB.position.set(i * 0.22, 0.03, 0); barB.receiveShadow = true; pit.add(barB);
    }
  } else {
    const blocks: [number, number, number, number, number, number][] = [
      [-0.50, 0.055, -0.82, 0.62, 0.11, 0.11],
      [0.18, 0.05, -0.83, 0.56, 0.10, 0.11],
      [0.64, 0.035, -0.81, 0.24, 0.07, 0.10],
      [-0.44, 0.055, 0.82, 0.74, 0.11, 0.11],
      [0.44, 0.05, 0.83, 0.52, 0.10, 0.10],
      [-0.82, 0.055, -0.34, 0.11, 0.11, 0.76],
      [-0.83, 0.045, 0.44, 0.11, 0.09, 0.62],
      [0.82, 0.05, -0.26, 0.11, 0.10, 0.88],
      [0.83, 0.04, 0.58, 0.10, 0.08, 0.42],
    ];
    blocks.forEach(([bx, by, bz, sx, sy, sz], i) => {
      const m = new THREE.Mesh(bGeo, kerbMat);
      m.position.set(bx, by, bz);
      m.scale.set(sx, sy, sz);
      m.rotation.set((i % 3 - 1) * 0.04, (i % 2 ? 0.06 : -0.04), (i === 2 || i === 8 ? 0.11 : 0));
      m.castShadow = true; m.receiveShadow = true;
      pit.add(m);
    });
  }

  const leafMats = [0x8b762a, 0x6c5922, 0x4b6a24, 0xa08834, 0x5c4a20].map(
    (c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.88, side: THREE.DoubleSide }),
  );
  const lGeo = new THREE.PlaneGeometry(0.11, 0.042);
  lGeo.rotateX(-Math.PI / 2);
  for (let i = 0; i < 48; i++) {
    const a = (i * 2.3999) % (Math.PI * 2);
    const r = 0.42 + ((i * 37) % 100) / 100 * 1.15;
    const l = new THREE.Mesh(lGeo, leafMats[i % leafMats.length]);
    l.position.set(Math.cos(a) * r, r < 0.78 ? 0.022 : 0.011, Math.sin(a) * r);
    l.rotation.set((i % 5 - 2) * 0.06, a * 1.7, (i % 3 - 1) * 0.05);
    l.receiveShadow = true;
    pit.add(l);
  }
  parent.add(pit);
}

function findMeshes(root: THREE.Object3D) {
  let wood: THREE.Mesh | null = null;
  let leaf: THREE.Mesh | null = null;
  root.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    if (/leaf/i.test(m.name) || /leaf/i.test((m.material as THREE.Material).name || "")) leaf = m;
    else wood = m;
  });
  return { wood: wood as THREE.Mesh | null, leaf: leaf as THREE.Mesh | null };
}

function prepGeo(g: THREE.BufferGeometry) {
  const c = g.clone();
  if (!c.attributes.color) {
    c.setAttribute("color", new THREE.BufferAttribute(new Float32Array(c.attributes.position.count * 3), 3));
  }
  return c;
}

/** Register any neem tree anywhere in the city into the shared GPU-instanced forest. */
export function registerNeemTree(x: number, baseY: number, z: number, opts: NeemOpts = {}): TreeEntry {
  const sc = opts.scale ?? (0.86 + hash01(x, z, 3) * 0.30);
  const ry = opts.rotY ?? hash01(x, z, 5) * Math.PI * 2;
  const lx = opts.leanX ?? (hash01(x, z, 7) - 0.5) * 0.055;
  const lz = opts.leanZ ?? (hash01(x, z, 11) - 0.5) * 0.055;
  const entry: TreeEntry = {
    x,
    baseY,
    z,
    pos: new THREE.Vector3(x, baseY + 4.5 * sc, z),
    matrix: new THREE.Matrix4().compose(
      new THREE.Vector3(x, baseY, z),
      new THREE.Quaternion().setFromEuler(new THREE.Euler(lx, ry, lz)),
      new THREE.Vector3(sc, sc, sc),
    ),
    phase: hash01(x, z, 13) * Math.PI * 2,
    swayAmp: 0.85 + hash01(x, z, 17) * 0.45,
    bandFlag: opts.paintedBand ? 1.0 : 0.0,
    tintShift: opts.tint ?? hash01(x, z, 19),
    hasPit: opts.hasPit ?? false,
    ironGrille: opts.ironGrille ?? false,
    isPilot: opts.isPilot ?? false,
    scale: sc,
  };
  registry.push(entry);
  if (entry.isPilot) pilotEntry = entry;
  return entry;
}

export function mountPilotNeem(
  parent: THREE.Group,
  renderer: THREE.WebGLRenderer,
  colliders: BoxCollider[],
  x: number,
  baseY: number,
  z: number,
  opts: NeemOpts = {},
) {
  const entry = registerNeemTree(x, baseY, z, {
    ...opts,
    paintedBand: opts.paintedBand ?? true,
    hasPit: true,
    isPilot: true,
  });
  colliders.push({ cx: x, cz: z, hx: 0.34, hz: 0.34, h: 3.5 });
  // Build hero pilot soil pit with kerbs & fallen leaflets right away
  const pitRoot = new THREE.Group();
  pitRoot.name = "PilotNeemPit";
  const tl = new THREE.TextureLoader();
  const aniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  buildSoilPit(pitRoot, tl, aniso, x, baseY, z, entry.ironGrille);
  parent.add(pitRoot);
  return pitRoot;
}

function attachWindAttr(geo: THREE.BufferGeometry, cap: number): THREE.InstancedBufferAttribute {
  const attr = new THREE.InstancedBufferAttribute(new Float32Array(cap * 4), 4);
  attr.setUsage(THREE.DynamicDrawUsage);
  geo.setAttribute("aWindSeed", attr);
  return attr;
}

/** Flush ALL registered neem trees into just 6 GPU-instanced draw calls with automatic camera-distance LOD. */
export function flushNeemForest(scene: THREE.Scene, renderer: THREE.WebGLRenderer, onReady?: (obj: THREE.Object3D) => void) {
  if (flushed || !registry.length) return;
  flushed = true;

  const root = new THREE.Group();
  root.name = "NeemForestInstanced";
  scene.add(root);

  const tl = new THREE.TextureLoader();
  const aniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  const total = registry.length;

  // Shared instanced soil pads for ALL roadside trees (1 draw call for every roadside pit in the city!)
  const pitTrees = registry.filter((t) => t.hasPit && !t.isPilot);
  if (pitTrees.length > 0) {
    const soilGeo = new THREE.PlaneGeometry(1.52, 1.52);
    soilGeo.rotateX(-Math.PI / 2);
    const soilMat = new THREE.MeshStandardMaterial({
      map: loadTex(tl, "neem_soil_diff.jpg", aniso, true),
      normalMap: loadTex(tl, "neem_soil_nor.jpg", aniso, false),
      normalScale: new THREE.Vector2(1.2, 1.2),
      roughness: 0.98,
      metalness: 0.0,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
    });
    const soilIm = new THREE.InstancedMesh(soilGeo, soilMat, pitTrees.length);
    const pm = new THREE.Matrix4();
    pitTrees.forEach((t, i) => {
      pm.makeTranslation(t.x, t.baseY + 0.011, t.z);
      soilIm.setMatrixAt(i, pm);
    });
    soilIm.instanceMatrix.needsUpdate = true;
    soilIm.receiveShadow = true;
    soilIm.castShadow = false;
    soilIm.frustumCulled = false;
    root.add(soilIm);
  }

  const barkMat = makeBarkMaterial(tl, aniso);
  const { mat: leafMat, depthMat: leafDepth } = makeLeafMaterial(tl, aniso);

  const bbPlaneF = new THREE.PlaneGeometry(11.4, 11.4);
  bbPlaneF.translate(0, 5.3, 0);
  const bbWindF = attachWindAttr(bbPlaneF, total);
  const bbFront = new THREE.InstancedMesh(bbPlaneF, makeBillboardMaterial(tl, "neem_bb_front.png", aniso), total);
  bbFront.castShadow = false; bbFront.receiveShadow = true; bbFront.frustumCulled = false;

  const bbPlaneS = bbPlaneF.clone().rotateY(Math.PI / 2);
  const bbWindS = attachWindAttr(bbPlaneS, total);
  const bbSide = new THREE.InstancedMesh(bbPlaneS, makeBillboardMaterial(tl, "neem_bb_side.png", aniso), total);
  bbSide.castShadow = false; bbSide.receiveShadow = true; bbSide.frustumCulled = false;
  root.add(bbFront, bbSide);

  let im0Wood: THREE.InstancedMesh | null = null;
  let im0Leaf: THREE.InstancedMesh | null = null;
  let w0Wood: THREE.InstancedBufferAttribute | null = null;
  let w0Leaf: THREE.InstancedBufferAttribute | null = null;

  let im1Wood: THREE.InstancedMesh | null = null;
  let im1Leaf: THREE.InstancedMesh | null = null;
  let w1Wood: THREE.InstancedBufferAttribute | null = null;
  let w1Leaf: THREE.InstancedBufferAttribute | null = null;

  let loaded0 = false;
  let loaded1 = false;
  let tris0 = 0;
  let tris1 = 0;
  let pilotForcedLod: number | null = null;
  let pilotActiveLod = 0;
  let count0 = 0, count1 = 0, count2 = 0;
  const lastCamPos = new THREE.Vector3(1e9, 1e9, 1e9);

  const writeEntry = (
    im: THREE.InstancedMesh | null,
    attr: THREE.InstancedBufferAttribute | null,
    idx: number,
    e: TreeEntry,
  ) => {
    if (!im || !attr) return;
    im.setMatrixAt(idx, e.matrix);
    attr.setXYZW(idx, e.phase, e.swayAmp, e.bandFlag, e.tintShift);
  };

  const ranked = new Array<{ e: TreeEntry; d: number }>(total);
  for (let i = 0; i < total; i++) ranked[i] = { e: registry[i], d: 0 };

  const rebuildLods = (camPos: THREE.Vector3) => {
    for (let i = 0; i < total; i++) ranked[i].d = camPos.distanceTo(ranked[i].e.pos);
    ranked.sort((a, b) => a.d - b.d);

    let n0 = 0, n1 = 0, n2 = 0;
    for (let i = 0; i < total; i++) {
      const { e, d } = ranked[i];
      let tier: number;
      if (e.isPilot && pilotForcedLod !== null) {
        tier = pilotForcedLod;
      } else if (d < LOD0_MAX_DIST && n0 < LOD0_MAX_COUNT && loaded0) {
        tier = 0;
      } else if (d < LOD1_MAX_DIST && n1 < LOD1_MAX_COUNT && loaded1) {
        tier = 1;
      } else if (!loaded0 && !loaded1) {
        tier = 2;
      } else if (d < LOD1_MAX_DIST && loaded1 && n1 < LOD1_MAX_COUNT) {
        tier = 1;
      } else {
        tier = 2;
      }
      if (e.isPilot) pilotActiveLod = tier;
      if (tier === 0) {
        writeEntry(im0Wood, w0Wood, n0, e);
        writeEntry(im0Leaf, w0Leaf, n0, e);
        n0++;
      } else if (tier === 1) {
        writeEntry(im1Wood, w1Wood, n1, e);
        writeEntry(im1Leaf, w1Leaf, n1, e);
        n1++;
      } else {
        writeEntry(bbFront, bbWindF, n2, e);
        writeEntry(bbSide, bbWindS, n2, e);
        n2++;
      }
    }

    count0 = n0; count1 = n1; count2 = n2;
    if (im0Wood) { im0Wood.count = n0; im0Wood.instanceMatrix.needsUpdate = true; w0Wood!.needsUpdate = true; }
    if (im0Leaf) { im0Leaf.count = n0; im0Leaf.instanceMatrix.needsUpdate = true; w0Leaf!.needsUpdate = true; }
    if (im1Wood) { im1Wood.count = n1; im1Wood.instanceMatrix.needsUpdate = true; w1Wood!.needsUpdate = true; }
    if (im1Leaf) { im1Leaf.count = n1; im1Leaf.instanceMatrix.needsUpdate = true; w1Leaf!.needsUpdate = true; }
    bbFront.count = n2; bbFront.instanceMatrix.needsUpdate = true; bbWindF.needsUpdate = true;
    bbSide.count = n2; bbSide.instanceMatrix.needsUpdate = true; bbWindS.needsUpdate = true;
  };

  const cap0 = Math.min(total, LOD0_MAX_COUNT + 1);
  const cap1 = Math.min(total, LOD1_MAX_COUNT + 1);

  const loader = new GLTFLoader();
  loader.load(DIR + "neem_01_lod0.glb", (g) => {
    const { wood, leaf } = findMeshes(g.scene);
    let tri = 0;
    if (wood) {
      const wg = prepGeo(wood.geometry);
      tri += (wg.index ? wg.index.count : wg.attributes.position.count) / 3;
      w0Wood = attachWindAttr(wg, cap0);
      im0Wood = new THREE.InstancedMesh(wg, barkMat, cap0);
      im0Wood.castShadow = true; im0Wood.receiveShadow = true; im0Wood.frustumCulled = false; im0Wood.count = 0;
      root.add(im0Wood);
    }
    if (leaf) {
      const lg = prepGeo(leaf.geometry);
      tri += (lg.index ? lg.index.count : lg.attributes.position.count) / 3;
      w0Leaf = attachWindAttr(lg, cap0);
      im0Leaf = new THREE.InstancedMesh(lg, leafMat, cap0);
      im0Leaf.castShadow = true; im0Leaf.receiveShadow = true; im0Leaf.frustumCulled = false; im0Leaf.count = 0;
      im0Leaf.customDepthMaterial = leafDepth;
      root.add(im0Leaf);
    }
    tris0 = Math.round(tri);
    loaded0 = true;
    if (im0Wood) onReady?.(im0Wood);
    if (im0Leaf) onReady?.(im0Leaf);
    lastCamPos.set(1e9, 1e9, 1e9);
  });

  loader.load(DIR + "neem_01_lod1.glb", (g) => {
    const { wood, leaf } = findMeshes(g.scene);
    let tri = 0;
    if (wood) {
      const wg = prepGeo(wood.geometry);
      tri += (wg.index ? wg.index.count : wg.attributes.position.count) / 3;
      w1Wood = attachWindAttr(wg, cap1);
      im1Wood = new THREE.InstancedMesh(wg, barkMat, cap1);
      im1Wood.castShadow = true; im1Wood.receiveShadow = true; im1Wood.frustumCulled = false; im1Wood.count = 0;
      root.add(im1Wood);
    }
    if (leaf) {
      const lg = prepGeo(leaf.geometry);
      tri += (lg.index ? lg.index.count : lg.attributes.position.count) / 3;
      w1Leaf = attachWindAttr(lg, cap1);
      im1Leaf = new THREE.InstancedMesh(lg, leafMat, cap1);
      im1Leaf.castShadow = false; im1Leaf.receiveShadow = true; im1Leaf.frustumCulled = false; im1Leaf.count = 0;
      im1Leaf.customDepthMaterial = leafDepth;
      root.add(im1Leaf);
    }
    tris1 = Math.round(tri);
    loaded1 = true;
    if (im1Wood) onReady?.(im1Wood);
    if (im1Leaf) onReady?.(im1Leaf);
    lastCamPos.set(1e9, 1e9, 1e9);
  });

  // Initial LOD2 population immediately so distant trees never pop in blank
  rebuildLods(new THREE.Vector3(0, 0, 0));

  const sGeo = new THREE.BufferGeometry();
  sGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array([0, 0, 0, 0, 0, 0, 0, 0, 0]), 3));
  const sentinel = new THREE.Mesh(sGeo, new THREE.MeshBasicMaterial({ colorWrite: false, depthWrite: false, transparent: true, opacity: 0 }));
  sentinel.frustumCulled = false;
  sentinel.onBeforeRender = (_r, _s, cam) => {
    if ((cam as THREE.OrthographicCamera).isOrthographicCamera) return;
    if (cam.position.distanceToSquared(lastCamPos) > 16) {
      lastCamPos.copy(cam.position);
      rebuildLods(cam.position);
    }
  };
  root.add(sentinel);

  (window as unknown as Record<string, unknown>).__neemPilot = {
    setLod: (n: number | null) => {
      pilotForcedLod = n;
      lastCamPos.set(1e9, 1e9, 1e9);
      rebuildLods(new THREE.Vector3(pilotEntry?.x ?? -207.8, 2, pilotEntry?.z ?? -9.15));
      return pilotActiveLod;
    },
    state: () => ({
      loaded0,
      loaded1,
      activeLod: pilotActiveLod,
      tris0,
      tris1,
      tris2: 4,
      totalTrees: total,
      counts: { lod0: count0, lod1: count1, lod2: count2 },
      pos: pilotEntry ? [pilotEntry.x, pilotEntry.baseY, pilotEntry.z] : null,
      paintedBand: !!pilotEntry?.bandFlag,
    }),
  };
}
