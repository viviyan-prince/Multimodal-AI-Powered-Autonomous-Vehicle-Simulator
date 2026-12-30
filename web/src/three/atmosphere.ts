// Outdoor atmosphere, HDRI lighting (Poly Haven CC0 2K), Cascaded Shadow Maps (CSM), dusty haze,
// and subtle natural dash-cam post-processing (GTAO + very mild selective bloom + SMAA + OutputPass).
// Strictly screen-only PostFX: AICamera and Mirrors render directly to their own targets without AO/bloom/effects.
import * as THREE from "three";
import { RGBELoader } from "three/examples/jsm/loaders/RGBELoader.js";
import { CSM } from "three/examples/jsm/csm/CSM.js";
import { EffectComposer } from "three/examples/jsm/postprocessing/EffectComposer.js";
import { RenderPass } from "three/examples/jsm/postprocessing/RenderPass.js";
import { GTAOPass } from "three/examples/jsm/postprocessing/GTAOPass.js";
import { UnrealBloomPass } from "three/examples/jsm/postprocessing/UnrealBloomPass.js";
import { SMAAPass } from "three/examples/jsm/postprocessing/SMAAPass.js";
import { ShaderPass } from "three/examples/jsm/postprocessing/ShaderPass.js";
import { OutputPass } from "three/examples/jsm/postprocessing/OutputPass.js";
import { EGO_LAYER } from "./sensors";

/** Screen-only velocity-proportional motion blur shader (NEVER applied to AICamera or LiDAR).
 *  Zero blur when stationary (uStrength == 0). Keeps the central Cybercab hero crisp while
 *  streaking peripheral road/buildings proportionally to actual forward speed in chase/cinematic views. */
const MotionBlurShader = {
  uniforms: {
    tDiffuse: { value: null },
    uStrength: { value: 0.0 },
    uDir: { value: new THREE.Vector2(0.0, 1.0) },
    uCenter: { value: new THREE.Vector2(0.5, 0.56) },
    uRadial: { value: 1.0 },
  },
  vertexShader: /* glsl */ `
    varying vec2 vUv;
    void main() {
      vUv = uv;
      gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
    }
  `,
  fragmentShader: /* glsl */ `
    uniform sampler2D tDiffuse;
    uniform float uStrength;
    uniform vec2 uDir;
    uniform vec2 uCenter;
    uniform float uRadial;
    varying vec2 vUv;
    void main() {
      if (uStrength < 0.001) {
        gl_FragColor = texture2D(tDiffuse, vUv);
        return;
      }
      vec2 rel = vUv - uCenter;
      float dist = length(rel);
      // Keep the tracked hero vehicle sharp in the centre; streak builds gently toward frame edges
      float edgeMask = smoothstep(0.16, 0.62, dist);
      vec2 vel = mix(uDir, normalize(rel + vec2(0.0001)), uRadial) * uStrength * edgeMask * 0.014;
      vec4 acc = texture2D(tDiffuse, vUv) * 0.24;
      acc += texture2D(tDiffuse, clamp(vUv + vel * 0.35, 0.001, 0.999)) * 0.20;
      acc += texture2D(tDiffuse, clamp(vUv + vel * 0.72, 0.001, 0.999)) * 0.14;
      acc += texture2D(tDiffuse, clamp(vUv + vel * 1.10, 0.001, 0.999)) * 0.08;
      acc += texture2D(tDiffuse, clamp(vUv - vel * 0.35, 0.001, 0.999)) * 0.18;
      acc += texture2D(tDiffuse, clamp(vUv - vel * 0.75, 0.001, 0.999)) * 0.10;
      acc += texture2D(tDiffuse, clamp(vUv - vel * 1.15, 0.001, 0.999)) * 0.06;
      gl_FragColor = acc;
    }
  `,
};

export interface HdriPack {
  bg: THREE.Texture;
  env: THREE.Texture;
}

function makeNightSkyTex(): THREE.CanvasTexture {
  const c = document.createElement("canvas");
  c.width = 16; c.height = 512;
  const x = c.getContext("2d")!;
  // Authentic Indian urban night sky: dark slate-indigo zenith fading to warm smoggy amber-slate horizon
  const g = x.createLinearGradient(0, 0, 0, 512);
  g.addColorStop(0.0, "#05080f");
  g.addColorStop(0.32, "#0b111e");
  g.addColorStop(0.46, "#161d2c");
  g.addColorStop(0.51, "#2a272a"); // faint urban light-pollution glow on horizon
  g.addColorStop(0.56, "#14161b");
  g.addColorStop(1.0, "#0c0d10");
  x.fillStyle = g; x.fillRect(0, 0, 16, 512);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.mapping = THREE.EquirectangularReflectionMapping;
  return t;
}

export class OutdoorAtmosphere {
  private day: HdriPack | null = null;
  private dusk: HdriPack | null = null;
  private nightEnv: THREE.Texture | null = null;
  private nightBg: THREE.CanvasTexture;
  private activeSlot: "day" | "dusk" | "night" | null = null;
  ready = false;

  constructor(private renderer: THREE.WebGLRenderer, private scene: THREE.Scene) {
    this.nightBg = makeNightSkyTex();
  }

  async load(): Promise<void> {
    const rgbe = new RGBELoader();
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    const loadOne = async (url: string): Promise<HdriPack> => {
      const tex = await rgbe.loadAsync(url);
      tex.mapping = THREE.EquirectangularReflectionMapping;
      const env = pmrem.fromEquirectangular(tex).texture;
      return { bg: tex, env };
    };
    const [day, dusk, night] = await Promise.all([
      loadOne("/assets/hdri/day_sky.hdr").catch(() => null),
      loadOne("/assets/hdri/dusk_sky.hdr").catch(() => null),
      loadOne("/assets/hdri/night_street.hdr").catch(() => null),
    ]);
    pmrem.dispose();
    this.day = day ?? dusk;
    this.dusk = dusk ?? day;
    this.nightEnv = night?.env ?? dusk?.env ?? day?.env ?? null;
    this.ready = !!(this.day || this.dusk || this.nightEnv);
  }

  /** Apply matching outdoor HDRI sky + IBL for the current solar elevation (replaces RoomEnvironment). */
  apply(elevDeg: number, azRad: number, nightFrac: number, goldenFrac: number) {
    if (!this.ready) return false;
    const slot: "day" | "dusk" | "night" = nightFrac > 0.6 ? "night" : goldenFrac > 0.35 || elevDeg < 12 ? "dusk" : "day";
    if (slot !== "night" && !(slot === "dusk" ? this.dusk : this.day)) return false;
    if (slot !== this.activeSlot) {
      this.activeSlot = slot;
      if (slot === "night") {
        this.scene.environment = this.nightEnv;
        this.scene.background = this.nightBg; // clean dark urban night sky (no giant blurry street-lamp orbs)
      } else {
        const pack = slot === "dusk" ? this.dusk : this.day;
        if (pack) {
          this.scene.environment = pack.env;
          this.scene.background = pack.bg;
        }
      }
    }
    this.scene.backgroundBlurriness = slot === "night" ? 0.0 : 0.02;
    this.scene.backgroundIntensity = slot === "night" ? 0.85 : slot === "dusk" ? 0.72 : 0.82;
    this.scene.backgroundRotation.set(0, azRad - Math.PI * 0.45, 0);
    this.scene.environmentRotation.set(0, azRad - Math.PI * 0.45, 0);
    // Natural shadow contrast: day IBL fills shadows gently; night stays genuinely dark lit by lamps
    this.scene.environmentIntensity = slot === "night" ? 0.22 : slot === "dusk" ? 0.52 : 0.62;
    return true;
  }
}

/** Chain CSM shader setup onto materials that already use onBeforeCompile (e.g., antiTile / dust). */
export function setupCsmMaterial(csm: CSM | null, mat: THREE.Material | null | undefined) {
  if (!csm || !mat) return;
  const std = mat as THREE.MeshStandardMaterial;
  if (!std.isMeshStandardMaterial && !(mat as THREE.MeshPhysicalMaterial).isMeshPhysicalMaterial && !(mat as THREE.MeshLambertMaterial).isMeshLambertMaterial) return;
  if (std.userData?.__csmWired) return;
  const prevCompile = std.onBeforeCompile;
  const prevKeyFn = std.customProgramCacheKey;
  csm.setupMaterial(std);
  const csmCompile = std.onBeforeCompile;
  std.onBeforeCompile = function (shader, renderer) {
    if (prevCompile) prevCompile.call(this, shader, renderer);
    if (csmCompile) csmCompile.call(this, shader, renderer);
  };
  std.customProgramCacheKey = function () {
    const k0 = prevKeyFn ? prevKeyFn.call(this) : "";
    return `${k0}|csm${csm.cascades}`;
  };
  std.userData = { ...std.userData, __csmWired: true };
  std.needsUpdate = true;
}

export function createCsm(scene: THREE.Scene, camera: THREE.PerspectiveCamera, quality: "low" | "med" | "high" | "ultra"): CSM | null {
  if (quality === "low") return null;
  const cascades = quality === "ultra" ? 3 : 2;
  const mapSize = quality === "ultra" ? 2048 : 1024;
  const csm = new CSM({
    maxFar: quality === "ultra" ? 165 : 105,
    cascades,
    mode: "practical",
    parent: scene,
    shadowMapSize: mapSize,
    lightDirection: new THREE.Vector3(-0.55, -0.62, -0.56).normalize(),
    camera,
    shadowBias: -0.0006,
    lightIntensity: 2.8,
  });
  csm.fade = true;
  for (const light of csm.lights) {
    light.shadow.normalBias = 0.032;
    light.shadow.camera.layers.enable(EGO_LAYER);
  }
  return csm;
}

export interface ScreenPostFx {
  composer: EffectComposer;
  gtao: GTAOPass | null;
  bloom: UnrealBloomPass | null;
  smaa: SMAAPass | null;
  lastCalls: number;
  lastTris: number;
  render: () => void;
  setSize: (w: number, h: number, pr: number) => void;
  setNight: (nightFrac: number) => void;
  setMotion: (speedMps: number, dirX?: number, dirY?: number, isExterior?: boolean) => void;
}

/** Subtle dash-cam post-processing pipeline (driver/chase screen ONLY — never AI camera).
 *  - low / med: direct hardware-AA render (zero post-FX overhead, rock-solid 60 FPS).
 *  - high: MSAA HalfFloat target + half-res selective bloom + OutputPass (crisp thin wires, ~2x faster than SMAA+full bloom).
 *  - ultra: MSAA off + 0.4x GTAO + half-res bloom + SMAAPass + OutputPass. */
export function createPostFx(
  renderer: THREE.WebGLRenderer,
  scene: THREE.Scene,
  camera: THREE.PerspectiveCamera,
  quality: "low" | "med" | "high" | "ultra",
): ScreenPostFx {
  const w = innerWidth, h = innerHeight, pr = renderer.getPixelRatio();
  const useComposer = quality === "high" || quality === "ultra";
  const samples = quality === "high" ? 4 : 0;
  const rt = new THREE.WebGLRenderTarget(Math.max(1, Math.floor(w * pr)), Math.max(1, Math.floor(h * pr)), {
    type: THREE.HalfFloatType,
    samples,
  });
  const composer = new EffectComposer(renderer, rt);
  composer.setPixelRatio(pr);
  composer.setSize(w, h);

  const fx: ScreenPostFx = {
    composer,
    gtao: null,
    bloom: null,
    smaa: null,
    lastCalls: 0,
    lastTris: 0,
    render: () => {
      if (!useComposer) {
        renderer.render(scene, camera);
        fx.lastCalls = renderer.info.render.calls;
        fx.lastTris = renderer.info.render.triangles;
      } else {
        composer.render();
      }
    },
    setSize: () => {},
    setNight: () => {},
    setMotion: () => {},
  };

  const renderPass = new RenderPass(scene, camera);
  const origRender = renderPass.render.bind(renderPass);
  renderPass.render = (...args) => {
    origRender(...args);
    // Snapshot REAL scene draw calls & triangles before OutputPass overwrites renderer.info!
    fx.lastCalls = renderer.info.render.calls;
    fx.lastTris = renderer.info.render.triangles;
  };
  composer.addPass(renderPass);

  let gtao: GTAOPass | null = null;
  if (quality === "ultra") {
    const aoScale = 0.4;
    gtao = new GTAOPass(scene, camera, Math.max(1, Math.floor(w * aoScale)), Math.max(1, Math.floor(h * aoScale)));
    gtao.output = GTAOPass.OUTPUT.Default;
    gtao.blendIntensity = 0.44;
    gtao.updateGtaoMaterial({
      radius: 0.55,
      distanceExponent: 1.8,
      thickness: 1.0,
      scale: 1.0,
      samples: 10,
      distanceFallOff: 0.9,
      screenSpaceRadius: false,
    });
    gtao.updatePdMaterial({
      lumaPhi: 10,
      depthPhi: 2,
      normalPhi: 3,
      radius: 2,
      radiusExponent: 1.5,
      rings: 2,
      samples: 4,
    });
    composer.addPass(gtao);
  }

  // Half-res selective bloom: visually identical soft lamp halos at 1/4 pixel cost (zero white blowout!)
  const bloom = new UnrealBloomPass(new THREE.Vector2(Math.max(1, Math.floor(w / 2)), Math.max(1, Math.floor(h / 2))), 0.08, 0.25, 1.55);
  composer.addPass(bloom);

  // SMAAPass only on ultra (where GTAO disables HW MSAA); high uses 4x hardware MSAA (crisper power lines & ~2x faster!)
  let smaa: SMAAPass | null = null;
  if (quality === "ultra") {
    smaa = new SMAAPass();
    composer.addPass(smaa);
  }

  // Screen-only velocity-based motion blur pass (bypassed completely at rest for zero FPS cost; never on AI camera!)
  const motionPass = new ShaderPass(MotionBlurShader);
  motionPass.enabled = false;
  composer.addPass(motionPass);

  // OutputPass strictly last (handles active toneMapping + exposure + sRGB encoding)
  const outPass = new OutputPass();
  composer.addPass(outPass);

  fx.gtao = gtao;
  fx.bloom = bloom;
  fx.smaa = smaa;
  fx.setSize = (nw: number, nh: number, npr: number) => {
    composer.setPixelRatio(npr);
    composer.setSize(nw, nh);
    const s = 0.4;
    if (gtao) gtao.setSize(Math.max(1, Math.floor(nw * s)), Math.max(1, Math.floor(nh * s)));
    bloom.setSize(Math.max(1, Math.floor(nw / 2)), Math.max(1, Math.floor(nh / 2)));
  };
  fx.setNight = (nightFrac: number) => {
    bloom.strength = 0.07 + nightFrac * 0.06;
    bloom.threshold = 1.6 - nightFrac * 0.15;
    if (gtao) gtao.blendIntensity = 0.46 - nightFrac * 0.18;
  };
  fx.setMotion = (speedMps: number, dirX = 0, dirY = 1, isExterior = true) => {
    const sp = Math.abs(speedMps);
    // Gradual ramp starting above 3.5 m/s (~12.6 km/h), gentle subtle cinematic peak at ~35 m/s (126 km/h)
    const raw = THREE.MathUtils.clamp((sp - 3.5) / 30.0, 0.0, 1.0);
    const strength = raw * raw * (isExterior ? 1.0 : 0.45);
    motionPass.enabled = strength > 0.001;
    motionPass.uniforms.uStrength.value = strength;
    motionPass.uniforms.uDir.value.set(dirX, dirY);
    motionPass.uniforms.uRadial.value = isExterior ? 0.82 : 1.0;
    motionPass.uniforms.uCenter.value.set(0.5, isExterior ? 0.56 : 0.48);
  };
  return fx;
}
