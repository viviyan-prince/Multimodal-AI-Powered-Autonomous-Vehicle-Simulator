import * as THREE from "three";
import { canvasTex, rnd } from "./kit";
import { WEATHER_TIME, WEATHER_WETNESS } from "./weather";

export type TreeSpecies = "neem" | "banyan" | "raintree" | "gulmohar" | "copperpod" | "palm";

export interface VegMaterials {
  bark: THREE.MeshStandardMaterial;
  palmBark: THREE.MeshStandardMaterial;
  foliage: Record<Exclude<TreeSpecies, "palm" | "banyan" | "raintree"> | "broad", THREE.MeshStandardMaterial>;
  palmFrond: THREE.MeshStandardMaterial;
}

export const VEG_SUN_DIR = { value: new THREE.Vector3(0.58, 0.64, -0.50).normalize() };
let cachedVeg: VegMaterials | null = null;

function makeBarkNormal(sizeW: number, sizeH: number, isPalm: boolean): THREE.CanvasTexture {
  const c = document.createElement("canvas");
  c.width = sizeW; c.height = sizeH;
  const ctx = c.getContext("2d")!;
  const img = ctx.createImageData(sizeW, sizeH);
  const h = new Float32Array(sizeW * sizeH);
  for (let y = 0; y < sizeH; y++) {
    for (let x = 0; x < sizeW; x++) {
      if (isPalm) {
        h[y * sizeW + x] = Math.sin((y / sizeH) * Math.PI * 52) * 0.55 + (Math.sin(x * 0.4 + y * 0.2) * 0.2);
      } else {
        const ridge = Math.sin(x * 0.26 + Math.sin(y * 0.04) * 2.1) * 0.45;
        const crack = Math.sin(x * 0.71 - y * 0.08) * 0.25;
        const grit = Math.sin(x * 1.9 + y * 1.1) * 0.15;
        h[y * sizeW + x] = ridge + crack + grit;
      }
    }
  }
  for (let y = 0; y < sizeH; y++) {
    const ym = (y - 1 + sizeH) % sizeH, yp = (y + 1) % sizeH;
    for (let x = 0; x < sizeW; x++) {
      const xm = (x - 1 + sizeW) % sizeW, xp = (x + 1) % sizeW;
      const dx = (h[y * sizeW + xp] - h[y * sizeW + xm]) * 1.8;
      const dy = (h[yp * sizeW + x] - h[ym * sizeW + x]) * 1.8;
      const inv = 1 / Math.hypot(dx, dy, 1);
      const o = (y * sizeW + x) * 4;
      img.data[o] = Math.round((-dx * inv * 0.5 + 0.5) * 255);
      img.data[o + 1] = Math.round((-dy * inv * 0.5 + 0.5) * 255);
      img.data[o + 2] = Math.round((inv * 0.5 + 0.5) * 255);
      img.data[o + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.NoColorSpace;
  t.anisotropy = 8;
  return t;
}

function makeBarkAlbedo(isPalm: boolean): THREE.CanvasTexture {
  return canvasTex(256, 512, (x, w, h) => {
    x.fillStyle = isPalm ? "#5d5246" : "#4b3e30";
    x.fillRect(0, 0, w, h);
    if (isPalm) {
      for (let y = 0; y < h; y += 10) {
        x.fillStyle = y % 20 === 0 ? "rgba(38,32,26,0.45)" : "rgba(128,116,96,0.28)";
        x.fillRect(0, y, w, 4);
      }
    } else {
      for (let i = 0; i < 650; i++) {
        const px = rnd() * w, py = rnd() * h, lh = 16 + rnd() * 58;
        x.fillStyle = rnd() < 0.62 ? `rgba(26,20,14,${0.25 + rnd() * 0.35})` : `rgba(116,102,82,${0.18 + rnd() * 0.25})`;
        x.fillRect(px, py, 1.5 + rnd() * 3.5, lh);
      }
      for (let i = 0; i < 36; i++) {
        x.fillStyle = `rgba(92,102,76,${0.08 + rnd() * 0.12})`;
        x.beginPath(); x.ellipse(rnd() * w, rnd() * h, 10 + rnd() * 20, 6 + rnd() * 14, rnd() * 3, 0, 7); x.fill();
      }
    }
  });
}

function makeLeafAtlas(kind: "neem" | "broad" | "gulmohar" | "copperpod"): THREE.CanvasTexture {
  const tex = canvasTex(512, 512, (x) => {
    x.clearRect(0, 0, 512, 512);
    const drawTwig = (bx: number, by: number, len: number, ang: number, blossoms: string | null) => {
      x.save(); x.translate(bx, by); x.rotate(ang);
      x.strokeStyle = "#4d3d29"; x.lineWidth = 4.5;
      x.beginPath(); x.moveTo(0, 0); x.quadraticCurveTo(len * 0.45, -10, len, 4); x.stroke();
      const pairs = kind === "broad" ? 5 : 9;
      for (let i = 1; i <= pairs; i++) {
        const t = i / (pairs + 0.5);
        const px = t * len, py = Math.sin(t * 3.1) * -6;
        for (const sgn of [-1, 1]) {
          x.save(); x.translate(px, py); x.rotate(sgn * (kind === "broad" ? 0.85 : 1.08));
          const ll = (kind === "broad" ? 46 : 30) * (1.05 - Math.abs(t - 0.55) * 0.55);
          const lw = kind === "broad" ? 18 : 7.5;
          const greens = kind === "neem" ? ["#3b5e2a", "#466e30", "#557d34", "#2e4b20", "#628638"]
            : kind === "broad" ? ["#26481f", "#315826", "#3d682d", "#1e3a18", "#4d7434"]
            : ["#355827", "#446a2f", "#4f7732", "#2d4c21"];
          x.fillStyle = greens[Math.floor(rnd() * greens.length)];
          x.beginPath(); x.moveTo(0, 0);
          x.quadraticCurveTo(ll * 0.45, -lw, ll, 0);
          x.quadraticCurveTo(ll * 0.45, lw, 0, 0); x.fill();
          x.strokeStyle = "rgba(180,200,120,0.3)"; x.lineWidth = 1;
          x.beginPath(); x.moveTo(0, 0); x.lineTo(ll * 0.88, 0); x.stroke();
          x.restore();
        }
      }
      if (blossoms && rnd() < 0.72) {
        const palette = blossoms === "red" ? ["#c83820", "#df4a24", "#e86328", "#b52b18"] : ["#d9a61e", "#ebc02c", "#f2cf46", "#c48d18"];
        for (let b = 0; b < 9; b++) {
          x.fillStyle = palette[Math.floor(rnd() * palette.length)];
          x.beginPath(); x.arc(len * (0.45 + rnd() * 0.5), (rnd() - 0.5) * 44, 6 + rnd() * 7, 0, 7); x.fill();
        }
      }
      x.restore();
    };
    const bCol = kind === "gulmohar" ? "red" : kind === "copperpod" ? "yellow" : null;
    for (let k = 0; k < 14; k++) {
      const a = (k / 14) * Math.PI * 2 + (rnd() - 0.5) * 0.35;
      drawTwig(256 + Math.cos(a) * 18, 256 + Math.sin(a) * 18, 150 + rnd() * 70, a, bCol);
    }
    for (let k = 0; k < 6; k++) drawTwig(256, 256, 100 + rnd() * 45, rnd() * 6.28, bCol);
  }, true, false);
  tex.anisotropy = 8;
  return tex;
}

function makePalmFrondTex(): THREE.CanvasTexture {
  const tex = canvasTex(256, 512, (x) => {
    x.clearRect(0, 0, 256, 512);
    x.strokeStyle = "#5c6830"; x.lineWidth = 7;
    x.beginPath(); x.moveTo(128, 508); x.lineTo(128, 18); x.stroke();
    const n = 28;
    for (let i = 0; i < n; i++) {
      const t = i / (n - 1), y = 492 - t * 462;
      const len = Math.sin(Math.pow(t, 0.72) * Math.PI) * 114 + 14;
      for (const sgn of [-1, 1]) {
        x.fillStyle = rnd() < 0.5 ? "#385b24" : rnd() < 0.7 ? "#4a6f2e" : "#2d4a1e";
        x.beginPath(); x.moveTo(128, y);
        x.quadraticCurveTo(128 + sgn * len * 0.55, y - 10, 128 + sgn * len, y + 14);
        x.quadraticCurveTo(128 + sgn * len * 0.45, y + 5, 128, y + 5); x.fill();
      }
    }
  }, true, false);
  tex.anisotropy = 8;
  return tex;
}

function wireBarkShader(mat: THREE.MeshStandardMaterial, key: string, swayScale: number) {
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uTime = WEATHER_TIME;
    shader.uniforms.uWet = WEATHER_WETNESS;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nuniform float uTime;\nuniform float uWet;")
      .replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vec3 baseW = vec3(modelMatrix[3].x, modelMatrix[3].y, modelMatrix[3].z);
        float ph = baseW.x * 0.43 + baseW.z * 0.37;
        float gust = 1.0 + uWet * 0.75 + 0.36 * sin(uTime * 0.38 + ph * 0.7);
        float mask = smoothstep(0.6, 4.4, transformed.y);
        float trunkS = sin(uTime * 0.95 + ph + transformed.y * 0.25) * 0.055 * ${swayScale.toFixed(2)} * gust * mask;
        transformed.x += trunkS;
        transformed.z += trunkS * 0.62 + cos(uTime * 0.78 + ph * 1.1) * 0.025 * ${swayScale.toFixed(2)} * gust * mask;`,
      );
  };
  mat.customProgramCacheKey = () => `veg_bark_wind_${key}_v2`;
}

function wireFoliageShader(mat: THREE.MeshStandardMaterial, key: string, swayScale: number) {
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uTime = WEATHER_TIME;
    shader.uniforms.uWet = WEATHER_WETNESS;
    shader.uniforms.uSunDir = VEG_SUN_DIR;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nuniform float uTime;\nuniform float uWet;\nvarying float vLeafH;\nvarying vec3 vVegW;")
      .replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vec3 baseW = vec3(modelMatrix[3].x, modelMatrix[3].y, modelMatrix[3].z);
        vec4 wOrig = modelMatrix * vec4(transformed, 1.0);
        vLeafH = clamp((wOrig.y - 1.2) / 6.0, 0.0, 1.0);
        float mask = smoothstep(0.6, 3.6, transformed.y);
        float ph = baseW.x * 0.43 + baseW.z * 0.37;
        float lph = ph + wOrig.x * 0.65 + wOrig.z * 0.58 + wOrig.y * 0.35;
        float gust = 1.0 + uWet * 0.75 + 0.36 * sin(uTime * 0.38 + ph * 0.7);
        float amp = ${swayScale.toFixed(2)} * gust * mask;
        float trunkS = sin(uTime * 0.95 + ph + transformed.y * 0.25) * 0.055 * amp;
        float branchS = sin(uTime * 1.48 + lph * 0.42) * 0.095 * amp;
        float flut = (sin(uTime * 4.4 + lph * 2.1) * 0.028 + cos(uTime * 6.8 + lph * 3.1) * 0.015) * amp;
        transformed.x += trunkS + branchS + flut;
        transformed.y += sin(uTime * 3.6 + lph * 1.8) * 0.018 * amp;
        transformed.z += trunkS * 0.62 + branchS * 0.68 + flut * 0.75 + cos(uTime * 0.78 + ph * 1.1) * 0.025 * amp;
        vVegW = (modelMatrix * vec4(transformed, 1.0)).xyz;`,
      );
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform vec3 uSunDir;\nvarying float vLeafH;\nvarying vec3 vVegW;")
      .replace(
        "#include <lights_fragment_end>",
        `#include <lights_fragment_end>
        // Live sun-direction backlit foliage translucency (fades smoothly to zero at night) + lower-canopy AO
        vec3 sunDir = normalize(uSunDir);
        float dayLit = smoothstep(0.0, 0.22, sunDir.y);
        vec3 vDir = normalize(cameraPosition - vVegW);
        float trans = (pow(clamp(dot(-vDir, sunDir), 0.0, 1.0), 2.2) * 0.44 + 0.12) * dayLit;
        float aoLeaf = mix(0.64, 1.08, vLeafH);
        reflectedLight.indirectDiffuse *= aoLeaf;
        reflectedLight.directDiffuse += diffuseColor.rgb * vec3(0.32, 0.40, 0.10) * trans * vLeafH;`,
      );
  };
  mat.customProgramCacheKey = () => `veg_foliage_${key}_v3`;
}

export function getVegMaterials(): VegMaterials {
  if (cachedVeg) return cachedVeg;
  const bark = new THREE.MeshStandardMaterial({
    map: makeBarkAlbedo(false), normalMap: makeBarkNormal(128, 256, false), normalScale: new THREE.Vector2(1.2, 1.2), roughness: 0.95, metalness: 0.0,
  });
  wireBarkShader(bark, "broad", 0.92);
  const palmBark = new THREE.MeshStandardMaterial({
    map: makeBarkAlbedo(true), normalMap: makeBarkNormal(128, 256, true), normalScale: new THREE.Vector2(1.1, 1.1), roughness: 0.94, metalness: 0.0,
  });
  wireBarkShader(palmBark, "palm", 1.30);
  const mkLeaf = (tex: THREE.CanvasTexture, key: string, sway: number) => {
    const m = new THREE.MeshStandardMaterial({ map: tex, alphaTest: 0.42, side: THREE.DoubleSide, roughness: 0.78, metalness: 0.0 });
    wireFoliageShader(m, key, sway);
    return m;
  };
  cachedVeg = {
    bark,
    palmBark,
    foliage: {
      neem: mkLeaf(makeLeafAtlas("neem"), "neem", 1.0),
      broad: mkLeaf(makeLeafAtlas("broad"), "broad", 0.78),
      gulmohar: mkLeaf(makeLeafAtlas("gulmohar"), "gulmohar", 1.05),
      copperpod: mkLeaf(makeLeafAtlas("copperpod"), "copperpod", 0.95),
    },
    palmFrond: mkLeaf(makePalmFrondTex(), "palm", 1.35),
  };
  return cachedVeg;
}

function limbMesh(parent: THREE.Object3D, p0: THREE.Vector3, p1: THREE.Vector3, r0: number, r1: number, mat: THREE.Material, segs = 7) {
  const dir = p1.clone().sub(p0);
  const len = dir.length();
  const g = new THREE.CylinderGeometry(r1, r0, len, segs);
  const m = new THREE.Mesh(g, mat);
  m.position.copy(p0).addScaledVector(dir, 0.5);
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
}

/** Build a natural, multi-species Indian urban tree with curved trunk, forked branches,
 *  botanical alpha-cutout leaf cards, root flare, and optional banyan aerial prop roots. */
export function buildIndianTree(species: TreeSpecies, x: number, baseY: number, z: number, scale = 1): THREE.Group {
  const vm = getVegMaterials();
  const g = new THREE.Group();
  g.position.set(x, baseY, z);
  g.rotation.y = rnd() * Math.PI * 2;

  if (species === "palm") {
    const h = (7.2 + rnd() * 3.4) * scale;
    const curve = new THREE.QuadraticBezierCurve3(
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3((rnd() - 0.5) * 0.9 * scale, h * 0.5, (rnd() - 0.5) * 0.5 * scale),
      new THREE.Vector3((rnd() - 0.5) * 1.4 * scale, h, (rnd() - 0.5) * 0.8 * scale),
    );
    const pts = curve.getPoints(7);
    for (let i = 0; i < pts.length - 1; i++) {
      const r0 = (0.22 - i * 0.015) * scale;
      const r1 = (0.22 - (i + 1) * 0.015) * scale;
      limbMesh(g, pts[i], pts[i + 1], r0, r1, vm.palmBark, 8);
    }
    const top = pts[pts.length - 1];
    // Cluster of green coconuts
    const nutMat = new THREE.MeshStandardMaterial({ color: 0x4e6128, roughness: 0.72 });
    for (let n = 0; n < 4; n++) {
      const a = (n / 4) * Math.PI * 2;
      const nut = new THREE.Mesh(new THREE.SphereGeometry(0.11 * scale, 8, 7), nutMat);
      nut.position.set(top.x + Math.cos(a) * 0.16 * scale, top.y - 0.22 * scale, top.z + Math.sin(a) * 0.16 * scale);
      g.add(nut);
    }
    // 11 arching pinnate fronds
    const fGeo = new THREE.PlaneGeometry(1.15 * scale, 3.6 * scale, 2, 5);
    const fp = fGeo.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < fp.count; i++) {
      const py = fp.getY(i);
      const t = (py / (3.6 * scale)) + 0.5; // 0 base -> 1 tip
      fp.setZ(i, -t * t * 1.45 * scale);
    }
    fGeo.computeVertexNormals();
    fGeo.translate(0, 1.75 * scale, 0);
    for (let k = 0; k < 11; k++) {
      const a = (k / 11) * Math.PI * 2 + (rnd() - 0.5) * 0.25;
      const fr = new THREE.Mesh(fGeo, vm.palmFrond);
      fr.position.copy(top);
      fr.rotation.set(0.55 + (k % 3) * 0.22, a, 0, "YXZ");
      fr.castShadow = true; fr.receiveShadow = true;
      g.add(fr);
    }
    return g;
  }

  const isWide = species === "banyan" || species === "raintree";
  const isBlossom = species === "gulmohar" || species === "copperpod";
  const h = (isWide ? 4.8 + rnd() * 1.6 : species === "neem" ? 5.2 + rnd() * 1.8 : 4.6 + rnd() * 1.5) * scale;
  const baseR = (isWide ? 0.34 : 0.24) * scale;

  // Tapered slightly curved trunk with subtle root flare
  const p0 = new THREE.Vector3(0, -0.05, 0);
  const pMid = new THREE.Vector3((rnd() - 0.5) * 0.35 * scale, h * 0.36, (rnd() - 0.5) * 0.35 * scale);
  const pTop = new THREE.Vector3(pMid.x + (rnd() - 0.5) * 0.3 * scale, h * 0.62, pMid.z + (rnd() - 0.5) * 0.3 * scale);
  limbMesh(g, p0, pMid, baseR * 1.28, baseR * 0.85, vm.bark, 9);
  limbMesh(g, pMid, pTop, baseR * 0.85, baseR * 0.60, vm.bark, 8);

  const lMat = species === "gulmohar" ? vm.foliage.gulmohar
    : species === "copperpod" ? vm.foliage.copperpod
    : species === "neem" ? vm.foliage.neem
    : vm.foliage.broad;

  const nLimbs = isWide ? 6 : 5;
  const cardGeo = new THREE.PlaneGeometry(1, 0.92, 2, 2);
  // Gently dish leaf cards so they catch sunlight organically from all angles
  const cp = cardGeo.attributes.position as THREE.BufferAttribute;
  for (let i = 0; i < cp.count; i++) cp.setZ(i, -(cp.getX(i) ** 2 + cp.getY(i) ** 2) * 0.32);
  cardGeo.computeVertexNormals();

  for (let i = 0; i < nLimbs; i++) {
    const ang = (i / nLimbs) * Math.PI * 2 + (rnd() - 0.5) * 0.55;
    const reach = (isWide ? 2.4 + rnd() * 0.9 : 1.65 + rnd() * 0.7) * scale;
    const ly = h * (isWide ? 0.84 : 0.92) + (rnd() - 0.4) * 1.1 * scale;
    const tip = new THREE.Vector3(pTop.x + Math.cos(ang) * reach, ly, pTop.z + Math.sin(ang) * reach);
    limbMesh(g, pTop, tip, baseR * 0.44, baseR * 0.16, vm.bark, 6);

    // Banyan hanging aerial prop roots off wide limbs
    if (species === "banyan" && i % 2 === 0) {
      const rx = THREE.MathUtils.lerp(pTop.x, tip.x, 0.62);
      const rz = THREE.MathUtils.lerp(pTop.z, tip.z, 0.62);
      const ry = THREE.MathUtils.lerp(pTop.y, tip.y, 0.62);
      limbMesh(g, new THREE.Vector3(rx, 0, rz), new THREE.Vector3(rx + (rnd() - 0.5) * 0.12, ry, rz + (rnd() - 0.5) * 0.12), 0.05 * scale, 0.035 * scale, vm.bark, 5);
    }

    // Secondary twigs + dense overlapping alpha-cutout botanical leaf spray clusters
    const sprays = isWide ? 7 : 6;
    for (let s = 0; s < sprays; s++) {
      const sa = ang + (rnd() - 0.5) * 1.6;
      const sr = (0.35 + rnd() * 1.15) * scale;
      const cardScale = ((isBlossom ? 2.3 : 2.15) + rnd() * 0.85) * scale;
      const m = new THREE.Mesh(cardGeo, lMat);
      m.position.set(
        tip.x + Math.cos(sa) * sr * 0.75,
        tip.y + (rnd() - 0.35) * 1.15 * scale,
        tip.z + Math.sin(sa) * sr * 0.75,
      );
      m.scale.setScalar(cardScale);
      m.rotation.set((rnd() - 0.5) * 1.4, rnd() * 6.28, (rnd() - 0.5) * 1.1);
      m.castShadow = true; m.receiveShadow = true;
      g.add(m);
    }
  }
  // Crown apex leaf cards
  for (let c = 0; c < 6; c++) {
    const m = new THREE.Mesh(cardGeo, lMat);
    m.position.set(pTop.x + (rnd() - 0.5) * 1.6 * scale, h + (0.25 + rnd() * 1.0) * scale, pTop.z + (rnd() - 0.5) * 1.6 * scale);
    m.scale.setScalar((2.4 + rnd() * 0.7) * scale);
    m.rotation.set((rnd() - 0.5) * 1.1, rnd() * 6.28, (rnd() - 0.5) * 0.9);
    m.castShadow = true; m.receiveShadow = true;
    g.add(m);
  }
  return g;
}
