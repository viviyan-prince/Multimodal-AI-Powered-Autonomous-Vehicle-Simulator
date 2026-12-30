// Hero autonomous vehicle: Tesla Cybercab robotaxi.
// Combines Reference 2 (5thDimension) exterior design identity (satin champagne-gold clearcoat paint,
// aero disc wheel covers, gloss-black splitters, full-width front/rear LED light bars) with Reference 1
// (DanielTheurich) full interior, separated wheels, and exact butterfly-door hinge pivots & quaternions.
// Strictly lives on EGO_LAYER so the AI perception camera and LiDAR are completely unaffected.
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { canvasTex } from "./kit";
import { EGO_LAYER } from "./sensors";
import { getPbrBank } from "./pbr";
import { WEATHER_WETNESS } from "./weather";

interface CybercabMeta {
  tris_total: number;
  door_left: { pivot_three: [number, number, number]; delta_quat_three_xyzw: [number, number, number, number] };
  door_right: { pivot_three: [number, number, number]; delta_quat_three_xyzw: [number, number, number, number] };
  screen_bbox_three: { min: [number, number, number]; max: [number, number, number] } | null;
}

export interface CybercabRig {
  root: THREE.Group;
  wheels: { steer: THREE.Group | null; spin: THREE.Group }[];
  setDoor: (v: number) => void;
  setLights: (headOn: boolean, braking: boolean, indLeft: boolean, indRight: boolean, night: number, doorPos: number) => void;
  setInteriorMode: (inside: boolean) => void;
  setExteriorVisible: (on: boolean) => void;
  setEnvMap: (env: THREE.Texture | null) => void;
  meta: CybercabMeta;
}

const WHEEL_DEFS = [
  { prefix: "Tire_FL", steer: true },
  { prefix: "Tire_FR", steer: true },
  { prefix: "Tire_BL", steer: false },
  { prefix: "Tire_BR", steer: false },
];

function applyDustShader(mat: THREE.MeshStandardMaterial) {
  const prev = mat.onBeforeCompile;
  mat.onBeforeCompile = (shader, renderer) => {
    if (prev) prev(shader, renderer);
    shader.uniforms.uWetness = WEATHER_WETNESS;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying float vCabY;")
      .replace("#include <worldpos_vertex>", "#include <worldpos_vertex>\nvCabY = (modelMatrix * vec4(transformed, 1.0)).y;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform float uWetness;\nvarying float vCabY;")
      .replace(
        "#include <color_fragment>",
        `#include <color_fragment>
        { float dirt = smoothstep(0.56, 0.06, vCabY) * 0.14;
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.45, 0.39, 0.30), dirt * (1.0 - 0.35 * uWetness));
          diffuseColor.rgb *= mix(1.0, 0.90, uWetness); }`,
      )
      .replace(
        "#include <roughnessmap_fragment>",
        `#include <roughnessmap_fragment>
        roughnessFactor = mix(roughnessFactor, max(0.05, roughnessFactor * 0.42), uWetness * 0.72);`,
      );
  };
  mat.customProgramCacheKey = () => `cybercab_dust_wet_${mat.name || mat.uuid}`;
}

export async function loadCybercab(
  parentTilt: THREE.Group,
  parentG: THREE.Group,
  _centreTex: THREE.Texture,
): Promise<CybercabRig | null> {
  try {
    const [meta, gltf] = await Promise.all([
      fetch("/assets/models/Cybercab/cybercab_meta.json").then((r) => r.json() as Promise<CybercabMeta>),
      new GLTFLoader().loadAsync("/assets/models/Cybercab/cybercab.glb"),
    ]);

    const raw = gltf.scene;
    raw.name = "CybercabModel";
    raw.updateMatrixWorld(true);

    const glassMats: THREE.MeshPhysicalMaterial[] = [];
    const envTargetMats: THREE.MeshPhysicalMaterial[] = [];
    const bank = getPbrBank();
    let headMat: THREE.MeshStandardMaterial | null = null;
    let rearMat: THREE.MeshStandardMaterial | null = null;
    let doorLPivot: THREE.Object3D | null = null;
    let doorRPivot: THREE.Object3D | null = null;
    const obsoleteScreens: THREE.Mesh[] = [];

    const matCache = new Map<string, THREE.Material>();
    const cachedMat = <T extends THREE.Material>(key: string, make: () => T): T => {
      const hit = matCache.get(key);
      if (hit) return hit as T;
      const created = make();
      matCache.set(key, created);
      return created;
    };

    raw.traverse((o) => {
      if (o.name === "DoorL_Pivot") doorLPivot = o;
      if (o.name === "DoorR_Pivot") doorRPivot = o;
      const me = o as THREE.Mesh;
      if (!me.isMesh) return;
      me.castShadow = true;
      me.receiveShadow = true;
      const nm = me.name || "";
      const mats = Array.isArray(me.material) ? me.material : [me.material];
      const next = mats.map((m0) => {
        const mn = m0.name || "";
        if (mn === "Car Paint") {
          const isRim = nm.includes("_Rim");
          if (isRim) {
            return cachedMat("rim", () => {
              // Distinct brushed satin champagne-titanium aero disc wheel cover (not same flat paint as body!)
              const r = new THREE.MeshPhysicalMaterial({
                name: "CybercabAeroDisc",
                color: 0xb6955a,
                metalness: 0.90,
                roughness: 0.20,
                clearcoat: 0.75,
                clearcoatRoughness: 0.10,
                normalMap: bank.rimNormal,
                normalScale: new THREE.Vector2(0.18, 0.18),
                envMapIntensity: 1.55,
                side: THREE.DoubleSide,
              });
              applyDustShader(r);
              envTargetMats.push(r);
              return r;
            });
          }
          return cachedMat("paint", () => {
            // Reference 2 multi-layer satin metallic champagne-gold clearcoat with micro-flake normal
            const p = new THREE.MeshPhysicalMaterial({
              name: mn,
              color: 0xc29543,
              metalness: 0.72,
              roughness: 0.22,
              clearcoat: 1.0,
              clearcoatRoughness: 0.055,
              reflectivity: 0.95,
              normalMap: bank.flakeNormal,
              normalScale: new THREE.Vector2(0.12, 0.12),
              envMapIntensity: 1.55,
              side: THREE.DoubleSide,
            });
            applyDustShader(p);
            envTargetMats.push(p);
            return p;
          });
        }
        if (mn === "Splitter") {
          return cachedMat("splitter", () => {
            const s = new THREE.MeshPhysicalMaterial({
              name: mn,
              color: 0x101115,
              metalness: 0.25,
              roughness: 0.28,
              clearcoat: 0.65,
              clearcoatRoughness: 0.14,
              envMapIntensity: 1.15,
              side: THREE.DoubleSide,
            });
            applyDustShader(s);
            envTargetMats.push(s);
            return s;
          });
        }
        if (mn === "main tire") {
          return cachedMat("tire", () => {
            const t = new THREE.MeshStandardMaterial({
              name: mn,
              color: 0x16171b,
              metalness: 0.0,
              roughness: 0.92,
              normalMap: bank.rubberNormal,
              normalScale: new THREE.Vector2(0.55, 0.55),
              roughnessMap: bank.rubberRough,
              envMapIntensity: 0.45,
            });
            applyDustShader(t);
            return t;
          });
        }
        if (mn.includes("Glass") || nm.includes("Glass")) {
          const isHeadGlass = nm.includes("HeadGlass");
          me.castShadow = false;
          return cachedMat(isHeadGlass ? "head_glass" : "glass", () => {
            const g = new THREE.MeshPhysicalMaterial({
              name: mn,
              color: isHeadGlass ? 0xf5f8ff : 0x111a26,
              metalness: 0.14,
              roughness: 0.035,
              ior: 1.5,
              reflectivity: 0.96,
              clearcoat: 1.0,
              clearcoatRoughness: 0.025,
              transparent: true,
              opacity: isHeadGlass ? 0.12 : 0.36,
              depthWrite: false,
              envMapIntensity: 1.85,
              side: THREE.DoubleSide,
            });
            if (!isHeadGlass) glassMats.push(g);
            envTargetMats.push(g);
            return g;
          });
        }
        if (nm.includes("Door") && (nm.includes("Panel") || nm.includes("Body_1"))) {
          return cachedMat("door_card", () => new THREE.MeshStandardMaterial({
            name: mn,
            color: 0x3e424c,
            metalness: 0.08,
            roughness: 0.62,
            envMapIntensity: 0.9,
            side: THREE.DoubleSide,
          }));
        }
        if (mn === "Seat Color") {
          const isDash = nm.includes("Interior_Dashboard");
          return cachedMat(isDash ? "seat_dash" : "seat", () => new THREE.MeshStandardMaterial({
            name: mn,
            // Soft-touch warm cream leather matte on the dashboard shelf to eliminate flat blown-out glare
            color: isDash ? 0xded6c8 : 0xede5d9,
            metalness: 0.0,
            roughness: isDash ? 0.80 : 0.70,
            envMapIntensity: isDash ? 0.65 : 0.85,
            side: THREE.DoubleSide,
          }));
        }
        if (mn === "Cab") {
          return cachedMat("cab", () => new THREE.MeshStandardMaterial({
            name: mn,
            color: 0x262830,
            metalness: 0.05,
            roughness: 0.82,
            side: THREE.DoubleSide,
          }));
        }
        if (mn === "Headlight" || nm.includes("Light_HeadBar")) {
          headMat = cachedMat("headlight", () => new THREE.MeshStandardMaterial({
            name: mn,
            color: 0xffffff,
            emissive: 0xfff8eb,
            emissiveIntensity: 3.0,
            roughness: 0.08,
            metalness: 0.0,
            toneMapped: false,
            side: THREE.DoubleSide,
          }));
          return headMat;
        }
        if (mn === "BackLights" || nm.includes("Light_RearBar")) {
          rearMat = cachedMat("rearlight", () => new THREE.MeshStandardMaterial({
            name: mn,
            color: 0xcc0808,
            emissive: 0xff0d06,
            emissiveIntensity: 2.2,
            roughness: 0.12,
            metalness: 0.0,
            toneMapped: false,
            side: THREE.DoubleSide,
          }));
          return rearMat;
        }
        if (mn === "Screen" || nm.includes("Interior_Screen")) {
          // Completely remove the unused flat autonomous screen mesh so it never overlaps the integrated cockpit displays
          obsoleteScreens.push(me);
          return m0;
        }
        return cachedMat(`raw:${m0.uuid}`, () => m0.clone());
      });
      me.material = Array.isArray(me.material) ? next : next[0];
    });

    // Remove and dispose obsolete Cybercab autonomous screen slab from the active scene graph
    for (const sm of obsoleteScreens) {
      sm.parent?.remove(sm);
      sm.geometry.dispose();
      const smMats = Array.isArray(sm.material) ? sm.material : [sm.material];
      smMats.forEach((m) => m.dispose());
    }

    const root = new THREE.Group();
    root.name = "CybercabHero";
    root.add(raw);
    parentTilt.add(root);
    root.updateMatrixWorld(true);

    // Centre navigation display is mounted cleanly by cybercabCockpit.ts beside the steering wheel & cluster
    // (matching Reference Image 1 layout without touching the Cybercab dashboard/seats/exterior).

    // Rely on the real curved Light_HeadBar & Light_RearBar meshes built into cybercab.glb
    // (no floating straight BoxGeometry sticks protruding past the curved fenders!).

    // Sleek minimalist rear robotaxi license plate (TN 09 AV 26)
    const plateTex = canvasTex(256, 64, (x) => {
      x.fillStyle = "#efeede"; x.fillRect(0, 0, 256, 64);
      x.strokeStyle = "#18191b"; x.lineWidth = 5; x.strokeRect(3, 3, 250, 58);
      x.fillStyle = "#18191b"; x.font = "bold 36px Arial"; x.textAlign = "center"; x.fillText("TN 09 AV 26", 128, 45);
    }, true, false);
    const pMat = new THREE.MeshStandardMaterial({ map: plateTex, roughness: 0.45, metalness: 0.08 });
    const rearPlate = new THREE.Mesh(new THREE.BoxGeometry(0.015, 0.11, 0.46), pMat);
    rearPlate.position.set(-2.232, 0.48, 0);
    root.add(rearPlate);

    // Flush amber LED turn-signal segments (hidden when OFF — zero protruding stubs!)
    const indLMat = new THREE.MeshBasicMaterial({ color: 0xffa818, toneMapped: false });
    const indRMat = new THREE.MeshBasicMaterial({ color: 0xffa818, toneMapped: false });
    const indLMeshes: THREE.Mesh[] = [];
    const indRMeshes: THREE.Mesh[] = [];
    const addInd = (x: number, y: number, z: number, mat: THREE.MeshBasicMaterial, list: THREE.Mesh[]) => {
      const m = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.028, 0.22), mat);
      m.position.set(x, y, z);
      m.visible = false;
      root.add(m);
      list.push(m);
    };
    addInd(2.08, 0.625, -0.68, indLMat, indLMeshes);
    addInd(-2.228, 0.768, -0.68, indLMat, indLMeshes);
    addInd(2.08, 0.625, 0.68, indRMat, indRMeshes);
    addInd(-2.228, 0.768, 0.68, indRMat, indRMeshes);

    // Warm soft interior cabin ambient light (strictly EGO_LAYER only; illuminates cream seats when doors open/night)
    const cabinLight = new THREE.PointLight(0xffe8c8, 0, 3.6, 1.8);
    cabinLight.position.set(0.05, 1.18, 0);
    root.add(cabinLight);

    // Separate independent wheel spin & front steering pivots at each wheel's exact hub!
    const wheels: CybercabRig["wheels"] = [];
    const wheelRoot = new THREE.Group();
    wheelRoot.name = "CybercabWheels";
    parentG.add(wheelRoot);

    for (const def of WHEEL_DEFS) {
      const parts: THREE.Object3D[] = [];
      raw.traverse((o) => {
        if ((o as THREE.Mesh).isMesh && o.name.startsWith(def.prefix)) parts.push(o);
      });
      if (!parts.length) continue;
      const wb = new THREE.Box3();
      parts.forEach((p) => wb.expandByObject(p));
      const hubWorld = wb.getCenter(new THREE.Vector3());
      const hubLocal = parentG.worldToLocal(hubWorld.clone());
      const st = new THREE.Group();
      st.position.copy(hubLocal);
      const sp = new THREE.Group();
      st.add(sp);
      wheelRoot.add(st);
      for (const p of parts) sp.attach(p);
      wheels.push({ steer: def.steer ? st : null, spin: sp });
    }

    // Store exact Reference 1 closed & full-butterfly-open quaternions for both door pivots
    const qIdentity = new THREE.Quaternion(0, 0, 0, 1);
    const dlClosed = (doorLPivot as THREE.Object3D | null)?.quaternion.clone() ?? qIdentity.clone();
    const drClosed = (doorRPivot as THREE.Object3D | null)?.quaternion.clone() ?? qIdentity.clone();
    const dlDelta = new THREE.Quaternion(...meta.door_left.delta_quat_three_xyzw).normalize();
    const drDelta = new THREE.Quaternion(...meta.door_right.delta_quat_three_xyzw).normalize();
    const dlOpen = dlDelta.clone().multiply(dlClosed);
    const drOpen = drDelta.clone().multiply(drClosed);

    // Strictly place every Cybercab mesh & light on EGO_LAYER (never seen by AI camera or mirrors)
    root.traverse((o) => o.layers.set(EGO_LAYER));
    wheelRoot.traverse((o) => o.layers.set(EGO_LAYER));

    return {
      root,
      wheels,
      setDoor: (v: number) => {
        const t = Math.max(0, Math.min(1, v));
        // Smooth ease-in-out butterfly arc
        const e = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
        if (doorLPivot) (doorLPivot as THREE.Object3D).quaternion.slerpQuaternions(dlClosed, dlOpen, e);
        if (doorRPivot) (doorRPivot as THREE.Object3D).quaternion.slerpQuaternions(drClosed, drOpen, e);
      },
      setLights: (headOn, braking, indL, indR, night, doorPos) => {
        if (headMat) headMat.emissiveIntensity = headOn ? 4.8 : 2.6 + night * 1.8;
        if (rearMat) rearMat.emissiveIntensity = braking ? 6.0 : 2.0 + night * 2.2;
        for (const m of indLMeshes) m.visible = indL;
        for (const m of indRMeshes) m.visible = indR;
        cabinLight.intensity = doorPos * 3.8 + night * 1.4;
      },
      setInteriorMode: (inside: boolean) => {
        const targetOp = inside ? 0.14 : 0.40;
        for (const gm of glassMats) gm.opacity = targetOp;
      },
      setExteriorVisible: (on: boolean) => {
        root.visible = on;
        wheelRoot.visible = on;
      },
      setEnvMap: (env: THREE.Texture | null) => {
        for (const m of envTargetMats) {
          if (m.envMap !== env) {
            m.envMap = env;
            m.needsUpdate = true;
          }
        }
      },
      meta,
    };
  } catch (err) {
    console.warn("Cybercab failed to load:", err);
    return null;
  }
}
