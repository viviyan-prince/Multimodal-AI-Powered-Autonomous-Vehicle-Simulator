// Exterior player car upgrade using Khronos CarConcept.glb (CC-BY-4.0, derived from Unity Fan CC0).
// Keeps the existing right-hand-drive cabin (web/src/three/cabin/) for interior 360 view:
//   - Hides Khronos trademark (InteriorSteeringEmblem) and LHD interior controls (steering wheel, dash, pedals).
//   - Determines forward (+x) programmatically from BodyHeadlights vs BodyTaillights (never backwards).
//   - Grounds tyres precisely at y = 0 and scales real-world length to 4.24 m (matches EgoDynamics footprint).
//   - Connects front/rear wheel spin + steering, opening RHD driver door (opens outward), brake/tail/indicator glow.
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { canvasTex } from "./kit";
import { EGO_LAYER } from "./sensors";

export interface CarConceptRig {
  root: THREE.Group;
  wheels: { steer: THREE.Group | null; spin: THREE.Group }[];
  setDoor: (v: number) => void;
  setLights: (headOn: boolean, braking: boolean, indLeft: boolean, indRight: boolean, night: number) => void;
  setExteriorVisible: (on: boolean) => void;
}

const HIDE_RE = /^Interior(SteeringEmblem|SteeringWheel|SteeringDash|SteeringBase|SteeringCylinder|SteeringHandle|Pedal|Dash)/i;
const FRONT_L_RE = /^WheelFrontL(Rim)?$/i;
const FRONT_R_RE = /^WheelFrontR(Rim)?$/i;
const REAR_L_RE = /^WheelRearL(Rim)?$/i;
const REAR_R_RE = /^WheelRearR(Rim)?$/i;
const DOOR_R_RE = /^(BodyDoorR|InteriorDoorR)/i;

function applyDustShader(mat: THREE.MeshStandardMaterial) {
  const prev = mat.onBeforeCompile;
  mat.onBeforeCompile = (shader, renderer) => {
    if (prev) prev(shader, renderer);
    shader.vertexShader = shader.vertexShader.replace(
      "#include <common>",
      "#include <common>\nvarying float vCarY;"
    ).replace(
      "#include <worldpos_vertex>",
      "#include <worldpos_vertex>\nvCarY = (modelMatrix * vec4(transformed, 1.0)).y;"
    );
    shader.fragmentShader = shader.fragmentShader.replace(
      "#include <common>",
      "#include <common>\nvarying float vCarY;"
    ).replace(
      "#include <color_fragment>",
      `#include <color_fragment>
      { float dirt = smoothstep(0.68, 0.08, vCarY) * 0.24;
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.46, 0.40, 0.31), dirt); }`
    ).replace(
      "#include <roughnessmap_fragment>",
      `#include <roughnessmap_fragment>
      { float dirtR = smoothstep(0.68, 0.08, vCarY) * 0.45;
        roughnessFactor = mix(roughnessFactor, 0.88, dirtR); }`
    );
  };
  mat.customProgramCacheKey = () => `carconcept_dust_${mat.name || mat.uuid}`;
}

export async function loadCarConcept(parentTilt: THREE.Group, parentG: THREE.Group, targetLength = 4.24): Promise<CarConceptRig | null> {
  try {
    const gltf = await new GLTFLoader().loadAsync("/assets/models/CarConcept/CarConcept.glb");
    const raw = gltf.scene;
    raw.updateMatrixWorld(true);

    // Detect forward axis programmatically using headlight vs taillight centroids
    const headBox = new THREE.Box3(), tailBox = new THREE.Box3();
    raw.traverse((o) => {
      if (/BodyHeadlights/i.test(o.name)) headBox.expandByObject(o);
      if (/BodyTaillights/i.test(o.name)) tailBox.expandByObject(o);
    });
    const hc = headBox.isEmpty() ? new THREE.Vector3(0, 0, 1) : headBox.getCenter(new THREE.Vector3());
    const tc = tailBox.isEmpty() ? new THREE.Vector3(0, 0, -1) : tailBox.getCenter(new THREE.Vector3());
    const fwd = hc.clone().sub(tc); fwd.y = 0;
    if (fwd.lengthSq() < 1e-4) fwd.set(0, 0, 1);
    fwd.normalize();
    const rawYaw = Math.atan2(fwd.z, fwd.x); // rotate so fwd maps to +x

    // Fit bounds into rotated frame, scale to targetLength, ground y = 0
    const rawBox = new THREE.Box3().setFromObject(raw);
    const rotQ = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), rawYaw);
    const corners: THREE.Vector3[] = [];
    for (const x of [rawBox.min.x, rawBox.max.x])
      for (const y of [rawBox.min.y, rawBox.max.y])
        for (const z of [rawBox.min.z, rawBox.max.z])
          corners.push(new THREE.Vector3(x, y, z).applyQuaternion(rotQ));
    const rBox = new THREE.Box3().setFromPoints(corners);
    const rSize = rBox.getSize(new THREE.Vector3());
    const rCenter = rBox.getCenter(new THREE.Vector3());
    const sc = targetLength / Math.max(rSize.x, 1e-3);

    const align = new THREE.Group();
    align.name = "CarConceptAlign";
    raw.rotation.y = rawYaw;
    align.scale.setScalar(sc);
    align.position.set(-rCenter.x * sc, -rBox.min.y * sc, -rCenter.z * sc);
    align.add(raw);
    align.updateMatrixWorld(true);

    // Strip Khronos emblem & LHD interior controls; refine materials for sunlit Indian street realism
    let headMat: THREE.MeshStandardMaterial | null = null;
    let brakeMat: THREE.MeshStandardMaterial | null = null;
    let sigMat: THREE.MeshStandardMaterial | null = null;
    const plateTex = canvasTex(256, 64, (x) => {
      x.fillStyle = "#efeede"; x.fillRect(0, 0, 256, 64);
      x.strokeStyle = "#18191b"; x.lineWidth = 5; x.strokeRect(3, 3, 250, 58);
      x.fillStyle = "#18191b"; x.font = "bold 38px Arial"; x.textAlign = "center"; x.fillText("TN 09 AV 26", 128, 45);
    }, true, false);

    raw.traverse((o) => {
      if (HIDE_RE.test(o.name)) { o.visible = false; return; }
      const me = o as THREE.Mesh;
      if (!me.isMesh) return;
      me.castShadow = true;
      me.receiveShadow = true;
      const mats = Array.isArray(me.material) ? me.material : [me.material];
      const next = mats.map((m0) => {
        const m = m0.clone() as THREE.MeshStandardMaterial;
        const nm = m.name || "";
        if (/^Paint\s*1/i.test(nm)) {
          m.color.setHex(0x82221e); // deep metallic maroon, balanced specular rolloff
          m.roughness = 0.30; m.metalness = 0.48;
          if ("clearcoat" in m) { (m as THREE.MeshPhysicalMaterial).clearcoat = 0.8; (m as THREE.MeshPhysicalMaterial).clearcoatRoughness = 0.12; }
          m.envMapIntensity = 0.95;
          applyDustShader(m);
        } else if (/^Paint\s*2/i.test(nm)) {
          m.roughness = 0.34; m.metalness = 0.45;
          applyDustShader(m);
        } else if (/Tire/i.test(nm)) {
          m.color.setHex(0x212122); m.roughness = 0.92; m.metalness = 0.0;
          applyDustShader(m);
        } else if (/Glass/i.test(nm)) {
          m.color.setHex(0x161c22); m.roughness = 0.06; m.metalness = 0.12;
          m.transparent = true; m.opacity = 0.86; // dark privacy tint hides empty interior cleanly
          m.envMapIntensity = 1.3;
          if ("transmission" in m) (m as THREE.MeshPhysicalMaterial).transmission = 0;
        } else if (/Headlight/i.test(nm)) {
          headMat = m; m.emissive.setHex(0xfff1d4); m.emissiveIntensity = 0.3;
        } else if (/Brakelight/i.test(nm)) {
          brakeMat = m; m.emissive.setHex(0xff2014); m.emissiveIntensity = 0.25;
        } else if (/Signallight/i.test(nm)) {
          sigMat = m; m.emissive.setHex(0xff9b14); m.emissiveIntensity = 0;
        } else if (/License/i.test(nm) || /License Plate/i.test(me.name)) {
          m.map = plateTex; m.color.setHex(0xffffff); m.roughness = 0.55; m.metalness = 0.05;
        } else if (/Interior/i.test(nm)) {
          m.color.setHex(0x18191d); m.roughness = 0.9; // dark matte cabin backing so exterior glass reads deep
        } else {
          applyDustShader(m);
        }
        return m;
      });
      me.material = Array.isArray(me.material) ? next : next[0];
    });

    const root = new THREE.Group();
    root.name = "CarConceptExterior";
    root.add(align);
    parentTilt.add(root);
    root.updateMatrixWorld(true);

    // Build independent wheel spin/steer pivots centred at each wheel's hub in root (local car) space
    const wheelDefs = [
      { re: FRONT_L_RE, steer: true },
      { re: FRONT_R_RE, steer: true },
      { re: REAR_L_RE, steer: false },
      { re: REAR_R_RE, steer: false },
    ];
    const wheels: CarConceptRig["wheels"] = [];
    const wheelRoot = new THREE.Group();
    wheelRoot.name = "CarConceptWheels";
    parentG.add(wheelRoot);

    for (const def of wheelDefs) {
      const parts: THREE.Object3D[] = [];
      raw.traverse((o) => { if (def.re.test(o.name)) parts.push(o); });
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

    // Hinge right-hand driver door at its front edge (+x side of door) so it swings outward
    const doorParts: THREE.Object3D[] = [];
    raw.traverse((o) => { if (DOOR_R_RE.test(o.name)) doorParts.push(o); });
    let doorPivot: THREE.Group | null = null;
    if (doorParts.length) {
      const db = new THREE.Box3();
      doorParts.forEach((p) => db.expandByObject(p));
      const hingeWorld = new THREE.Vector3(db.max.x - 0.04, (db.min.y + db.max.y) * 0.5, db.max.z - 0.04);
      const hingeLocal = root.worldToLocal(hingeWorld);
      doorPivot = new THREE.Group();
      doorPivot.position.copy(hingeLocal);
      root.add(doorPivot);
      doorParts.forEach((p) => doorPivot!.attach(p));
    }

    // Ensure CarConcept lives strictly on EGO_LAYER (never seen by AI camera or mirrors)
    root.traverse((o) => o.layers.set(EGO_LAYER));
    wheelRoot.traverse((o) => o.layers.set(EGO_LAYER));

    return {
      root,
      wheels,
      setDoor: (v: number) => { if (doorPivot) doorPivot.rotation.y = v * 1.1; },
      setLights: (headOn, braking, indL, indR, night) => {
        if (headMat) headMat.emissiveIntensity = headOn ? 2.6 : 0.15 + night * 0.5;
        if (brakeMat) brakeMat.emissiveIntensity = braking ? 3.2 : 0.25 + night * 1.3;
        if (sigMat) sigMat.emissiveIntensity = indL || indR ? 2.8 : 0.0;
      },
      setExteriorVisible: (on: boolean) => { root.visible = on; wheelRoot.visible = on; },
    };
  } catch (err) {
    console.warn("CarConcept.glb failed to load; falling back to PetalCar exterior:", err);
    return null;
  }
}
