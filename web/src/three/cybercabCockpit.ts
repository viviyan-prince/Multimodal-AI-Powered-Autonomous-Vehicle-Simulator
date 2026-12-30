// Factory-integrated cockpit assembly mounted directly onto the Tesla Cybercab's Interior_Dashboard
// (x = 0.590..1.225, y = 0.330..0.932, front lip x = 0.591, recessed shelf y = 0.902..0.906, crown y = 0.931).
// Strictly single source of truth on EGO_LAYER: zero legacy PetalBot meshes, zero floating planes, zero overlap.
import * as THREE from "three";
import { EGO_LAYER } from "./sensors";
import type { DashState } from "./cockpit";
import { paintCluster, type ClusterView } from "./cabin/cluster";
import { DriverArms } from "./cabin/hands";
import { cabinMats, clothTextures, reg } from "./cabin/materials";
import { wheelKit } from "./cabin/wheel";
import { WHEEL } from "./cabin/layout";

export interface CybercabCockpitRig {
  group: THREE.Group;
  wheel: THREE.Group;
  hands: THREE.Group;
  update: (
    dt: number,
    steerWheelRad: number,
    dash: DashState,
    opts: {
      ignition: boolean;
      headlights: boolean;
      indicator: "left" | "right" | null;
      simT: number;
      interiorVisible: boolean;
      batteryPct: number;
    },
  ) => void;
}

const MOUNT_POS = new THREE.Vector3(0.345, 0.915, 0.34);
const COLUMN_TILT = -0.34;
const HAND_OFFSET = MOUNT_POS.clone().sub(WHEEL.pos);

function roundedRectShape(w: number, h: number, r: number): THREE.Shape {
  const hw = w * 0.5, hh = h * 0.5;
  const cr = Math.min(r, hw * 0.45, hh * 0.45);
  const s = new THREE.Shape();
  s.moveTo(-hw + cr, -hh);
  s.lineTo(hw - cr, -hh);
  s.quadraticCurveTo(hw, -hh, hw, -hh + cr);
  s.lineTo(hw, hh - cr);
  s.quadraticCurveTo(hw, hh, hw - cr, hh);
  s.lineTo(-hw + cr, hh);
  s.quadraticCurveTo(-hw, hh, -hw, hh - cr);
  s.lineTo(-hw, -hh + cr);
  s.quadraticCurveTo(-hw, -hh, -hw + cr, -hh);
  return s;
}

function makeRoundedSlab(w: number, h: number, d: number, r: number, bevel = 0.003): THREE.BufferGeometry {
  const g = new THREE.ExtrudeGeometry(roundedRectShape(w, h, r), {
    depth: Math.max(0.002, d - bevel * 2),
    bevelEnabled: bevel > 0,
    bevelThickness: bevel,
    bevelSize: bevel,
    bevelSegments: 3,
    curveSegments: 8,
  });
  g.center();
  return g;
}

export function mountCybercabCockpit(parentTilt: THREE.Group, centreTex: THREE.Texture): CybercabCockpitRig {
  const group = new THREE.Group();
  group.name = "CybercabRef1Cockpit";
  parentTilt.add(group);

  const mats = cabinMats();
  const thread = reg(new THREE.MeshStandardMaterial({ color: 0xb5261a, roughness: 0.72 }));

  // Cohesive Cybercab dual-tone trim materials (warm charcoal leatherette, satin anodized aluminum, piano bezel)
  const leatherDark = new THREE.MeshStandardMaterial({ color: 0x202329, roughness: 0.84, metalness: 0.04, envMapIntensity: 0.65 });
  const alcantaraDark = new THREE.MeshStandardMaterial({ color: 0x1a1d22, roughness: 0.94, metalness: 0.0, envMapIntensity: 0.45 });
  const anodizedMat = new THREE.MeshStandardMaterial({ color: 0x14171c, roughness: 0.34, metalness: 0.78, envMapIntensity: 1.15 });
  const satinGoldMat = new THREE.MeshStandardMaterial({ color: 0xb6955a, roughness: 0.32, metalness: 0.82, envMapIntensity: 1.25 });
  const bezelGlassMat = new THREE.MeshPhysicalMaterial({
    color: 0x090b0f, roughness: 0.14, metalness: 0.2, clearcoat: 0.85, clearcoatRoughness: 0.08, envMapIntensity: 1.2,
  });

  // ------------------------------------------------------------------
  // 1. Full-width slim recessed fascia vent strip + champagne accent
  //    Ties the cream Cybercab dashboard into the driver cockpit cleanly
  // ------------------------------------------------------------------
  const trimGroup = new THREE.Group();
  trimGroup.name = "CybercabDashTrim";
  const ventCurvePts: THREE.Vector3[] = [];
  for (let i = 0; i <= 24; i++) {
    const t = i / 24;
    const z = -0.71 + t * 1.42;
    const x = 0.598 + 0.015 * Math.pow(z / 0.71, 2);
    ventCurvePts.push(new THREE.Vector3(x, 0.864, z));
  }
  const ventBar = new THREE.Mesh(
    new THREE.TubeGeometry(new THREE.CatmullRomCurve3(ventCurvePts), 32, 0.011, 8, false),
    leatherDark,
  );
  ventBar.scale.set(1.3, 0.92, 1.0);
  ventBar.position.set(-0.180, 0.864 * (1 - 0.92), 0); // compensate scale around origin so vent hugs y = 0.864
  trimGroup.add(ventBar);

  const goldPts = ventCurvePts.map((p) => new THREE.Vector3(p.x - 0.008, p.y + 0.013, p.z));
  const goldStrip = new THREE.Mesh(
    new THREE.TubeGeometry(new THREE.CatmullRomCurve3(goldPts), 32, 0.0022, 6, false),
    satinGoldMat,
  );
  trimGroup.add(goldStrip);
  group.add(trimGroup);

  // ------------------------------------------------------------------
  // 2. Steering column shroud, stalks & steering wheel
  //    Shroud extends continuously from behind hub into Interior_Dashboard
  // ------------------------------------------------------------------
  const column = new THREE.Group();
  column.name = "CybercabColumnShroud";
  column.position.copy(MOUNT_POS);
  column.rotation.z = COLUMN_TILT;
  group.add(column);

  // Tapered main steering column housing anchored deep inside dashboard front wall (x_world ≈ 0.68)
  const shroudBody = new THREE.Mesh(
    makeRoundedSlab(0.118, 0.098, 0.31, 0.026, 0.006).rotateY(Math.PI / 2).translate(0.185, -0.006, 0),
    leatherDark,
  );
  column.add(shroudBody);
  const shroudCollar = new THREE.Mesh(
    new THREE.CylinderGeometry(0.044, 0.052, 0.06, 24).rotateZ(Math.PI / 2).translate(0.042, 0, 0),
    alcantaraDark,
  );
  column.add(shroudCollar);
  // Subtle left & right indicator / wiper stalks
  for (const sgn of [-1, 1]) {
    const stalkPts = [
      new THREE.Vector3(0.068, 0.006, sgn * 0.046),
      new THREE.Vector3(0.065, 0.016, sgn * 0.110),
      new THREE.Vector3(0.058, 0.024, sgn * 0.160),
    ];
    column.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(stalkPts), 14, 0.006, 8, false), anodizedMat));
    const tip = new THREE.Mesh(new THREE.CylinderGeometry(0.0076, 0.0072, 0.028, 16).rotateX(Math.PI / 2), leatherDark);
    tip.position.set(0.058, 0.0245, sgn * 0.172);
    column.add(tip);
  }
  // Sculpted lower neck bridging shroud seamlessly onto dashboard front face (stays below cluster screen)
  const colPlinth = new THREE.Mesh(
    makeRoundedSlab(0.15, 0.082, 0.135, 0.022, 0.005),
    leatherDark,
  );
  colPlinth.position.set(0.625, 0.848, 0.34);
  colPlinth.rotation.z = -0.14;
  group.add(colPlinth);

  const wheel = new THREE.Group();
  wheel.name = "CybercabWheel";
  column.add(wheel);
  wheelKit().build(wheel, mats, thread, "cybercab_wheel");

  // ------------------------------------------------------------------
  // 3. Sculpted Instrument Binnacle & Recessed Digital Cluster
  //    Seated flush into Interior_Dashboard (y = 0.895..0.931) at z = 0.34
  // ------------------------------------------------------------------
  const binnacle = new THREE.Group();
  binnacle.name = "CybercabBinnacleCowl";
  group.add(binnacle);

  // Outer sculpted hood profile in XY plane, extruded across Z (0.39 m wide: z = 0.145..0.535)
  const hoodShape = new THREE.Shape();
  hoodShape.moveTo(0.584, 0.858); // flush against front dashboard lip
  hoodShape.lineTo(0.602, 0.998); // subtle front eyebrow curve
  hoodShape.quadraticCurveTo(0.605, 1.044, 0.652, 1.044); // top visor lip shading OLED screen
  hoodShape.quadraticCurveTo(0.755, 1.042, 0.835, 0.920); // smooth taper straight into dashboard crown!
  hoodShape.lineTo(0.825, 0.890); // buried cleanly inside dashboard surface
  hoodShape.lineTo(0.635, 0.890);
  hoodShape.lineTo(0.635, 0.858);
  hoodShape.closePath();

  // Hollow shell built as left/right cheek walls + arched top cowl + rear backplate so the cavity is crisp
  const hoodRoofShape = new THREE.Shape();
  hoodRoofShape.moveTo(0.588, 1.026);
  hoodRoofShape.quadraticCurveTo(0.604, 1.050, 0.648, 1.050);
  hoodRoofShape.quadraticCurveTo(0.758, 1.044, 0.840, 0.922);
  hoodRoofShape.lineTo(0.828, 0.892);
  hoodRoofShape.lineTo(0.644, 0.892);
  hoodRoofShape.lineTo(0.634, 1.024);
  hoodRoofShape.closePath();
  const cowlWidth = 0.376;
  const cowlGeo = new THREE.ExtrudeGeometry(hoodRoofShape, {
    depth: cowlWidth,
    bevelEnabled: true,
    bevelThickness: 0.012,
    bevelSize: 0.008,
    bevelSegments: 4,
    curveSegments: 14,
  });
  cowlGeo.translate(0, 0, -cowlWidth * 0.5);
  const cowlMesh = new THREE.Mesh(cowlGeo, alcantaraDark);
  cowlMesh.position.z = 0.34;
  binnacle.add(cowlMesh);

  // Sculpted side cheeks connecting cowl smoothly onto the cream dashboard shelf
  const cheekShape = new THREE.Shape();
  cheekShape.moveTo(0.590, 0.878);
  cheekShape.lineTo(0.592, 1.022);
  cheekShape.quadraticCurveTo(0.604, 1.042, 0.646, 1.042);
  cheekShape.quadraticCurveTo(0.755, 1.038, 0.835, 0.916);
  cheekShape.lineTo(0.825, 0.878);
  cheekShape.closePath();
  const cheekGeo = new THREE.ExtrudeGeometry(cheekShape, {
    depth: 0.022,
    bevelEnabled: true,
    bevelThickness: 0.006,
    bevelSize: 0.005,
    bevelSegments: 3,
    curveSegments: 12,
  });
  cheekGeo.translate(0, 0, -0.011);
  for (const cz of [0.34 - 0.186, 0.34 + 0.186]) {
    const cheek = new THREE.Mesh(cheekGeo, leatherDark);
    cheek.position.z = cz;
    binnacle.add(cheek);
  }
  // Base deck plate seated directly inside the dashboard recess (zero light leak under binnacle)
  const deckBase = new THREE.Mesh(
    makeRoundedSlab(0.24, 0.045, 0.405, 0.02, 0.004),
    leatherDark,
  );
  deckBase.position.set(0.695, 0.896, 0.34);
  binnacle.add(deckBase);

  // Subtle satin champagne accent trim tracing the lower cluster bezel
  const binnacleAccent = new THREE.Mesh(
    new THREE.BoxGeometry(0.010, 0.004, 0.344),
    satinGoldMat,
  );
  binnacleAccent.position.set(0.596, 0.913, 0.34);
  binnacle.add(binnacleAccent);

  // Recessed digital instrument cluster (1024 x 360) visible cleanly through steering wheel opening
  const clusterCanvas = document.createElement("canvas");
  clusterCanvas.width = 1024;
  clusterCanvas.height = 360;
  const clusterTex = new THREE.CanvasTexture(clusterCanvas);
  clusterTex.colorSpace = THREE.SRGBColorSpace;
  clusterTex.anisotropy = 8;

  const clusterFrame = new THREE.Group();
  clusterFrame.name = "CybercabClusterDisplay";
  clusterFrame.position.set(0.625, 0.968, 0.34);
  clusterFrame.rotation.z = -0.18;
  group.add(clusterFrame);

  const clusterBezel = new THREE.Mesh(
    makeRoundedSlab(0.326, 0.118, 0.016, 0.012, 0.003).rotateY(-Math.PI / 2),
    bezelGlassMat,
  );
  clusterFrame.add(clusterBezel);
  const clusterScreen = new THREE.Mesh(
    new THREE.PlaneGeometry(0.304, 0.106).rotateY(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ map: clusterTex, toneMapped: false }),
  );
  clusterScreen.position.x = -0.009;
  clusterFrame.add(clusterScreen);

  // ------------------------------------------------------------------
  // 4. Center Navigation Display (640 x 400, 16:10) + Dashboard Pedestal
  //    Clean 6.8 cm horizontal gap to binnacle left cheek (z = 0.145)
  // ------------------------------------------------------------------
  const centreFrame = new THREE.Group();
  centreFrame.name = "CybercabNavDisplay";
  centreFrame.position.set(0.568, 0.996, -0.095);
  centreFrame.rotation.set(0, 0.16, -0.15);
  group.add(centreFrame);

  const centreShell = new THREE.Mesh(
    makeRoundedSlab(0.348, 0.224, 0.015, 0.014, 0.0035).rotateY(-Math.PI / 2),
    anodizedMat,
  );
  centreShell.position.x = 0.002;
  centreFrame.add(centreShell);

  const centreGlass = new THREE.Mesh(
    makeRoundedSlab(0.338, 0.214, 0.004, 0.010, 0.0015).rotateY(-Math.PI / 2),
    bezelGlassMat,
  );
  centreGlass.position.x = -0.006;
  centreFrame.add(centreGlass);

  const centreScreen = new THREE.Mesh(
    new THREE.PlaneGeometry(0.328, 0.205).rotateY(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ map: centreTex, toneMapped: false }),
  );
  centreScreen.position.x = -0.0095;
  centreFrame.add(centreScreen);

  // Machined rear mounting arm/pedestal anchoring directly INTO Interior_Dashboard top deck (zero floating gap!)
  const neckPts = [
    new THREE.Vector3(0.584, 0.966, -0.096),
    new THREE.Vector3(0.644, 0.945, -0.096),
    new THREE.Vector3(0.678, 0.905, -0.096),
    new THREE.Vector3(0.684, 0.870, -0.096),
  ];
  const neck = new THREE.Mesh(
    new THREE.TubeGeometry(new THREE.CatmullRomCurve3(neckPts), 16, 0.032, 10, false),
    anodizedMat,
  );
  neck.scale.set(1.0, 1.0, 1.85);
  neck.position.z = -0.096 * (1 - 1.85);
  group.add(neck);

  // Flush oval base collar resting cleanly on the dashboard shelf (y = 0.904)
  const collar = new THREE.Mesh(
    makeRoundedSlab(0.105, 0.024, 0.145, 0.035, 0.005),
    leatherDark,
  );
  collar.position.set(0.674, 0.904, -0.096);
  group.add(collar);

  // ------------------------------------------------------------------
  // 5. Animated Driver Arms (synced to WHEEL / MOUNT_POS)
  // ------------------------------------------------------------------
  const hands = new THREE.Group();
  hands.name = "CybercabDriverArms";
  hands.position.copy(HAND_OFFSET);
  group.add(hands);
  const arms = new DriverArms();
  hands.add(arms.group);
  void arms.load("/assets/cockpit/driver_hands.glb", EGO_LAYER, (m, name) => {
    reg(m);
    m.envMapIntensity = 0.75;
    if (name === "sleeve") {
      Object.assign(m, clothTextures());
      m.color.set(0x2d3748);
      m.roughness = 0.92;
      m.normalScale.set(0.85, 0.85);
      m.side = THREE.DoubleSide;
    }
    m.needsUpdate = true;
  });

  group.traverse((o) => {
    o.layers.set(EGO_LAYER);
    const me = o as THREE.Mesh;
    if (me.isMesh && !(me.material as THREE.MeshBasicMaterial).isMeshBasicMaterial) {
      me.castShadow = false;
      me.receiveShadow = true;
    }
  });

  let lastPaint = -1;
  let lastKey = "";
  let lat = 0;
  let lastPhi = 0;

  return {
    group,
    wheel,
    hands,
    update: (dt, steerWheelRad, dash, opts) => {
      wheel.rotation.x = steerWheelRad;
      hands.visible = opts.interiorVisible;
      lat += (Math.min(1, Math.abs(steerWheelRad - lastPhi) / Math.max(dt, 1e-3) / 3) - lat) * Math.min(1, dt * 6);
      lastPhi = steerWheelRad;
      arms.update(dt, steerWheelRad, lat);

      const blink = opts.simT % 0.7 < 0.38;
      const now = opts.simT * 1000;
      if (now - lastPaint > 60) {
        const key = [
          Math.round(dash.kmh * 2), dash.gear, dash.mode, dash.accSetKmh,
          dash.alert, dash.alertLevel, opts.indicator && blink, opts.headlights,
          Math.round(dash.throttle * 20), Math.round(dash.brake * 20), Math.round(opts.batteryPct), opts.ignition,
        ].join("|");
        if (key !== lastKey) {
          // Dimmed readable standby OLED when locked (ignition OFF); full crisp 1.0 brightness when ON
          const v: ClusterView = {
            ...dash,
            power: opts.ignition ? 1.0 : 0.42,
            sweep: 0,
            boot: 99,
            rpm: opts.ignition ? Math.min(7200, 900 + dash.kmh * 45 + dash.throttle * 1400) : 0,
            indicator: opts.indicator,
            lights: opts.headlights,
            blink,
            ignition: opts.ignition,
          };
          paintCluster(clusterCanvas, v);
          const cx = clusterCanvas.getContext("2d")!;
          const bx = 460, by = 324;
          cx.fillStyle = "rgba(255,255,255,0.18)";
          cx.fillRect(bx, by, 104, 14);
          cx.fillStyle = opts.batteryPct > 25 ? "#35e07a" : "#ff4a35";
          cx.fillRect(bx, by, Math.max(4, Math.round(104 * (opts.batteryPct / 100))), 14);
          cx.fillStyle = "#e8ecf1";
          cx.font = "700 16px sans-serif";
          cx.textAlign = "right";
          cx.fillText(`${Math.round(opts.batteryPct)}% EV`, bx - 10, by + 12);
          if (!opts.ignition) {
            cx.fillStyle = "rgba(61,214,245,0.85)";
            cx.font = "700 15px sans-serif";
            cx.textAlign = "center";
            cx.fillText("STANDBY · AUTH REQUIRED", 512, 24);
          }
          clusterTex.needsUpdate = true;
          lastKey = key;
        }
        lastPaint = now;
      }
    },
  };
}
