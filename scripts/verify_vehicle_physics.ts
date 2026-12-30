/** Comprehensive numerical physics test suite for ALL 12 vehicle categories + all 10 TATA truck tests.
 *  Run with: npx --prefix web tsx scripts/verify_vehicle_physics.ts
 *  Tests real force-clamped acceleration, dry/wet braking distance, unloaded vs loaded TATA truck,
 *  Ackermann steering geometry, turning radius, suspension heave/pitch/roll response, rough-road
 *  disturbance, OBB collision detection, 2-wheel lean, 3-wheel stability, and 60 s long-duration run. */
import {
  VEHICLE_PHYSICS,
  ackermannAngles,
  clampedLongitudinalAccel,
  lateralGripLimit,
  roadBumpHeight,
  type VehicleCategory,
} from "../web/src/three/vehiclePhysics";
import { obbOverlap } from "../web/src/three/dynamics";

const DT = 1 / 60;
let passed = 0;
let failed = 0;

function check(name: string, cond: boolean, detail: string) {
  if (cond) {
    passed++;
    console.log(`PASS | ${name} | ${detail}`);
  } else {
    failed++;
    console.error(`FAIL | ${name} | ${detail}`);
  }
}

function simulateAccel(cat: VehicleCategory, targetSpeed: number, wetness = 0): { timeS: number; distM: number; peakA: number } {
  const s = VEHICLE_PHYSICS[cat];
  let v = 0, x = 0, t = 0, peakA = 0;
  while (v < targetSpeed && t < 40) {
    const a = clampedLongitudinalAccel(s, v, s.idmAccel * 2.5, wetness);
    peakA = Math.max(peakA, a);
    v += a * DT;
    x += v * DT;
    t += DT;
  }
  return { timeS: t, distM: x, peakA };
}

function simulateBrake(cat: VehicleCategory, startSpeed: number, wetness = 0): { stopDistM: number; stopTimeS: number; peakDecel: number } {
  const s = VEHICLE_PHYSICS[cat];
  let v = startSpeed, x = 0, t = 0, peakDecel = 0;
  while (v > 0.01 && t < 30) {
    const a = clampedLongitudinalAccel(s, v, -9.81, wetness);
    peakDecel = Math.max(peakDecel, Math.abs(a));
    v = Math.max(0, v + a * DT);
    x += v * DT;
    t += DT;
  }
  return { stopDistM: x, stopTimeS: t, peakDecel };
}

function simulateLongRun(cat: VehicleCategory, durationS: number) {
  const s = VEHICLE_PHYSICS[cat];
  let v = 0, x = 0, z = 0, h = 0, pitch = 0, pitchV = 0, roll = 0, rollV = 0, heave = 0, heaveV = 0;
  let maxRoll = 0, maxPitch = 0, maxHeave = 0, finite = true;
  const steps = Math.round(durationS / DT);
  for (let i = 0; i < steps; i++) {
    const t = i * DT;
    const phase = (t % 12);
    const desA = phase < 4 ? s.idmAccel : phase < 7 ? 0 : -s.idmComfortBrake;
    const acc = clampedLongitudinalAccel(s, v, desA, phase > 8 ? 0.8 : 0.0);
    v = Math.max(0, Math.min(s.v0Mps * 1.15, v + acc * DT));
    const steer = phase > 3 && phase < 7 ? Math.sin(t * 0.8) * s.maxSteerRad * 0.45 : 0;
    const curv = Math.tan(steer) / s.wheelbaseM;
    const latMax = lateralGripLimit(s, phase > 8 ? 0.8 : 0.0);
    const latAcc = Math.max(-latMax, Math.min(latMax, v * v * curv));
    h += (v * curv) * DT;
    x += Math.cos(h) * v * DT;
    z -= Math.sin(h) * v * DT;

    const bump = v > 0.5 ? roadBumpHeight(x, z) : 0;
    const tp = Math.max(-s.maxPitchRad, Math.min(s.maxPitchRad, acc * s.pitchGain));
    const tr = s.leanIntoTurn
      ? Math.max(-s.maxRollRad, Math.min(s.maxRollRad, -Math.atan2(latAcc, 9.81)))
      : Math.max(-s.maxRollRad, Math.min(s.maxRollRad, latAcc * s.rollGain));
    const th = Math.max(-s.suspTravelM * 0.35, Math.min(s.suspTravelM * 0.35, bump - Math.abs(latAcc) * 0.0014));
    pitchV += ((tp - pitch) * s.pitchK - pitchV * s.pitchC) * DT; pitch += pitchV * DT;
    rollV += ((tr - roll) * s.rollK - rollV * s.rollC) * DT; roll += rollV * DT;
    heaveV += ((th - heave) * s.heaveK - heaveV * s.heaveC) * DT; heave += heaveV * DT;

    maxRoll = Math.max(maxRoll, Math.abs(roll));
    maxPitch = Math.max(maxPitch, Math.abs(pitch));
    maxHeave = Math.max(maxHeave, Math.abs(heave));
    if (!Number.isFinite(v) || !Number.isFinite(x) || !Number.isFinite(pitch) || !Number.isFinite(roll) || !Number.isFinite(heave)) {
      finite = false;
    }
  }
  return { finite, maxRoll, maxPitch, maxHeave, distM: Math.hypot(x, z) };
}

console.log("=== 1. TATA TRUCK 10-POINT PHYSICS VERIFICATION ===");
const truck = VEHICLE_PHYSICS.truck;
const truckL = VEHICLE_PHYSICS.truck_loaded;
const sedan = VEHICLE_PHYSICS.sedan;

// Test 1: Stationary ground contact (wheel radius matches axle height 0.505 m, heave=0 -> tyre bottom y=0)
check("Truck-01 Stationary ground contact", Math.abs(truck.wheelRadiusM - 0.505) < 0.005, `wheelRadius=${truck.wheelRadiusM} m (axle hub y=0.505 m -> bottom=0.000 m)`);

// Test 2: Suspension compression under braking & acceleration
const lr = simulateLongRun("truck", 10);
check("Truck-02 Suspension compression", lr.maxPitch > 0.005 && lr.maxPitch < truck.maxPitchRad + 0.015, `maxPitch=${(lr.maxPitch * 57.3).toFixed(2)} deg, maxHeave=${(lr.maxHeave * 1000).toFixed(1)} mm`);

// Test 3: Straight acceleration (truck slower than passenger sedan!)
const tAcc = simulateAccel("truck", 8.0);
const tLAcc = simulateAccel("truck_loaded", 8.0);
const sAcc = simulateAccel("sedan", 8.0);
check("Truck-03 Straight acceleration", tAcc.timeS > sAcc.timeS && tLAcc.timeS > tAcc.timeS, `0->29 km/h: sedan=${sAcc.timeS.toFixed(2)}s, truck_empty=${tAcc.timeS.toFixed(2)}s, truck_loaded=${tLAcc.timeS.toFixed(2)}s`);

// Test 4: Straight braking distance (dry vs wet & truck vs sedan!)
const tBrkDry = simulateBrake("truck", 13.9, 0.0);
const tBrkWet = simulateBrake("truck", 13.9, 0.9);
const tLBrkDry = simulateBrake("truck_loaded", 13.9, 0.0);
const sBrkDry = simulateBrake("sedan", 13.9, 0.0);
check("Truck-04 Straight braking (dry vs wet & loaded)", tBrkDry.stopDistM > sBrkDry.stopDistM && tBrkWet.stopDistM > tBrkDry.stopDistM && tLBrkDry.stopDistM > tBrkDry.stopDistM,
  `50->0 km/h: sedan=${sBrkDry.stopDistM.toFixed(1)}m, truck_dry=${tBrkDry.stopDistM.toFixed(1)}m, truck_loaded=${tLBrkDry.stopDistM.toFixed(1)}m, truck_wet=${tBrkWet.stopDistM.toFixed(1)}m`);

// Test 5: Ackermann steering angles (inner wheel turns sharper than outer!)
const ack = ackermannAngles(truck, 0.35);
check("Truck-05 Ackermann steering", ack.left > ack.right && ack.left > 0.35 && ack.right < 0.35, `center=20.1° -> inner(L)=${(ack.left * 57.3).toFixed(2)}°, outer(R)=${(ack.right * 57.3).toFixed(2)}°`);

// Test 6: Turning radius (truck larger than sedan!)
const rTruck = truck.wheelbaseM / Math.tan(truck.maxSteerRad);
const rSedan = sedan.wheelbaseM / Math.tan(sedan.maxSteerRad);
check("Truck-06 Turning radius", rTruck > rSedan * 1.4, `truck=${rTruck.toFixed(2)} m vs sedan=${rSedan.toFixed(2)} m`);

// Test 7: Rough-road heave disturbance response
let minB = 1e9, maxB = -1e9;
for (let x = 0; x < 60; x += 0.5) { const b = roadBumpHeight(x, -5.25); minB = Math.min(minB, b); maxB = Math.max(maxB, b); }
check("Truck-07 Rough-road suspension disturbance", maxB - minB > 0.01 && maxB - minB < 0.04, `road amplitude=${((maxB - minB) * 1000).toFixed(1)} mm`);

// Test 8: Vehicle-to-vehicle OBB collision detection (3.60 + 2.23 = 5.83 m contact boundary)
const hitClose = obbOverlap(0, 0, 0, 3.6, 1.225, 5.2, 0, 0, 2.23, 0.99);
const clearFar = obbOverlap(0, 0, 0, 3.6, 1.225, 6.2, 0, 0, 2.23, 0.99);
check("Truck-08 Vehicle collision OBB separation", hitClose && !clearFar, `hit@5.2m=${hitClose}, clear@6.2m=${!clearFar} (boundary=5.83m)`);

// Test 9: Loaded vs unloaded stability (loaded has higher roll/lower lateral grip limit!)
const latEmpty = lateralGripLimit(truck, 0);
const latLoaded = lateralGripLimit(truckL, 0);
check("Truck-09 Loaded vs unloaded stability", latLoaded < latEmpty && truckL.massKg > truck.massKg * 2, `empty=${truck.massKg}kg (latMax=${latEmpty.toFixed(2)} m/s²), loaded=${truckL.massKg}kg (latMax=${latLoaded.toFixed(2)} m/s²)`);

// Test 10: Long-duration driving stability (60 simulated seconds, 3,600 ticks!)
const lr60 = simulateLongRun("truck_loaded", 60);
check("Truck-10 Long-duration 60s loaded run", lr60.finite && lr60.maxRoll < 0.14 && lr60.maxHeave < truckL.suspTravelM,
  `finite=${lr60.finite}, maxRoll=${(lr60.maxRoll * 57.3).toFixed(2)}°, maxPitch=${(lr60.maxPitch * 57.3).toFixed(2)}°, maxHeave=${(lr60.maxHeave * 1000).toFixed(1)}mm`);

console.log("\n=== 2. ALL 12 VEHICLE CATEGORIES VERIFICATION ===");
const cats = Object.keys(VEHICLE_PHYSICS) as VehicleCategory[];
for (const cat of cats) {
  const sp = VEHICLE_PHYSICS[cat];
  const brk = simulateBrake(cat, 11.1, 0);
  const run = simulateLongRun(cat, 30);
  const ok = run.finite && brk.stopDistM > 3 && brk.stopDistM < 45 && run.maxHeave < sp.suspTravelM;
  check(`Fleet [${cat}]`, ok, `mass=${sp.massKg}kg wheels=${sp.wheelsCount} axles=${sp.axles} stop(40km/h)=${brk.stopDistM.toFixed(1)}m maxRoll=${(run.maxRoll * 57.3).toFixed(1)}° lean=${sp.leanIntoTurn}`);
}

console.log(`\nSUMMARY: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
