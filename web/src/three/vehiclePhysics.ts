// Per-category real vehicle physics specification and longitudinal/lateral/suspension integrator.
// Derived from representative real-world Indian & global vehicle parameters (mass, CoG, wheelbase,
// track, axle count, torque, braking traction, Ackermann steering geometry, spring-damper suspension).
// NOTE: This runs inside Three.js (WebGL2) — not Unity WheelCollider or Unreal Chaos Vehicles.

export type VehicleCategory =
  | "cybercab"
  | "hatchback"
  | "sedan"
  | "suv"
  | "motorcycle"
  | "scooter"
  | "auto_rickshaw"
  | "pickup"
  | "city_bus"
  | "coach"
  | "truck"
  | "truck_loaded";

export interface CategoryPhysicsSpec {
  label: string;
  massKg: number;
  cogHeightM: number;
  yawInertiaKgM2: number;
  wheelbaseM: number;
  trackWidthM: number;
  axles: number;
  dualRear: boolean;
  maxSteerRad: number;
  /** Peak drive force (N) at wheel contact (engine torque * final drive / wheel radius) */
  maxDriveForceN: number;
  /** Engine max mechanical power (W) */
  maxPowerW: number;
  /** Dry tyre longitudinal peak friction coefficient (mu) */
  muLongDry: number;
  /** Dry tyre lateral peak friction coefficient (mu) */
  muLatDry: number;
  rollingResistCoeff: number;
  aeroDragAreaCdA: number;
  /** Maximum comfortable cruise speed (m/s) & turn speed (m/s) */
  v0Mps: number;
  turnSpeedMps: number;
  /** IDM car-following parameters derived from mass/braking capability */
  idmAccel: number;
  idmComfortBrake: number;
  idmMinGapM: number;
  idmHeadwayS: number;
  /** 2nd-order suspension spring stiffness & damping (pitch / roll / heave) */
  pitchK: number;
  pitchC: number;
  pitchGain: number;
  rollK: number;
  rollC: number;
  rollGain: number;
  heaveK: number;
  heaveC: number;
  maxPitchRad: number;
  maxRollRad: number;
  suspTravelM: number;
  leanIntoTurn: boolean;
  wheelsCount: number;
  wheelRadiusM: number;
}

const G = 9.81;

export const VEHICLE_PHYSICS: Record<VehicleCategory, CategoryPhysicsSpec> = {
  cybercab: {
    label: "Tesla Cybercab (Hero EV)",
    massKg: 1580, cogHeightM: 0.49, yawInertiaKgM2: 2450, wheelbaseM: 2.75, trackWidthM: 1.62,
    axles: 2, dualRear: false, maxSteerRad: 0.61, maxDriveForceN: 10800, maxPowerW: 252000,
    muLongDry: 0.96, muLatDry: 0.88, rollingResistCoeff: 0.011, aeroDragAreaCdA: 0.46,
    v0Mps: 16.5, turnSpeedMps: 9.0, idmAccel: 2.6, idmComfortBrake: 3.0, idmMinGapM: 2.2, idmHeadwayS: 1.25,
    pitchK: 28, pitchC: 7.2, pitchGain: 0.0068, rollK: 34, rollC: 8.0, rollGain: 0.0115, heaveK: 40, heaveC: 9.0,
    maxPitchRad: 0.065, maxRollRad: 0.085, suspTravelM: 0.14, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.335,
  },
  hatchback: {
    label: "Hatchback (e.g. Wagon R / Nano)",
    massKg: 980, cogHeightM: 0.56, yawInertiaKgM2: 1420, wheelbaseM: 2.48, trackWidthM: 1.48,
    axles: 2, dualRear: false, maxSteerRad: 0.48, maxDriveForceN: 3400, maxPowerW: 52000,
    muLongDry: 0.86, muLatDry: 0.78, rollingResistCoeff: 0.013, aeroDragAreaCdA: 0.68,
    v0Mps: 12.2, turnSpeedMps: 8.0, idmAccel: 1.7, idmComfortBrake: 2.35, idmMinGapM: 2.2, idmHeadwayS: 1.28,
    pitchK: 25, pitchC: 6.9, pitchGain: 0.0068, rollK: 28, rollC: 7.3, rollGain: 0.013, heaveK: 36, heaveC: 8.4,
    maxPitchRad: 0.072, maxRollRad: 0.082, suspTravelM: 0.14, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.295,
  },
  sedan: {
    label: "Sedan (e.g. Dzire / Camry)",
    massKg: 1320, cogHeightM: 0.52, yawInertiaKgM2: 2050, wheelbaseM: 2.66, trackWidthM: 1.54,
    axles: 2, dualRear: false, maxSteerRad: 0.46, maxDriveForceN: 4500, maxPowerW: 78000,
    muLongDry: 0.89, muLatDry: 0.82, rollingResistCoeff: 0.012, aeroDragAreaCdA: 0.62,
    v0Mps: 12.8, turnSpeedMps: 8.2, idmAccel: 1.65, idmComfortBrake: 2.3, idmMinGapM: 2.3, idmHeadwayS: 1.32,
    pitchK: 26, pitchC: 7.2, pitchGain: 0.0062, rollK: 30, rollC: 7.8, rollGain: 0.0115, heaveK: 38, heaveC: 8.6,
    maxPitchRad: 0.068, maxRollRad: 0.075, suspTravelM: 0.14, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.315,
  },
  suv: {
    label: "SUV (e.g. Bolero / Scorpio)",
    massKg: 1920, cogHeightM: 0.74, yawInertiaKgM2: 3350, wheelbaseM: 2.82, trackWidthM: 1.64,
    axles: 2, dualRear: false, maxSteerRad: 0.43, maxDriveForceN: 6100, maxPowerW: 102000,
    muLongDry: 0.82, muLatDry: 0.74, rollingResistCoeff: 0.015, aeroDragAreaCdA: 0.96,
    v0Mps: 12.2, turnSpeedMps: 7.2, idmAccel: 1.42, idmComfortBrake: 2.02, idmMinGapM: 2.5, idmHeadwayS: 1.42,
    pitchK: 18, pitchC: 5.4, pitchGain: 0.0078, rollK: 20, rollC: 5.8, rollGain: 0.0155, heaveK: 30, heaveC: 7.2,
    maxPitchRad: 0.075, maxRollRad: 0.088, suspTravelM: 0.19, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.365,
  },
  motorcycle: {
    label: "Motorcycle (with rider)",
    massKg: 215, cogHeightM: 0.68, yawInertiaKgM2: 46, wheelbaseM: 1.32, trackWidthM: 0.0,
    axles: 2, dualRear: false, maxSteerRad: 0.52, maxDriveForceN: 720, maxPowerW: 11500,
    muLongDry: 0.85, muLatDry: 0.78, rollingResistCoeff: 0.016, aeroDragAreaCdA: 0.52,
    v0Mps: 11.8, turnSpeedMps: 8.2, idmAccel: 2.1, idmComfortBrake: 2.75, idmMinGapM: 1.8, idmHeadwayS: 1.05,
    pitchK: 28, pitchC: 7.5, pitchGain: 0.0065, rollK: 24, rollC: 6.8, rollGain: 0.095, heaveK: 38, heaveC: 8.8,
    maxPitchRad: 0.075, maxRollRad: 0.42, suspTravelM: 0.12, leanIntoTurn: true, wheelsCount: 2, wheelRadiusM: 0.30,
  },
  scooter: {
    label: "Scooter (Activa / Vespa + rider)",
    massKg: 185, cogHeightM: 0.58, yawInertiaKgM2: 34, wheelbaseM: 1.26, trackWidthM: 0.0,
    axles: 2, dualRear: false, maxSteerRad: 0.54, maxDriveForceN: 520, maxPowerW: 6200,
    muLongDry: 0.82, muLatDry: 0.75, rollingResistCoeff: 0.017, aeroDragAreaCdA: 0.56,
    v0Mps: 9.8, turnSpeedMps: 7.4, idmAccel: 1.65, idmComfortBrake: 2.4, idmMinGapM: 1.7, idmHeadwayS: 1.05,
    pitchK: 30, pitchC: 7.8, pitchGain: 0.0062, rollK: 26, rollC: 7.1, rollGain: 0.088, heaveK: 42, heaveC: 9.2,
    maxPitchRad: 0.07, maxRollRad: 0.36, suspTravelM: 0.10, leanIntoTurn: true, wheelsCount: 2, wheelRadiusM: 0.24,
  },
  auto_rickshaw: {
    label: "Three-Wheeler Auto-Rickshaw",
    massKg: 560, cogHeightM: 0.64, yawInertiaKgM2: 380, wheelbaseM: 1.82, trackWidthM: 1.15,
    axles: 2, dualRear: false, maxSteerRad: 0.55, maxDriveForceN: 980, maxPowerW: 7800,
    muLongDry: 0.76, muLatDry: 0.62, rollingResistCoeff: 0.020, aeroDragAreaCdA: 1.18,
    v0Mps: 8.4, turnSpeedMps: 6.2, idmAccel: 1.30, idmComfortBrake: 1.95, idmMinGapM: 2.0, idmHeadwayS: 1.25,
    pitchK: 20, pitchC: 5.8, pitchGain: 0.0072, rollK: 22, rollC: 6.2, rollGain: 0.0165, heaveK: 32, heaveC: 7.6,
    maxPitchRad: 0.075, maxRollRad: 0.095, suspTravelM: 0.11, leanIntoTurn: false, wheelsCount: 3, wheelRadiusM: 0.215,
  },
  pickup: {
    label: "Mini Truck / Pickup / Van",
    massKg: 2650, cogHeightM: 0.86, yawInertiaKgM2: 5600, wheelbaseM: 3.10, trackWidthM: 1.66,
    axles: 2, dualRear: true, maxSteerRad: 0.40, maxDriveForceN: 6800, maxPowerW: 92000,
    muLongDry: 0.78, muLatDry: 0.68, rollingResistCoeff: 0.016, aeroDragAreaCdA: 1.85,
    v0Mps: 11.0, turnSpeedMps: 6.8, idmAccel: 1.22, idmComfortBrake: 1.80, idmMinGapM: 2.6, idmHeadwayS: 1.50,
    pitchK: 17, pitchC: 5.2, pitchGain: 0.0080, rollK: 19, rollC: 5.6, rollGain: 0.016, heaveK: 28, heaveC: 6.8,
    maxPitchRad: 0.075, maxRollRad: 0.088, suspTravelM: 0.18, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.36,
  },
  city_bus: {
    label: "Indian City Bus",
    massKg: 11500, cogHeightM: 1.32, yawInertiaKgM2: 78000, wheelbaseM: 5.50, trackWidthM: 2.10,
    axles: 2, dualRear: true, maxSteerRad: 0.46, maxDriveForceN: 18500, maxPowerW: 165000,
    muLongDry: 0.70, muLatDry: 0.60, rollingResistCoeff: 0.014, aeroDragAreaCdA: 5.2,
    v0Mps: 9.2, turnSpeedMps: 5.8, idmAccel: 0.88, idmComfortBrake: 1.35, idmMinGapM: 3.2, idmHeadwayS: 1.85,
    pitchK: 12, pitchC: 4.1, pitchGain: 0.0092, rollK: 13, rollC: 4.3, rollGain: 0.0175, heaveK: 22, heaveC: 5.6,
    maxPitchRad: 0.068, maxRollRad: 0.085, suspTravelM: 0.16, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.48,
  },
  coach: {
    label: "Scania Touring 2026 Multi-Axle Coach",
    massKg: 19800, cogHeightM: 1.48, yawInertiaKgM2: 235000, wheelbaseM: 7.40, trackWidthM: 2.16,
    axles: 3, dualRear: true, maxSteerRad: 0.42, maxDriveForceN: 26000, maxPowerW: 300000,
    muLongDry: 0.68, muLatDry: 0.58, rollingResistCoeff: 0.013, aeroDragAreaCdA: 5.8,
    v0Mps: 9.8, turnSpeedMps: 4.9, idmAccel: 0.72, idmComfortBrake: 1.15, idmMinGapM: 4.0, idmHeadwayS: 2.10,
    pitchK: 10, pitchC: 3.8, pitchGain: 0.0095, rollK: 11, rollC: 3.9, rollGain: 0.0182, heaveK: 19, heaveC: 5.1,
    maxPitchRad: 0.064, maxRollRad: 0.078, suspTravelM: 0.16, leanIntoTurn: false, wheelsCount: 6, wheelRadiusM: 0.505,
  },
  truck: {
    label: "BHARAT-X Heavy Commercial Truck (Unloaded)",
    massKg: 6800, cogHeightM: 1.18, yawInertiaKgM2: 38000, wheelbaseM: 4.18, trackWidthM: 1.92,
    axles: 2, dualRear: true, maxSteerRad: 0.45, maxDriveForceN: 15500, maxPowerW: 134000,
    muLongDry: 0.70, muLatDry: 0.60, rollingResistCoeff: 0.015, aeroDragAreaCdA: 4.6,
    v0Mps: 8.8, turnSpeedMps: 5.5, idmAccel: 0.85, idmComfortBrake: 1.28, idmMinGapM: 3.5, idmHeadwayS: 2.00,
    pitchK: 13, pitchC: 4.3, pitchGain: 0.0088, rollK: 14, rollC: 4.5, rollGain: 0.0165, heaveK: 23, heaveC: 5.8,
    maxPitchRad: 0.065, maxRollRad: 0.080, suspTravelM: 0.17, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.505,
  },
  truck_loaded: {
    label: "BHARAT-X Heavy Commercial Truck (Loaded 16.2 t)",
    massKg: 16200, cogHeightM: 1.56, yawInertiaKgM2: 89000, wheelbaseM: 4.18, trackWidthM: 1.92,
    axles: 2, dualRear: true, maxSteerRad: 0.45, maxDriveForceN: 15500, maxPowerW: 134000,
    muLongDry: 0.64, muLatDry: 0.52, rollingResistCoeff: 0.017, aeroDragAreaCdA: 4.8,
    v0Mps: 8.0, turnSpeedMps: 4.8, idmAccel: 0.58, idmComfortBrake: 1.02, idmMinGapM: 4.2, idmHeadwayS: 2.25,
    pitchK: 10.5, pitchC: 3.8, pitchGain: 0.0102, rollK: 11.5, rollC: 4.1, rollGain: 0.0205, heaveK: 18, heaveC: 4.9,
    maxPitchRad: 0.072, maxRollRad: 0.086, suspTravelM: 0.17, leanIntoTurn: false, wheelsCount: 4, wheelRadiusM: 0.505,
  },
};

export function resolveCategory(type: string, subtype?: string, loaded = false): VehicleCategory {
  if (subtype === "coach") return "coach";
  if (subtype === "scooter") return "scooter";
  if (type === "truck" || subtype === "truck") return loaded ? "truck_loaded" : "truck";
  if (type === "bus" || subtype === "city_bus") return "city_bus";
  if (subtype === "van" || type === "pickup") return "pickup";
  if (type === "auto_rickshaw" || subtype === "cargo_rickshaw") return "auto_rickshaw";
  if (type === "motorcycle") return "motorcycle";
  if (type === "suv" || subtype === "emergency") return "suv";
  if (type === "hatchback" || subtype === "ev") return "hatchback";
  return "sedan";
}

/** Exact Ackermann inner/outer front wheel steering angles given centre bicycle angle (rad). */
export function ackermannAngles(spec: CategoryPhysicsSpec, steerRad: number): { left: number; right: number } {
  if (spec.trackWidthM <= 0.05 || Math.abs(steerRad) < 1e-4) {
    return { left: steerRad, right: steerRad };
  }
  const R = spec.wheelbaseM / Math.tan(steerRad);
  const hw = spec.trackWidthM * 0.5;
  // Positive steerRad = left turn (+Y yaw in Three.js)
  return {
    left: Math.atan(spec.wheelbaseM / (R - hw)),
    right: Math.atan(spec.wheelbaseM / (R + hw)),
  };
}

/** Effective wet/dry tyre friction coefficient (mu drops smoothly with road wetness). */
export function effectiveMu(baseMu: number, wetness: number): number {
  return baseMu * (1 - Math.max(0, Math.min(1, wetness)) * 0.30);
}

/** Physically force-clamped longitudinal acceleration (engine power, rolling resistance, aero drag, tyre mu). */
export function clampedLongitudinalAccel(
  spec: CategoryPhysicsSpec,
  speedMps: number,
  desiredAccelMps2: number,
  wetness = 0,
): number {
  const mu = effectiveMu(spec.muLongDry, wetness);
  const maxBrakeMps2 = mu * G;
  const maxPowerForce = spec.maxPowerW / Math.max(speedMps, 1.5);
  const maxDriveForce = Math.min(spec.maxDriveForceN, maxPowerForce, mu * spec.massKg * G);
  const resistForce = spec.rollingResistCoeff * spec.massKg * G + 0.5 * 1.225 * spec.aeroDragAreaCdA * speedMps * speedMps;
  const maxDriveAccel = Math.max(0, (maxDriveForce - resistForce) / spec.massKg);
  if (desiredAccelMps2 >= 0) return Math.min(desiredAccelMps2, maxDriveAccel);
  return Math.max(desiredAccelMps2, -maxBrakeMps2);
}

/** Safe speed-dependent turning radius limit derived from lateral friction & rollover margin. */
export function lateralGripLimit(spec: CategoryPhysicsSpec, wetness = 0): number {
  const muLat = effectiveMu(spec.muLatDry, wetness);
  const rolloverMaxG = spec.trackWidthM > 0.05 && !spec.leanIntoTurn
    ? (spec.trackWidthM * 0.5) / Math.max(0.25, spec.cogHeightM) * 0.85
    : 1.1;
  return Math.min(muLat, rolloverMaxG) * G;
}

/** Subtle deterministic asphalt micro-undulation disturbance (for live realistic suspension heave/pitch). */
export function roadBumpHeight(x: number, z: number): number {
  return (Math.sin(x * 0.42 + z * 0.13) * 0.008 + Math.sin(x * 1.37 - z * 0.71) * 0.003);
}
