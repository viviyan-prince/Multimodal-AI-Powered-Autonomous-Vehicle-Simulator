// Ego vehicle physics. ONE model for manual and autopilot: both supply the same action
// {steer in [-1,1] (+ = left), throttleBrake in [-1,1] (+ throttle, - brake)} as in MetaDrive.
// Kinematic bicycle + steering-rate limit + friction-limited lateral acceleration + longitudinal forces.
import { colliders, onRoad } from "./city/network";
import { effectiveMu, lateralGripLimit, roadBumpHeight, VEHICLE_PHYSICS } from "./vehiclePhysics";

const spec = VEHICLE_PHYSICS.cybercab;

export type Gear = "P" | "R" | "N" | "D";
/** gear: requested gear (autopilot); the car only shifts at standstill (see shift()) */
export interface Action { steer: number; throttleBrake: number; gear?: Gear }
export interface Hit { kind: "vehicle" | "pedestrian" | "kerb" | "building"; speed: number; id?: number }

export interface ObstacleBox {
  x: number; z: number; h: number; hl: number; hw: number; id: number;
  kind?: "pedestrian"; v?: number;
}

function lerpAngle(a: number, b: number, t: number): number {
  let d = b - a;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return a + d * t;
}

export class EgoDynamics {
  x = 0; z = 0; h = 0; v = 0; steer = 0;          // steer = road-wheel angle (rad); v signed (< 0 in reverse)
  gear: Gear = "D";
  acc = 0; latAcc = 0; pitch = 0; roll = 0; heave = 0; wheelSpin = 0;
  private pitchVel = 0; private rollVel = 0; private heaveVel = 0;
  private prevX = 0; private prevZ = 0; private prevH = 0;
  private prevSteer = 0; private prevWheelSpin = 0;
  private prevPitch = 0; private prevRoll = 0; private prevHeave = 0;
  wetness = 0;
  readonly maxSteer: number = spec.maxSteerRad;
  readonly wheelbase = spec.wheelbaseM;
  get grip() { return effectiveMu(1, this.wetness); }
  get lateralGrip() { return lateralGripLimit(spec, this.wetness); }
  readonly L = 4.24; readonly W = 1.78;
  odometer = 0;

  snapPrev() {
    this.prevX = this.x; this.prevZ = this.z; this.prevH = this.h;
    this.prevSteer = this.steer; this.prevWheelSpin = this.wheelSpin;
    this.prevPitch = this.pitch; this.prevRoll = this.roll; this.prevHeave = this.heave;
  }

  interp(alpha: number) {
    const t = Math.max(0, Math.min(1, alpha));
    return {
      x: this.prevX + (this.x - this.prevX) * t,
      z: this.prevZ + (this.z - this.prevZ) * t,
      h: lerpAngle(this.prevH, this.h, t),
      steer: this.prevSteer + (this.steer - this.prevSteer) * t,
      wheelSpin: this.prevWheelSpin + (this.wheelSpin - this.prevWheelSpin) * t,
      pitch: this.prevPitch + (this.pitch - this.prevPitch) * t,
      roll: this.prevRoll + (this.roll - this.prevRoll) * t,
      heave: this.prevHeave + (this.heave - this.prevHeave) * t,
    };
  }

  reset(x: number, z: number, h: number) {
    this.x = x; this.z = z; this.h = h; this.v = 0; this.steer = 0; this.acc = 0; this.latAcc = 0;
    this.pitch = 0; this.roll = 0; this.heave = 0; this.pitchVel = 0; this.rollVel = 0; this.heaveVel = 0;
    this.gear = "D"; this.lastBrakeSteer = 0; this.wheelSpin = 0; this.snapPrev();
  }

  /** select a gear: only at (near) standstill, like an automatic gearbox with a brake interlock */
  shift(g: Gear): boolean {
    if (g === this.gear) return true;
    if (Math.abs(this.v) > 0.3) return false;
    this.gear = g; this.v = 0; this.acc = 0; return true;
  }

  private stepSuspension(dt: number, x: number, z: number) {
    const targetPitch = Math.max(-spec.maxPitchRad, Math.min(spec.maxPitchRad, this.acc * spec.pitchGain));
    const targetRoll = Math.max(-spec.maxRollRad, Math.min(spec.maxRollRad, this.latAcc * spec.rollGain));
    const targetHeave = roadBumpHeight(x, z) * Math.min(1, Math.abs(this.v) / 6) - Math.abs(this.latAcc) * .0012;
    this.pitchVel += ((targetPitch - this.pitch) * spec.pitchK - this.pitchVel * spec.pitchC) * dt;
    this.pitch += this.pitchVel * dt;
    this.rollVel += ((targetRoll - this.roll) * spec.rollK - this.rollVel * spec.rollC) * dt;
    this.roll += this.rollVel * dt;
    this.heaveVel += ((targetHeave - this.heave) * spec.heaveK - this.heaveVel * spec.heaveC) * dt;
    this.heave += this.heaveVel * dt;
  }

  private integrate(dt: number, a: Action) {
    const target = Math.max(-1, Math.min(1, a.steer)) * this.maxSteer;
    const rate = 1.6;
    this.steer += Math.max(-rate * dt, Math.min(rate * dt, (target - this.steer) * (1 - Math.exp(-dt * 9))));
    const tb = Math.max(-1, Math.min(1, a.throttleBrake));
    const reverse = this.gear === "R";
    const before = this.v, speed = Math.abs(before);
    const tyreAccel = effectiveMu(spec.muLongDry, this.wetness) * 9.81;
    const driveAccel = Math.min(spec.maxDriveForceN, spec.maxPowerW / Math.max(speed, 1.5)) / spec.massKg;
    const drive = tb > 0 && (reverse || this.gear === "D")
      ? reverse ? -tb * 2.2 * Math.max(0, 1 - speed / 3.6) : tb * Math.min(driveAccel, tyreAccel)
      : 0;
    const brake = (this.gear === "P" ? 1 : Math.max(0, -tb)) * 9 * this.grip;
    const resist = spec.rollingResistCoeff * 9.81 + .5 * 1.225 * spec.aeroDragAreaCdA * speed ** 2 / spec.massKg;
    const accel = drive - Math.sign(before) * (brake + resist);
    this.acc += (accel - this.acc) * (1 - Math.exp(-dt * (brake > 0 ? 14 : 10)));
    const candidate = before + this.acc * dt;
    this.v = reverse ? Math.min(0, candidate) : Math.max(0, candidate);
    if (drive === 0 && (before === 0 || Math.abs(this.v) < .01)) { this.v = 0; this.acc = 0; }

    // Tyres share grip between propulsion, braking and cornering. Braking
    // keeps its longitudinal authority while the front tyres turn less.
    const gripUsed = Math.min(1, Math.abs(this.acc) / tyreAccel);
    const lateralBudget = this.lateralGrip * Math.sqrt(1 - gripUsed ** 2);
    const midSpeed = (before + this.v) / 2;
    const limit = lateralBudget / Math.max(midSpeed ** 2, .001);
    const curvature = Math.max(-limit, Math.min(limit, Math.tan(this.steer) / this.wheelbase));
    this.latAcc = midSpeed ** 2 * curvature;
    const distance = midSpeed * dt;
    const nh = this.h + distance * curvature;
    const midHeading = (this.h + nh) / 2;
    return { nx: this.x + Math.cos(midHeading) * distance, nz: this.z - Math.sin(midHeading) * distance, nh, distance };
  }

  private lastBrakeSteer = 0;

  /** Check that a full stop still fits on the mapped road after the next command.
   * No traffic information enters this check. Only the ego state and static kerbs are used. */
  guardKerb(dt: number, a: Action, allowSteeringOverride = true): Action {
    const probe = new EgoDynamics();
    const canStop = (first: Action, straighten = false) => {
      probe.x = this.x; probe.z = this.z; probe.h = this.h;
      probe.v = this.v; probe.acc = this.acc; probe.steer = this.steer; probe.gear = this.gear; probe.wetness = this.wetness;
      const brake = { steer: first.steer, throttleBrake: -1 };
      const steps = Math.ceil((Math.abs(this.v) / (9 * this.grip) + 1) / dt);
      for (let i = 0; i < steps; i++) {
        // When evaluating if a straight-road high-speed nudge truly threatens the kerb,
        // allow normal steering recovery toward 0 instead of assuming a locked circular arc to rest.
        const stepSteer = straighten && i > 0 ? first.steer * Math.max(0, 1 - i * dt * 2.4) : first.steer;
        const { nx, nz, nh } = probe.integrate(dt, i === 0 ? first : { ...brake, steer: stepSteer });
        if (!probe.fitsRoad(nx, nz, nh)) return false;
        // Near standstill the actuator filter decays asymptotically.
        if (Math.abs(probe.v) < 1e-6 && probe.acc * (probe.gear === "R" ? -1 : 1) < 1e-4) return true;
        probe.x = nx; probe.z = nz; probe.h = nh;
      }
      return false;
    };
    const canStraighten = allowSteeringOverride && Math.abs(this.v) > 4.0 && Math.abs(a.steer) < 0.25;
    if (canStop(a) || (canStraighten && canStop(a, true))) {
      this.lastBrakeSteer = a.steer;
      return a;
    }
    if (!allowSteeringOverride) return { ...a, throttleBrake: -1 };
    // Keep following the requested trajectory at a lower acceleration when
    // possible. Full braking is the last resort, not the first response.
    for (const cap of [.15, 0, -.25, -.5]) {
      if (a.throttleBrake <= cap) continue;
      const reduced = {...a, throttleBrake: cap};
      if (canStop(reduced)) {
        this.lastBrakeSteer = a.steer;
        return reduced;
      }
    }
    // Preserve the previous feasible stopping trajectory when a new command would cross a kerb.
    // At rest, steer toward the requested escape before attempting motion.
    const candidates = Math.abs(this.v) < .05 ? [a.steer, this.lastBrakeSteer, 0] : [this.lastBrakeSteer, a.steer, 0];
    for (const steer of candidates) {
      const brake = { ...a, steer, throttleBrake: -1 };
      if (canStop(brake)) {
        this.lastBrakeSteer = steer;
        return brake;
      }
    }
    return { ...a, throttleBrake: -1 };
  }

  /** Simulator-only brake backstop using the same bodies and integration
   * as collision detection. Check a bounded reaction interval followed by a full stop. */
  stoppingConflict(dt: number, requested: Action, boxes: readonly ObstacleBox[], reaction = .16, brake = 1): boolean {
    const speed = Math.abs(this.v);
    if ((this.gear !== "D" && this.gear !== "R") || (speed < .05 && requested.throttleBrake <= 0)) return false;

    const horizon = speed / (9 * brake * this.grip) + .5 + reaction * 2;
    const reach = this.L + (speed + 6.8 * reaction) * horizon;
    const egoRadius = Math.hypot(this.L / 2 + .25, this.W / 2 + .12);
    const nearby = [];
    for (const box of boxes) {
      const radius = egoRadius + Math.hypot(box.hl, box.hw);
      const speed = box.v ?? 0;
      if (Math.hypot(box.x - this.x, box.z - this.z) <= reach + radius + Math.abs(speed) * horizon) {
        nearby.push({ box, radiusSquared: radius * radius, vx: speed * Math.cos(box.h), vz: -speed * Math.sin(box.h) });
      }
    }
    if (!nearby.length) return false;

    const probe = new EgoDynamics();
    probe.x = this.x; probe.z = this.z; probe.h = this.h;
    probe.v = this.v; probe.acc = this.acc; probe.steer = this.steer; probe.gear = this.gear; probe.wetness = this.wetness;
    const braking = { steer: requested.steer, throttleBrake: -brake };
    const lengthMargin = Math.min(.25, speed * .025);
    const widthMargin = Math.min(.12, speed * .015);
    for (let t = dt; t <= horizon; t += dt) {
      const { nx, nz, nh } = probe.integrate(dt, t <= Math.max(reaction, dt) + 1e-8 ? requested : braking);
      for (const { box, radiusSquared, vx, vz } of nearby) {
        const x = box.x + vx * t, z = box.z + vz * t;
        if ((x - nx) ** 2 + (z - nz) ** 2 > radiusSquared) continue;
        if (obbOverlap(nx, nz, nh, this.L / 2 + lengthMargin, this.W / 2 + widthMargin,
            x, z, box.h, box.hl, box.hw)) return true;
      }
      if (t >= reaction && Math.abs(probe.v) < .01 && probe.acc * (this.gear === "R" ? -1 : 1) <= 0) break;
      probe.x = nx; probe.z = nz; probe.h = nh;
    }
    return false;
  }

  /** Choose enough braking for the forecast gap, especially while
   * closing on traffic much slower than the ego car. */
  trafficBrake(dt: number, requested: Action, boxes: readonly ObstacleBox[]): number {
    if (this.stoppingConflict(dt, requested, boxes)) return -1;
    if (Math.abs(this.v) <= 2 || !this.stoppingConflict(dt, requested, boxes, .45)) return 1;
    for (const brake of [.35, .65]) {
      if (requested.throttleBrake <= -brake) continue;
      if (!this.stoppingConflict(dt, requested, boxes, .16, brake)) return -brake;
    }
    return -1;
  }

  private fitsRoad(x: number, z: number, h: number) {
    const co = Math.cos(h), si = Math.sin(h);
    for (let i = -1; i <= 1; i++) {
      const cx = x + co * i * this.L / 2, cz = z - si * i * this.L / 2;
      const dx = si * this.W / 2, dz = co * this.W / 2;
      if (!onRoad(cx - dx, cz - dz) || !onRoad(cx + dx, cz + dz)) return false;
    }
    return true;
  }

  step(dt: number, a: Action, others: readonly ObstacleBox[]): Hit | null {
    this.snapPrev();
    const { nx, nz, nh, distance } = this.integrate(dt, a);
    const speed = Math.abs(this.v);
    // collisions: vehicles (oriented boxes), buildings/poles, kerbs (the car does not drive through them)
    for (const o of others) {
      if (obbOverlap(nx, nz, nh, this.L / 2, this.W / 2, o.x, o.z, o.h, o.hl, o.hw)) {
        const hit: Hit = { kind: o.kind ?? "vehicle", speed, id: o.id };
        this.v = 0; this.acc = 0; this.latAcc = 0; return hit;
      }
    }
    for (const c of colliders) {
      if (obbOverlap(nx, nz, nh, this.L / 2, this.W / 2, c.cx, c.cz, 0, c.hx, c.hz)) {
        const hit: Hit = { kind: "building", speed };
        this.v = 0; this.acc = 0; this.latAcc = 0; return hit;
      }
    }
    if (!this.fitsRoad(nx, nz, nh)) {
      const hit: Hit = { kind: "kerb", speed };
      this.v = 0; this.acc = 0; this.latAcc = 0; return hit;
    }
    this.stepSuspension(dt, nx, nz);
    this.wheelSpin += distance / spec.wheelRadiusM;
    this.x = nx; this.z = nz; this.h = nh; this.odometer += Math.abs(distance);
    return null;
  }
}

/** separating-axis test for two oriented rectangles in the x-z plane */
export function obbOverlap(ax: number, az: number, ah: number, ahl: number, ahw: number,
  bx: number, bz: number, bh: number, bhl: number, bhw: number): boolean {
  const axes = [[Math.cos(ah), -Math.sin(ah)], [Math.sin(ah), Math.cos(ah)], [Math.cos(bh), -Math.sin(bh)], [Math.sin(bh), Math.cos(bh)]];
  const dx = bx - ax, dz = bz - az;
  for (const [ux, uz] of axes) {
    const ra = ahl * Math.abs(Math.cos(ah) * ux - Math.sin(ah) * uz) + ahw * Math.abs(Math.sin(ah) * ux + Math.cos(ah) * uz);
    const rb = bhl * Math.abs(Math.cos(bh) * ux - Math.sin(bh) * uz) + bhw * Math.abs(Math.sin(bh) * ux + Math.cos(bh) * uz);
    if (Math.abs(dx * ux + dz * uz) > ra + rb) return false;
  }
  return true;
}
