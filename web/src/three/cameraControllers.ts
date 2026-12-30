// Dual-mode 360° camera system: independent interior cockpit look and exterior chase/orbit controllers.
// Neither controller mutates vehicle physics, steering, navigation, autopilot, or the AI perception camera.
import * as THREE from "three";
import type { Collider } from "./city/network";

export type CameraMode = "interior" | "exterior";

export interface CameraPoseInput {
  x: number;
  z: number;
  h: number;
  heave: number;
  speed: number;
  acc: number;
  latAcc: number;
  tiltWorldMatrix: THREE.Matrix4;
}

export interface CameraOutput {
  position: THREE.Vector3;
  quaternion: THREE.Quaternion;
  fov: number;
  near: number;
}

const DEFAULT_INTERIOR_PITCH = -0.09;
const DEFAULT_INTERIOR_FOV = 68;
const INTERIOR_MIN_PITCH = -1.18;
const INTERIOR_MAX_PITCH = 1.05;
const INTERIOR_MIN_FOV = 38;
const INTERIOR_MAX_FOV = 85;
// Fixed occupant's-eye pivot inside the Tesla Cybercab right-hand lounge seat (pulled back & slightly higher)
const INTERIOR_PIVOT_LOCAL = new THREE.Vector3(-0.26, 1.175, 0.34);

const DEFAULT_EXTERIOR_YAW = 0; // directly behind the vehicle
const DEFAULT_EXTERIOR_PITCH = 0.35; // elevated chase angle above horizon
const DEFAULT_EXTERIOR_DIST = 7.8;
const DEFAULT_EXTERIOR_FOV = 55;
const EXTERIOR_MIN_PITCH = 0.06;
const EXTERIOR_MAX_PITCH = 1.48;
const EXTERIOR_MIN_DIST = 3.6; // strictly outside ego length (4.24m) / 2 + clearance
const EXTERIOR_MAX_DIST = 22.0;
const EXTERIOR_PIVOT_Y = 1.05;
const EXTERIOR_MIN_Y = 0.45;
const EXTERIOR_CAM_RADIUS = 0.35;

export function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

function easeInOutCubic(t: number): number {
  return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
}

/** Ray-AABB entry fraction t in [0, 1] for segment p0 -> p1 in XZ with Y height guard. */
function segmentBoxHitT(
  ox: number, oy: number, oz: number,
  dx: number, dy: number, dz: number,
  minX: number, maxX: number,
  minY: number, maxY: number,
  minZ: number, maxZ: number,
): number | null {
  let tmin = 0;
  let tmax = 1;
  const axes: [number, number, number, number][] = [
    [ox, dx, minX, maxX],
    [oy, dy, minY, maxY],
    [oz, dz, minZ, maxZ],
  ];
  for (const [o, d, lo, hi] of axes) {
    if (Math.abs(d) < 1e-8) {
      if (o < lo || o > hi) return null;
    } else {
      let t1 = (lo - o) / d;
      let t2 = (hi - o) / d;
      if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
      tmin = Math.max(tmin, t1);
      tmax = Math.min(tmax, t2);
      if (tmin > tmax) return null;
    }
  }
  return tmin > 0 && tmin <= 1 ? tmin : null;
}

/** Keeps the camera strictly at the driver's cockpit pivot while allowing full 360° horizontal & vertical look. */
export class InteriorOrbitController {
  yaw = 0;
  pitch = DEFAULT_INTERIOR_PITCH;
  fov = DEFAULT_INTERIOR_FOV;

  private targetYaw = 0;
  private targetPitch = DEFAULT_INTERIOR_PITCH;
  private targetFov = DEFAULT_INTERIOR_FOV;
  private headLat = 0;
  private headLong = 0;
  private headRoll = 0;
  private roadPhase = 0;

  private readonly _eye = new THREE.Vector3();
  private readonly _target = new THREE.Vector3();
  private readonly _lookMat = new THREE.Matrix4();
  private readonly _up = new THREE.Vector3(0, 1, 0);
  private readonly _rollQ = new THREE.Quaternion();
  private readonly _zAxis = new THREE.Vector3(0, 0, 1);

  rotate(deltaX: number, deltaY: number): void {
    // Unbounded 360° horizontal yaw around the interior pivot, clamped vertical pitch
    this.targetYaw = wrapAngle(this.targetYaw - deltaX * 0.006);
    this.targetPitch = Math.max(INTERIOR_MIN_PITCH, Math.min(INTERIOR_MAX_PITCH, this.targetPitch + deltaY * 0.005));
  }

  zoom(deltaY: number): void {
    // Safe optical zoom via FOV only: never moves the camera outside the cabin
    const factor = deltaY > 0 ? 1.06 : 1 / 1.06;
    this.targetFov = Math.max(INTERIOR_MIN_FOV, Math.min(INTERIOR_MAX_FOV, this.targetFov * factor));
  }

  reset(): void {
    this.targetYaw = 0;
    this.targetPitch = DEFAULT_INTERIOR_PITCH;
    this.targetFov = DEFAULT_INTERIOR_FOV;
  }

  snap(): void {
    this.yaw = this.targetYaw;
    this.pitch = this.targetPitch;
    this.fov = this.targetFov;
  }

  update(dt: number, pose: CameraPoseInput, out: CameraOutput): void {
    const kRot = 1 - Math.exp(-16 * dt);
    this.yaw = wrapAngle(this.yaw + wrapAngle(this.targetYaw - this.yaw) * kRot);
    this.pitch += (this.targetPitch - this.pitch) * kRot;
    this.fov += (this.targetFov - this.fov) * (1 - Math.exp(-12 * dt));

    // Subtle cabin head motion clamped strictly inside the vehicle interior
    const speedFactor = Math.min(1, Math.abs(pose.speed) / 22);
    const kH = 1 - Math.exp(-8 * dt);
    this.headLat += (Math.max(-0.035, Math.min(0.035, pose.latAcc * 0.004)) - this.headLat) * kH;
    this.headLong += (Math.max(-0.03, Math.min(0.03, -pose.acc * 0.0035)) - this.headLong) * kH;
    this.headRoll += (Math.max(-0.02, Math.min(0.02, -pose.latAcc * 0.0022)) - this.headRoll) * kH;
    this.roadPhase += dt * (4 + Math.abs(pose.speed) * 0.55);
    const bob = (Math.sin(this.roadPhase) * 0.0022 + Math.sin(this.roadPhase * 2.3) * 0.001) * speedFactor;

    this._eye.set(
      INTERIOR_PIVOT_LOCAL.x + this.headLong,
      INTERIOR_PIVOT_LOCAL.y + bob,
      INTERIOR_PIVOT_LOCAL.z + this.headLat,
    ).applyMatrix4(pose.tiltWorldMatrix);

    const worldYaw = pose.h + this.yaw;
    const cp = Math.cos(this.pitch);
    const sp = Math.sin(this.pitch);
    this._target.set(
      this._eye.x + Math.cos(worldYaw) * cp,
      this._eye.y + sp,
      this._eye.z - Math.sin(worldYaw) * cp,
    );

    out.position.copy(this._eye);
    this._lookMat.lookAt(this._eye, this._target, this._up);
    out.quaternion.setFromRotationMatrix(this._lookMat);
    if (Math.abs(this.headRoll) > 1e-4) {
      this._rollQ.setFromAxisAngle(this._zAxis, this.headRoll);
      out.quaternion.multiply(this._rollQ);
    }
    out.fov = this.fov;
    out.near = 0.06;
  }
}

/** Independent 360° exterior chase/orbit controller centred on the vehicle with collision pullback. */
export class ExteriorOrbitController {
  yaw = DEFAULT_EXTERIOR_YAW;
  pitch = DEFAULT_EXTERIOR_PITCH;
  dist = DEFAULT_EXTERIOR_DIST;
  fov = DEFAULT_EXTERIOR_FOV;

  private targetYaw = DEFAULT_EXTERIOR_YAW;
  private targetPitch = DEFAULT_EXTERIOR_PITCH;
  private targetDist = DEFAULT_EXTERIOR_DIST;
  private inertiaDist = 0;
  private readonly _pos = new THREE.Vector3();
  private readonly _pivot = new THREE.Vector3();
  private readonly _want = new THREE.Vector3();
  private readonly _lookMat = new THREE.Matrix4();
  private readonly _up = new THREE.Vector3(0, 1, 0);
  private initialized = false;

  rotate(deltaX: number, deltaY: number): void {
    this.targetYaw = wrapAngle(this.targetYaw - deltaX * 0.008);
    this.targetPitch = Math.max(EXTERIOR_MIN_PITCH, Math.min(EXTERIOR_MAX_PITCH, this.targetPitch + deltaY * 0.006));
  }

  zoom(deltaY: number): void {
    const factor = deltaY > 0 ? 1.1 : 1 / 1.1;
    this.targetDist = Math.max(EXTERIOR_MIN_DIST, Math.min(EXTERIOR_MAX_DIST, this.targetDist * factor));
  }

  reset(): void {
    this.targetYaw = DEFAULT_EXTERIOR_YAW;
    this.targetPitch = DEFAULT_EXTERIOR_PITCH;
    this.targetDist = DEFAULT_EXTERIOR_DIST;
  }

  snap(): void {
    this.yaw = this.targetYaw;
    this.pitch = this.targetPitch;
    this.dist = this.targetDist;
    this.initialized = false;
  }

  update(dt: number, pose: CameraPoseInput, colliders: readonly Collider[], out: CameraOutput): void {
    const kRot = this.initialized ? 1 - Math.exp(-14 * dt) : 1;
    this.yaw = wrapAngle(this.yaw + wrapAngle(this.targetYaw - this.yaw) * kRot);
    this.pitch += (this.targetPitch - this.pitch) * kRot;
    this.dist += (this.targetDist - this.dist) * (this.initialized ? 1 - Math.exp(-12 * dt) : 1);

    this._pivot.set(pose.x, pose.heave + EXTERIOR_PIVOT_Y, pose.z);

    // yaw = 0 places the camera directly behind the vehicle heading h
    // Subtle natural acceleration/braking chase inertia (pulls back slightly on acceleration, closes in on braking)
    const targetInertia = Math.max(-0.42, Math.min(0.65, pose.acc * 0.085));
    this.inertiaDist += (targetInertia - this.inertiaDist) * (1 - Math.exp(-5.5 * dt));
    const effDist = Math.max(EXTERIOR_MIN_DIST, Math.min(EXTERIOR_MAX_DIST, this.dist + this.inertiaDist));
    const a = pose.h + this.yaw;
    const ce = Math.cos(this.pitch);
    const se = Math.sin(this.pitch);
    let dx = -Math.cos(a) * effDist * ce;
    let dy = se * effDist;
    let dz = Math.sin(a) * effDist * ce;

    // Prevent dipping below road plane
    if (this._pivot.y + dy < EXTERIOR_MIN_Y) {
      dy = EXTERIOR_MIN_Y - this._pivot.y;
    }

    // Pull forward if a nearby solid world object (building/shelter/island/wall) lies between pivot and camera
    let safeFrac = 1.0;
    const reach = this.dist + 2.5;
    for (let i = 0; i < colliders.length; i++) {
      const c = colliders[i];
      // Ignore very thin poles (lamps/sign posts) so they don't snap-jump the chase view
      if (c.hx < 0.35 && c.hz < 0.35) continue;
      if (Math.abs(c.cx - this._pivot.x) > reach + c.hx || Math.abs(c.cz - this._pivot.z) > reach + c.hz) continue;
      const hitT = segmentBoxHitT(
        this._pivot.x, this._pivot.y, this._pivot.z,
        dx, dy, dz,
        c.cx - c.hx - EXTERIOR_CAM_RADIUS, c.cx + c.hx + EXTERIOR_CAM_RADIUS,
        -0.5, c.h + EXTERIOR_CAM_RADIUS,
        c.cz - c.hz - EXTERIOR_CAM_RADIUS, c.cz + c.hz + EXTERIOR_CAM_RADIUS,
      );
      if (hitT !== null && hitT < safeFrac) {
        safeFrac = hitT;
      }
    }
    const minFrac = Math.min(1, EXTERIOR_MIN_DIST / Math.max(this.dist, EXTERIOR_MIN_DIST));
    if (safeFrac < 1.0) {
      const clamped = Math.max(minFrac, safeFrac - 0.03);
      dx *= clamped;
      dy *= clamped;
      dz *= clamped;
    }

    this._want.set(
      this._pivot.x + dx,
      Math.max(EXTERIOR_MIN_Y, this._pivot.y + dy),
      this._pivot.z + dz,
    );

    if (!this.initialized) {
      this._pos.copy(this._want);
      this.initialized = true;
    } else {
      const alpha = 1 - Math.exp(-10 * dt);
      this._pos.lerp(this._want, alpha);
    }

    out.position.copy(this._pos);
    this._lookMat.lookAt(this._pos, this._pivot, this._up);
    out.quaternion.setFromRotationMatrix(this._lookMat);
    out.fov = this.fov;
    out.near = 0.2;
  }
}

/** Coordinates alternating Interior 360° <-> Exterior 360° modes with smooth transitions and zero drift. */
export class DualCameraRig {
  mode: CameraMode = "interior";
  readonly interior = new InteriorOrbitController();
  readonly exterior = new ExteriorOrbitController();

  private readonly _out: CameraOutput = {
    position: new THREE.Vector3(),
    quaternion: new THREE.Quaternion(),
    fov: DEFAULT_INTERIOR_FOV,
    near: 0.06,
  };
  private readonly _fromPos = new THREE.Vector3();
  private readonly _fromQuat = new THREE.Quaternion();
  private _fromFov = DEFAULT_INTERIOR_FOV;
  private _transT = 1;
  private _transDur = 0.45;
  private _hasRendered = false;

  setMode(next: CameraMode, instant = false): void {
    if (next === this.mode && !instant) return;
    if (this._hasRendered && !instant) {
      this._fromPos.copy(this._out.position);
      this._fromQuat.copy(this._out.quaternion);
      this._fromFov = this._out.fov;
      this._transT = 0;
    } else {
      this._transT = 1;
    }
    this.mode = next;
    if (next === "exterior") {
      this.exterior.reset();
      if (instant) this.exterior.snap();
    } else {
      this.interior.reset();
      if (instant) this.interior.snap();
    }
  }

  toggle(): CameraMode {
    const next: CameraMode = this.mode === "interior" ? "exterior" : "interior";
    this.setMode(next);
    return next;
  }

  rotate(deltaX: number, deltaY: number): void {
    if (this.mode === "interior") this.interior.rotate(deltaX, deltaY);
    else this.exterior.rotate(deltaX, deltaY);
  }

  zoom(deltaY: number): void {
    if (this.mode === "interior") this.interior.zoom(deltaY);
    else this.exterior.zoom(deltaY);
  }

  resetCurrent(): void {
    if (this.mode === "interior") this.interior.reset();
    else this.exterior.reset();
  }

  update(dt: number, pose: CameraPoseInput, colliders: readonly Collider[], cam: THREE.PerspectiveCamera): void {
    if (this.mode === "interior") {
      this.interior.update(dt, pose, this._out);
    } else {
      this.exterior.update(dt, pose, colliders, this._out);
    }

    if (this._transT < 1) {
      this._transT = Math.min(1, this._transT + dt / this._transDur);
      const e = easeInOutCubic(this._transT);
      cam.position.lerpVectors(this._fromPos, this._out.position, e);
      cam.quaternion.slerpQuaternions(this._fromQuat, this._out.quaternion, e);
      const fov = THREE.MathUtils.lerp(this._fromFov, this._out.fov, e);
      const near = this.mode === "interior" && this._transT > 0.65 ? 0.06 : 0.2;
      if (Math.abs(cam.fov - fov) > 1e-3 || cam.near !== near) {
        cam.fov = fov;
        cam.near = near;
        cam.updateProjectionMatrix();
      }
    } else {
      cam.position.copy(this._out.position);
      cam.quaternion.copy(this._out.quaternion);
      if (Math.abs(cam.fov - this._out.fov) > 1e-3 || cam.near !== this._out.near) {
        cam.fov = this._out.fov;
        cam.near = this._out.near;
        cam.updateProjectionMatrix();
      }
    }
    this._hasRendered = true;
  }
}
