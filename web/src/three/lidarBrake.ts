// Last-resort braking from the virtual scan only. Works between camera packets
// and while the WebSocket is offline. Ranges are normalized, ray zero is forward.
import { WB } from "./petalCar";

type Pose = { v: number; steer: number; gear: string; L: number; W: number; acc?: number; maxSteer?: number; wheelbase?: number; grip?: number; lateralGrip?: number; x?: number; z?: number; h?: number };
type ScanPose = { x: number; z: number; h: number };
type Return = { x: number; y: number; vx: number; vy: number };
type Cluster = { x: number; y: number; size: number; rays: number[]; minX: number; maxX: number; minY: number; maxY: number };
type ScanHistory = { t: number; groups: Cluster[] };

export function emergencyDistance(speed: number, acceleration = 0, grip = 1): number {
  return .30 + .16 * speed + speed * speed / (18 * grip) + Math.max(0, acceleration) * (.014 + speed / 80);
}
export function slowdownCap(speed: number, gap: number, grip = 1): number {
  if (!Number.isFinite(gap)) return 1;
  const available = Math.max(.01, gap - .30 - .22 * speed);
  const safeSpeed = Math.sqrt(6 * grip * available);
  if (speed < safeSpeed) return Math.min(.4, Math.max(.015, .4 * (safeSpeed - speed)));
  return -Math.min(.85, Math.max(.08, speed * speed / (18 * grip * available)));
}

// Keep braking while the current stopping corridor is occupied, hold through
// transient dropouts, and require consecutive valid clear scans before release.
// Invalid scans (NaN, Infinity, empty, out-of-range) fail safe and never clear.
export class LidarBrake {
  private lastClearStamp = -Infinity;
  private gear = "";
  private clearFrames = 0;
  private latched = false;
  readonly clearFramesRequired: number;
  invalidScan = false;
  slowCap = 1;
  gapM = Infinity;
  private history: ScanHistory[] = [];
  private velocities = new Map<number, [number, number]>();
  private trackedStamp = -Infinity;

  constructor(clearFramesRequired = 5) {
    this.clearFramesRequired = Math.max(1, clearFramesRequired);
  }

  reset(): void {
    this.lastClearStamp = -Infinity;
    this.gear = "";
    this.clearFrames = 0;
    this.latched = false;
    this.invalidScan = false;
    this.slowCap = 1; this.gapM = Infinity; this.history = []; this.velocities.clear(); this.trackedStamp = -Infinity;
  }

  update(ego: Pose, scan: Float32Array, range: number, steerCmd?: number, stamp?: number, scanPose?: ScanPose, scanAge = 0): boolean {
    if (this.gear !== ego.gear) {
      this.lastClearStamp = -Infinity;
      this.clearFrames = 0;
      this.latched = false;
    }
    this.gear = ego.gear;

    if (!isValidScan(scan, range)) {
      this.history = []; this.velocities.clear(); this.trackedStamp = -Infinity;
      this.invalidScan = true; this.slowCap = -1; this.gapM = 0;
      this.clearFrames = 0;
      this.latched = true;
      return true;
    }
    this.invalidScan = false;

    const speed = Math.abs(ego.v);
    const accelerating = Math.max(0, (ego.acc ?? 0) * (ego.gear === "R" ? -1 : 1));
    // Budget a scan interval in addition to the brake actuator delay.
    const travel = emergencyDistance(speed, accelerating, ego.grip) + speed * .05;
    const comfort = Math.min(range - 3, Math.max(3, .30 + .35 * speed + speed * speed / (6 * (ego.grip ?? 1)) + accelerating * (.04 + speed / 40) + 2));
    const target = steerCmd === undefined ? ego.steer : steerCmd * (ego.maxSteer ?? .61);
    if (stamp !== undefined && scanPose && stamp !== this.trackedStamp) {
      this.track(scan, range, stamp, scanPose);
      this.trackedStamp = stamp;
    }
    const returns = scanReturns(ego, scan, range, Math.max(comfort, travel), scanPose, this.velocities);
    const elapsed = Math.max(0, Math.min(.25, scanAge));
    const hit = Number.isFinite(sweptGap(ego, returns, travel, target, elapsed, true));
    this.gapM = sweptGap(ego, returns, Math.max(comfort, travel), target, elapsed);
    this.slowCap = slowdownCap(speed, this.gapM, ego.grip);
    if (hit) {
      this.lastClearStamp = stamp ?? -Infinity;
      this.clearFrames = 0;
      this.latched = true;
      return true;
    }
    if (this.latched) {
      if (stamp === undefined || stamp !== this.lastClearStamp) {
        this.clearFrames += 1;
        this.lastClearStamp = stamp ?? -Infinity;
      }
      if (this.clearFrames < this.clearFramesRequired) {
        return true;
      }
      this.latched = false;
      this.clearFrames = 0;
      this.lastClearStamp = -Infinity;
    }
    return false;
  }

  /** Associate compact, contiguous LiDAR surfaces in world coordinates.
   * Ego motion is removed before velocity estimation. Static walls and
   * large, changing silhouettes aren't assigned moving-object forecasts. */
  private track(scan: Float32Array, range: number, t: number, pose: ScanPose) {
    if (this.history.length && t < this.history[this.history.length - 1].t) this.history = [];
    const groups = clusters(scan, range, pose);
    this.history = this.history.filter(p => t - p.t <= .32);
    const old = [...this.history].reverse().find(p => t - p.t >= .12);
    const check = [...this.history].reverse().find(p => t - p.t >= .055 && t - p.t < .12);
    this.velocities.clear();
    if (old && check) {
      const dt = t - old.t;
      for (const g of groups) {
        const ranked = old.groups.map(o => ({o, d: Math.hypot(g.x - o.x, g.y - o.y)})).sort((a,b) => a.d-b.d);
        const m = ranked[0];
        if (!m || m.d < .55 * dt || m.d > 22 * dt || Math.abs(g.size - m.o.size) > Math.max(.65, .5 * g.size)) continue;
        if (ranked[1] && ranked[1].d < m.d + .2) continue;
        if (groups.some(q => q !== g && Math.hypot(q.x - m.o.x, q.y - m.o.y) < m.d)) continue;
        const vx = (g.x - m.o.x) / dt, vy = (g.y - m.o.y) / dt;
        // A second independent time baseline rejects a changing visible face
        // (e.g. passing a stopped taxi) mistaken for a lateral-moving object.
        const age = t - check.t;
        const px = g.x - vx * age, py = g.y - vy * age;
        if (!check.groups.some(o => Math.hypot(o.x - px, o.y - py) <= .20 + .12 * Math.hypot(vx, vy) * age
            && Math.abs(o.size - g.size) <= Math.max(.65, .5 * g.size))) continue;
        // A visible surface can grow/shrink as an adjacent car passes.
        // Translation requires both world-coordinate support edges to move
        // coherently. A stationary edge is not a lateral cut-in.
        const coherent = (lo: number, hi: number) => lo * hi > 0
          ? Math.sign(lo) * Math.min(Math.abs(lo), Math.abs(hi)) / dt : 0;
        const ex = coherent(g.minX - m.o.minX, g.maxX - m.o.maxX);
        const ey = coherent(g.minY - m.o.minY, g.maxY - m.o.maxY);
        for (const i of g.rays) this.velocities.set(i, [ex, ey]);
      }
    }
    this.history.push({ t, groups });
  }

}

function isValidScan(scan: Float32Array | null | undefined, range: number): boolean {
  if (!scan || scan.length !== 720 || !Number.isFinite(range) || range <= 0) return false;
  for (let i = 0; i < scan.length; i++) {
    const v = scan[i];
    if (!Number.isFinite(v) || v < 0 || v > 1) return false;
  }
  return true;
}

function clusters(scan: Float32Array, range: number, pose: ScanPose): Cluster[] {
  const groups: number[][] = [];
  let current: number[] = [];
  const flush = () => { if (current.length) groups.push(current); current = []; };
  for (let i = 0; i < scan.length; i++) {
    const d = scan[i] * range;
    if (scan[i] >= .999 || d > 35) { flush(); continue; }
    if (current.length && Math.abs(d - scan[current[current.length - 1]] * range) > .55) flush();
    current.push(i);
  }
  flush();
  if (groups.length > 1 && groups[0][0] === 0 && groups[groups.length - 1][groups[groups.length - 1].length - 1] === scan.length - 1
      && Math.abs(scan[0] - scan[scan.length-1]) * range < .55) groups[0].unshift(...groups.pop()!);
  const result: Cluster[] = [];
  for (const rays of groups) {
    if (rays.length < 3) continue;
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const i of rays) {
      const a = pose.h + i * 2 * Math.PI / scan.length, r = scan[i] * range;
      const x = pose.x + r * Math.cos(a), y = -pose.z + r * Math.sin(a);
      minX = Math.min(minX, x); maxX = Math.max(maxX, x); minY = Math.min(minY, y); maxY = Math.max(maxY, y);
    }
    const size = Math.max(maxX - minX, maxY - minY);
    if (size >= .18 && size <= 5.5) result.push({ x: (minX+maxX)/2, y: (minY+maxY)/2, size, rays, minX, maxX, minY, maxY });
  }
  return result;
}

function scanReturns(ego: Pose, scan: Float32Array, range: number, travel: number, scanPose: ScanPose | undefined, velocities: Map<number, [number, number]>): Return[] {
  const points: Return[] = [];
  const yaw = scanPose && ego.h !== undefined ? scanPose.h - ego.h : 0;
  const dx0 = scanPose && ego.x !== undefined ? scanPose.x - ego.x : 0;
  const dy0 = scanPose && ego.z !== undefined ? ego.z - scanPose.z : 0;
  const ch = Math.cos(ego.h ?? 0), sh = Math.sin(ego.h ?? 0);
  const ox = dx0 * ch + dy0 * sh, oy = -dx0 * sh + dy0 * ch;
  for (let i = 0; i < scan.length; i++) {
    const d = scan[i] * range, vel = velocities.get(i);
    if (scan[i] >= .999 || d > Math.hypot(ego.L/2, ego.W/2) + travel + Math.hypot(ox, oy) + (vel ? 22 : 0)) continue;
    const angle = i * 2 * Math.PI / scan.length + yaw;
    points.push({ x: ox + d * Math.cos(angle), y: oy + d * Math.sin(angle),
      vx: vel ? vel[0] * ch + vel[1] * sh : 0, vy: vel ? -vel[0] * sh + vel[1] * ch : 0 });
  }
  return points;
}

function sweptGap(ego: Pose, points: Return[], travel: number, target: number, scanAge: number, stopping = false): number {
  if ((ego.gear !== "D" && ego.gear !== "R") || !points.length) return Infinity;
  const dir = ego.gear === "D" ? 1 : -1, speed = Math.abs(ego.v);
  const half = ego.L / 2, width = ego.W / 2 + .04;
  const steps = Math.max(1, Math.ceil(travel / .10)), ds = dir * travel / steps;
  let x = 0, y = 0, h = 0, steer = ego.steer, elapsed = 0;
  for (let j = 1; j <= steps; j++) {
    const station = Math.abs(ds) * j;
    const dt = Math.abs(ds) / Math.max(.5, speed * Math.sqrt(1 - (j - 1) / steps));
    elapsed += dt;
    steer += Math.max(-1.6 * dt, Math.min(1.6 * dt, (target - steer) * Math.min(1, dt * 9)));
    const grip = (ego.lateralGrip ?? 8.3) / Math.max(.1, speed * speed * (1 - (j - 1) / steps));
    const k = Math.max(-grip, Math.min(grip, Math.tan(steer) / (ego.wheelbase ?? WB)));
    h += ds * k; x += ds * Math.cos(h); y += ds * Math.sin(h);
    const co = Math.cos(h), si = Math.sin(h);
    const future = scanAge + Math.min(1.5, stopping && speed > .5 ? elapsed : station / Math.max(2, speed));
    for (const p of points) {
      const dx = p.x + p.vx * future - x, dy = p.y + p.vy * future - y;
      const crossing = Math.abs(p.vy) > 1;
      const clearance = width + (crossing ? Math.min(.65, Math.abs(p.vy) * .10) : 0);
      if (Math.abs(dx * co + dy * si) <= half && Math.abs(dy * co - dx * si) <= clearance) return station;
      // Never extrapolate a currently imminent obstacle out of existence.
      if (station <= .30 && Math.abs((p.x-x)*co + (p.y-y)*si) <= half && Math.abs((p.y-y)*co - (p.x-x)*si) <= width) return station;
    }
  }
  return Infinity;
}
