import assert from "node:assert/strict";
import { buildNetwork, junctions } from "../web/src/three/city/network";
import { EgoDynamics } from "../web/src/three/dynamics";
import { Lidar } from "../web/src/three/sensors";
import { AILink } from "../web/src/three/ailink";
import { junctionEgoGap } from "../web/src/three/traffic";
import { LidarBrake } from "../web/src/three/lidarBrake";

buildNetwork();
const sensor = new Lidar();
const dt = 1 / 60;
const kerbApproach = new EgoDynamics();
kerbApproach.reset(19, 5.9, Math.PI + .38);
const manualKerb = kerbApproach.guardKerb(dt, {steer: -.1, throttleBrake: .5}, false);
assert.equal(manualKerb.steer, -.1);
assert.ok(manualKerb.throttleBrake < .5);

for (const kmh of [5, 10, 20, 30, 40, 50, -4, -10, 0]) {
  const monitor = new LidarBrake();
  const car = new EgoDynamics();
  const dir = kmh < 0 ? -1 : 1;
  car.reset(30, -5.25, 0);
  car.gear = dir < 0 ? "R" : "D";
  car.v = kmh / 3.6;
  const box = { x: car.x + dir * (dir > 0 ? 26 : 7), z: car.z, h: 0, hl: 2, hw: .9, id: 1 };
  let brake = false, applied = false;
  for (let i = 0; i < 1800; i++) {
    if (i % 3 === 0) {
      sensor.scan(car.x, car.z, car.h, [box]);
      brake = monitor.update(car, sensor.cloud, sensor.range);
      applied ||= brake;
    }
    const throttleBrake = brake ? -1 : kmh === 0 ? 1 : Math.max(0, (Math.abs(kmh / 3.6) - Math.abs(car.v)) * .6 + .03);
    assert.equal(car.step(dt, {steer: 0, throttleBrake}, [box]), null, "impact at " + kmh);
    if (applied && Math.abs(car.v) < .01) break;
  }
  const remaining = Math.abs(box.x - car.x) - car.L / 2 - box.hl;
  assert.ok(applied && Math.abs(car.v) < .01 && remaining > 0, "failed stop at " + kmh);
  console.log(kmh ? kmh + " km/h" : "full acceleration", "clearance", remaining.toFixed(2), "m");
}
const car = new EgoDynamics();
function hazard(x: number, z: number) {
  sensor.scan(0, 0, 0, [{ x, z, h: 0, hl: .3, hw: .3 }]);
  return new LidarBrake().update(car, sensor.cloud, sensor.range);
}
assert.equal(hazard(2.6, 0), true);
assert.equal(hazard(-2.6, 0), false);
car.gear = "R";
assert.equal(hazard(-2.6, 0), true);
car.gear = "D"; car.v = 14;
assert.equal(hazard(8, 2), false);
assert.equal(hazard(8, -2), false);
assert.equal(hazard(8, 0), true);
car.steer = .25; car.v = 8;
assert.equal(hazard(5, -1.2), true);
assert.equal(hazard(5, 1.6), false);

// A delayed image must remain old after the reply arrives. Neither a late
// response nor a frame from before reset may replace newer control data.
class FakeSocket {
  readyState = 1;
  send() {}
  onmessage!: (event: { data: string }) => void;
  reply(seq: number, perception_age_s = 0) { this.onmessage({ data: JSON.stringify({ type: "ai", seq, perception_age_s }) }); }
}
Object.assign(globalThis, { WebSocket: FakeSocket });
const link = new AILink("ws://test", () => ({}));
link.connect();
const socket = link.ws as unknown as FakeSocket;
socket.onmessage({ data: JSON.stringify({ type: "status", state: "ready" }) });
function sendFrame(seq: number) {
  assert.ok(link.send({ seq, t: seq, pose: car }, new ArrayBuffer(0),
    { clone: () => ({}) } as any, null, performance.now() - 600));
}
sendFrame(1);
assert.equal(link.canCapture(), false);
socket.reply(1);
assert.ok(link.age() >= 600);
assert.equal(link.freshControl(1, car.h), false);
assert.equal(link.canCapture(), true);
sendFrame(2);
socket.reply(2);
socket.reply(1);
assert.equal(link.latest?.seq, 2);
sendFrame(3);
assert.equal(link.send({ seq: 4, t: 4, pose: car }, new ArrayBuffer(0), { clone: () => ({}) } as any, null), false);
link.reset();
socket.reply(3);
assert.equal(link.latest, null);
assert.equal(link.age(), Infinity);
assert.ok(link.send({ seq: 5, t: 5, pose: car, mode: "AUTOPILOT" }, new ArrayBuffer(0),
  { clone: () => ({}) } as any, null, performance.now() - 350));
socket.reply(5);
assert.equal(link.rec(5)?.mode, "AUTOPILOT");
assert.equal(link.freshControl(5.2, car.h), true);
assert.equal(link.freshControl(5.4, car.h), false);
assert.equal(link.freshControl(5.2, car.h + .3), false);
const plan = link.latest!;
plan.camera_fusion = { frame: "matched", detections: 1, used_for_scene: true,
  wait_budget_ms: 75, plans: { total: 1, matched_frames: 1, with_detections: 1 } };
link.recordAppliedPlan(plan, 5.2, true, false);
link.recordAppliedPlan(plan, 5.26, false, true);
const applied = link.planMetrics();
assert.equal(applied.samples, 1, "reused physics plan counted twice");
assert.equal(applied.firstUseCameraPlans, 1);
assert.ok(applied.firstUseP50Ms! >= 350, "plan age must start at sensor capture");
assert.equal(applied.latest?.simAgeMs, 260);
assert.equal(applied.latest?.overridden, true);
assert.equal(applied.latest?.fresh, false);
link.reset();
assert.equal(link.planMetrics().samples, 0);
assert.equal(link.planMetrics().latest, null);


// A partial packet is not a valid 720-ray scan, and five unique clear scans
// are required after the invalid packet. Reset drops only the previous drive.
const monitor = new LidarBrake();
car.v = 0; car.steer = 0;
const clear = new Float32Array(720).fill(1);
assert.equal(monitor.update(car, new Float32Array(719).fill(1), 50), true);
for (let i = 0; i < 4; i++) assert.equal(monitor.update(car, clear, 50), true);
assert.equal(monitor.update(car, clear, 50), false);
assert.equal(monitor.update(car, new Float32Array(720).fill(NaN), 50), true);
monitor.reset();
assert.equal(monitor.update(car, clear, 50), false);

// Stationary clearance is measured from the actual bumper, not from the ego
// centre or a distant camera estimate. A new scan is needed to release AEB.
const standstill = new EgoDynamics();
standstill.reset(0, 0, 0);
for (const gear of ["D", "R"] as const) {
  standstill.gear = gear;
  const dir = gear === "D" ? 1 : -1;
  for (const [gap, expected] of [[.29, true], [.31, false], [2., false]] as const) {
    sensor.scan(0, 0, 0, [{x: dir * (standstill.L / 2 + gap + .3), z: 0, h: 0, hl: .3, hw: .3}]);
    assert.equal(new LidarBrake().update(standstill, sensor.cloud, sensor.range), expected, `${gear} gap ${gap}`);
  }
}
standstill.gear = "D";
const distinct = new LidarBrake();
sensor.scan(0, 0, 0, [{ x: standstill.L / 2 + .45, z: 0, h: 0, hl: .3, hw: .3 }]);
assert.equal(distinct.update(standstill, sensor.cloud, sensor.range, 0, 1), true);
for (let i = 0; i < 10; i++) assert.equal(distinct.update(standstill, clear, 50, 0, 2), true);
for (const stamp of [3, 4, 5]) assert.equal(distinct.update(standstill, clear, 50, 0, stamp), true);
assert.equal(distinct.update(standstill, clear, 50, 0, 6), false);

// Diagonal roundabout paths used to hit an invisible square island collider
// or the inner edge of a 60 cm invisible outer road boundary.
for (const j of junctions.filter(j => j.type === "roundabout")) {
  for (const radius of [13.1, 19.1]) {
    const vehicle = new EgoDynamics();
    vehicle.reset(j.x + radius / Math.SQRT2, j.z + radius / Math.SQRT2, -3 * Math.PI / 4);
    const steer = -Math.atan(2.64 / radius) / vehicle.maxSteer;
    vehicle.steer = steer * vehicle.maxSteer;
    for (let i = 0; i < 60; i++) {
      const cmd = { steer, throttleBrake: .15 };
      const guarded = vehicle.guardKerb(dt, cmd);
      sensor.scan(vehicle.x, vehicle.z, vehicle.h, []);
      assert.equal(new LidarBrake().update(vehicle, sensor.cloud, sensor.range, steer), false, "phantom island AEB");
      assert.equal(vehicle.step(dt, guarded, []), null, "phantom roundabout collision");
    }
    assert.ok(vehicle.v > .3, `roundabout blocked at radius ${radius}`);
  }
}


// A car pointed at the kerb can stop before reaching it, steer in place,
// and back out without the guard or the island collider trapping it.
for (const j of junctions.filter(j => j.type === "roundabout")) {
  const vehicle = new EgoDynamics(), radius = 18.0;
  vehicle.reset(j.x + radius / Math.SQRT2, j.z + radius / Math.SQRT2, -Math.PI / 4);
  let blocked = false;
  for (let i = 0; i < 180; i++) {
    const cmd = {steer: 0, throttleBrake: .7};
    const guarded = vehicle.guardKerb(dt, cmd);
    blocked ||= guarded !== cmd;
    assert.equal(vehicle.step(dt, guarded, []), null, "manual kerb safeguard missed");
  }
  assert.ok(blocked && Math.abs(vehicle.v) < .1);
  const before = vehicle.odometer;
  assert.ok(vehicle.shift("R"));
  for (let i = 0; i < 60; i++) {
    const cmd = vehicle.guardKerb(dt, {steer: 0, throttleBrake: .35});
    assert.equal(vehicle.step(dt, cmd, []), null, "manual reverse escape collided");
  }
  assert.ok(vehicle.odometer > before + .1, "manual reverse escape was blocked");
}
 
// Staged manual assistance: a distant confirmed object is a speed reduction,
// not AEB; a fast crossing motorcycle must be detected between camera frames.
for (const crossing of [false, true]) {
  const ego = new EgoDynamics(), assist = new LidarBrake();
  ego.reset(30, -5.25, 0); ego.v = 10;
  const obstacle = { x: ego.x + (crossing ? 14 : 24), z: ego.z + (crossing ? 8 : 0),
    h: crossing ? Math.PI / 2 : 0, hl: crossing ? 1 : 2, hw: crossing ? .35 : .9, id: 11 };
  let stamp = 0, scanPose = {x: ego.x, z: ego.z, h: ego.h};
  let slowed = false;
  for (let i = 0; i < (crossing ? 180 : 600); i++) {
    if (crossing) obstacle.z -= 6 * dt;
    if (!(i % 3)) {
      stamp = i * dt;
      scanPose = {x: ego.x, z: ego.z, h: ego.h};
      sensor.scan(ego.x, ego.z, ego.h, [obstacle]);
    }
    const aeb = assist.update(ego, sensor.cloud, sensor.range, 0, stamp, scanPose, i * dt - stamp);
    if (!aeb && assist.slowCap < 1) slowed = true;
    if (!crossing && i === 0) assert.equal(aeb, false, "distant static car triggered full emergency");
    assert.equal(ego.step(dt, {steer: 0, throttleBrake: aeb ? -1 : assist.slowCap}, [obstacle]), null, "manual staged collision " + crossing + " tick " + i);
  }
  assert.ok(slowed, "no graduated slowdown " + crossing);
}


// A junction motorcycle reacts to the actual player footprint, including a
// perpendicular crossing. Adjacent nonconflicting traffic must not stop it.
const npc = {x: 0, z: 0, v: 8, L: 2, W: .7};
const straight = (d: number) => ({x: d, z: 0, h: 0});
assert.ok(junctionEgoGap(npc, {x: 10, z: 1.7, h: Math.PI / 2, v: 0, L: 4.24, W: 1.78}, straight, 30) < 10);
assert.ok(junctionEgoGap(npc, {x: 10, z: 6, h: Math.PI / 2, v: 5, L: 4.24, W: 1.78}, straight, 30) < 12);
assert.equal(junctionEgoGap(npc, {x: 10, z: 4, h: 0, v: 0, L: 4.24, W: 1.78}, straight, 30), Infinity);
 
// Passing an oncoming vehicle one lane over must not produce a phantom
// lateral velocity or emergency brake from changing visible LiDAR surfaces.
{
  const ego = new EgoDynamics(), assist = new LidarBrake();
  ego.reset(30, -5.25, 0); ego.v = 8;
  const box = {x: ego.x + 25, z: ego.z + 3.5, h: Math.PI, hl: 2.3, hw: .95, id: 19};
  let stamp = 0, pose = {x: ego.x, z: ego.z, h: ego.h};
  for (let i = 0; i < 150; i++) {
    box.x -= 9 * dt;
    if (!(i % 3)) {
      stamp = i * dt; pose = {x: ego.x, z: ego.z, h: ego.h};
      sensor.scan(ego.x, ego.z, ego.h, [box]);
    }
    assert.equal(assist.update(ego, sensor.cloud, sensor.range, 0, stamp, pose, i * dt - stamp), false, `adjacent passing traffic triggered AEB tick ${i}, ego ${ego.x}, box ${box.x}, gap ${assist.gapM}`);
    assert.equal(ego.step(dt, {steer: 0, throttleBrake: .03}, [box]), null);
  }
}


// Manual stopping backstop sees full bodies even with missing LiDAR returns.
// Re-evaluate the actual steering command and moving traffic on each tick.
for (const side of [false, true]) {
  const ego = new EgoDynamics();
  ego.reset(30, -5.25, 0);
  ego.v = 30 / 3.6;
  const taxi = { x: ego.x + 11, z: ego.z + (side ? 3.5 : 0),
    h: Math.PI, v: 15 / 3.6, hl: 2.25, hw: .95, id: 21 };
  let braked = false;
  for (let i = 0; i < 100; i++) {
    // Simulated opposing traffic yields once it reaches the stopped player.
    if (!side && taxi.x - ego.x < 6) taxi.v = 0;
    taxi.x -= taxi.v * dt;
    const requested = { steer: 0, throttleBrake: .2 };
    braked ||= ego.stoppingConflict(dt, requested, [taxi]);
    const hit = ego.step(dt, braked ? { ...requested, throttleBrake: -1 } : requested, [taxi]);
    assert.equal(hit, null, "manual full-body stopping prediction missed the taxi");
  }
  assert.equal(braked, !side, "emergency brake must distinguish head-on and adjacent traffic");
}

// A taxi that clears the straight path can still intersect a turning front corner.
{
  const ego = new EgoDynamics();
  ego.reset(30, -5.25, 0);
  ego.v = 8;
  const taxi = { x: 36, z: -3, h: 0, hl: 2.1, hw: .9, id: 22 };
  assert.equal(ego.stoppingConflict(dt, { steer: 0, throttleBrake: .5 }, [taxi]), false);
  assert.equal(ego.stoppingConflict(dt, { steer: -1, throttleBrake: .5 }, [taxi]), true);
}

// At urban approach speed the early envelope sees the stopped truck while
// there is still room to use partial braking. A closer truck triggers AEB.
{
  const ego = new EgoDynamics();
  ego.reset(30, -5.25, 0);
  ego.v = 10;
  const pedal = { steer: 0, throttleBrake: .25 };
  const truck = { x: ego.x + 14, z: ego.z, h: 0, hl: 3.2, hw: 1.1, id: 23 };
  assert.equal(ego.stoppingConflict(dt, pedal, [truck]), false);
  assert.equal(ego.stoppingConflict(dt, pedal, [truck], .45), true);
  truck.x -= 4;
  assert.equal(ego.stoppingConflict(dt, pedal, [truck]), true);
  truck.z += 3.5;
  assert.equal(ego.stoppingConflict(dt, pedal, [truck], .45), false);
}

// Crossing bus at a busy junction. Exercise the same simulator brake
// backstop used for either driver command source, without camera replies.
{
  const ego = new EgoDynamics();
  ego.reset(30, -5.25, 0);
  ego.v = 11;
  const bus = { x: 44, z: 5, h: Math.PI / 2, v: 5.5, hl: 5.1, hw: 1.15, id: 24 };
  let slowed = false;
  for (let i = 0; i < 330; i++) {
    bus.z -= bus.v * dt;
    const pedal = { steer: 0, throttleBrake: .25 };
    const emergency = ego.stoppingConflict(dt, pedal, [bus]);
    const approachBrake = !emergency && Math.abs(ego.v) > 2 && ego.stoppingConflict(dt, pedal, [bus], .45);
    slowed ||= emergency || approachBrake;
    const command = emergency ? -1 : approachBrake ? -.35 : pedal.throttleBrake;
    assert.equal(ego.step(dt, { ...pedal, throttleBrake: command }, [bus]), null);
  }
  assert.ok(slowed, "crossing bus did not trigger the braking forecast");
  assert.ok(ego.x > bus.x, "did not proceed when the bus cleared");
}

// Reported closing-speed combination, staged with a visible 33 m bumper gap.
// Brake effort must rise with the closure rate even with the pedal held.
{
  const ego = new EgoDynamics();
  ego.reset(30, -5.25, 0);
  ego.v = 77.7 / 3.6;
  const lead = { x: ego.x + 37.4, z: ego.z, h: 0, hl: 2.2, hw: .9, v: 27 / 3.6, id: 25 };
  let strongBrake = false;
  for (let i = 0; i < 200; i++) {
    lead.x += lead.v * dt;
    const requested = { steer: 0, throttleBrake: 1 };
    const applied = Math.min(requested.throttleBrake, ego.trafficBrake(dt, requested, [lead]));
    strongBrake ||= applied <= -.65;
    assert.equal(ego.step(dt, { ...requested, throttleBrake: applied }, [lead]), null, `rear-end hit at tick ${i}`);
  }
  assert.ok(strongBrake && ego.v < 77.7 / 3.6);
}

// Exercise the player car itself rather than a separate mock suspension.
// Under equal speed and pedal inputs, wet asphalt lengthens the stop.
{
  const stop = (wetness: number) => {
    const ego = new EgoDynamics();
    ego.reset(30, -5.25, 0);
    ego.v = 20;
    ego.wetness = wetness;
    for (let i = 0; i < 300 && ego.v > 0; i++) {
      assert.equal(ego.step(dt, { steer: 0, throttleBrake: -1 }, []), null);
    }
    assert.equal(ego.v, 0);
    assert.equal(ego.step(dt, { steer: 0, throttleBrake: -1 }, []), null);
    assert.equal(ego.v, 0, "braking at a stop must not creep");
    return ego.x - 30;
  };
  const dry = stop(0), rain = stop(1);
  assert.ok(dry > 19 && dry < 25, `unexpected dry stopping distance: ${dry}`);
  assert.ok(rain > dry * 1.3 && rain < dry * 1.5, `dry ${dry}, wet ${rain}`);
  console.log(`Player 72–0 km/h: dry ${dry.toFixed(1)} m, wet ${rain.toFixed(1)} m`);

  const coast = new EgoDynamics(), braking = new EgoDynamics();
  coast.reset(30, -5.25, 0); braking.reset(30, -5.25, 0);
  coast.v = braking.v = 18;
  for (let i = 0; i < 16; i++) {
    assert.equal(coast.step(dt, { steer: .45, throttleBrake: 0 }, []), null);
    assert.equal(braking.step(dt, { steer: .45, throttleBrake: -1 }, []), null);
  }
  assert.ok(braking.latAcc < coast.latAcc && braking.v < coast.v, "braking and cornering must share grip");
}
