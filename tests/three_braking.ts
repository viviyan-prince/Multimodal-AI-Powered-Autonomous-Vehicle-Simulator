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
  reply(seq: number) { this.onmessage({ data: JSON.stringify({ type: "ai", seq }) }); }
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
socket.reply(1);
assert.ok(link.age() >= 600);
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
    const aeb = assist.update(ego, sensor.cloud, sensor.range, 0, stamp, scanPose);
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
    assert.equal(assist.update(ego, sensor.cloud, sensor.range, 0, stamp, pose), false, `adjacent passing traffic triggered AEB tick ${i}, ego ${ego.x}, box ${box.x}, gap ${assist.gapM}`);
    assert.equal(ego.step(dt, {steer: 0, throttleBrake: .03}, [box]), null);
  }
}

