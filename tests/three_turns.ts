import { createInterface } from "node:readline";
import { buildNetwork, mapJson } from "../web/src/three/city/network";
import { EgoDynamics } from "../web/src/three/dynamics";
import { Gearbox, gearbox } from "../web/src/three/gearbox";

buildNetwork();
console.log(JSON.stringify(mapJson()));
const ego = new EgoDynamics();
const dt = 1 / 60;
createInterface({ input: process.stdin }).on("line", line => {
  const [start, steer, throttleBrake] = JSON.parse(line);
  if (start) {
    ego.reset(start[0], -start[1], start[2]);
    ego.v = start[3];
    Object.assign(gearbox, new Gearbox());
  }
  let braked = false, hit = null;
  for (let i = 0; i < 3; i++) {
    const desired = { steer, throttleBrake };
    const cmd = ego.guardKerb(dt, desired);
    braked ||= cmd !== desired;
    gearbox.step(dt, ego.v, Math.max(0, cmd.throttleBrake), Math.max(0, -cmd.throttleBrake), ego.gear, true);
    hit = ego.step(dt, cmd, []);
    if (hit) break;
  }
  console.log(JSON.stringify([ego.x, -ego.z, ego.h, ego.v, ego.steer, ego.acc, ego.gear, hit, braked]));
});
