import assert from "node:assert/strict";
import { allLanes, buildNetwork, inIntersection, junctions, laneHeading, lanePoint } from "../web/src/three/city/network";
import { nav, useNav } from "../web/src/three/nav/nav";
import { locateOnGraph } from "../web/src/three/nav/route";

buildNetwork();
const lane = allLanes.find(l => l.id === "EW0+1")!;
const s = 40;
const start = lanePoint(lane, s);
const aligned = { x: start.x, z: start.y, h: laneHeading(lane, s), v: 0 };
assert.ok(locateOnGraph(aligned.x, aligned.z, aligned.h, true));
assert.equal(inIntersection(aligned.x, aligned.z), false);
const goal = lanePoint(lane, s + 150);
const junction = junctions.find(j => j.kind !== "corner" && j.type !== "roundabout")!;
const inside = { x: junction.x, z: junction.z, h: Math.PI / 4, v: 0 };

assert.equal(nav.setDestination(goal.x, goal.y, "Test destination", inside), null);
assert.equal(useNav.getState().phase, "pending");
assert.equal(useNav.getState().dest?.name, "Test destination");
assert.equal(nav.packetRoute(), null);
nav.tick(aligned, .05, 1, true, true);
assert.equal(nav.packetRoute(), null, "must wait until recovery completes");
nav.tick(inside, .05, 2, true, false);
assert.equal(nav.packetRoute(), null, "must wait until the car clears the junction");
nav.tick(aligned, .05, 3, true, false);
assert.equal(useNav.getState().phase, "active");
assert.equal(nav.packetRoute()?.legs[0].seg, lane.seg);
const activeId = nav.packetRoute()?.id;
for (let i = 0; i < 40; i++) nav.tick(inside, .1, 3 + i * .1, true, true);
assert.equal(nav.packetRoute()?.id, activeId, "lane recovery must not trigger an off-route recalculation");


assert.equal(nav.setDestination(goal.x, goal.y, "Replacement", aligned, true), null);
assert.equal(useNav.getState().phase, "pending");
assert.equal(nav.packetRoute(), null, "stale route leaked while recovering");
nav.cancel();
nav.tick(aligned, .05, 4, true, false);
assert.equal(useNav.getState().phase, "idle");
assert.equal(nav.packetRoute(), null, "cancelled destination was revived");

assert.equal(nav.setDestination(goal.x, goal.y, "Manual destination", inside), null);
nav.tick(aligned, .05, 5, false);
assert.equal(useNav.getState().phase, "active", "a manual driver can finish lining up");
console.log("Navigation route handoff checks passed");
