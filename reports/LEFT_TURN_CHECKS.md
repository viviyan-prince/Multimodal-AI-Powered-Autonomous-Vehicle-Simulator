# Local left-turn verification, 29 December 2026

The Marina Junction left turn previously passed within about 0.69 m of the inside corner. The simulated car is 1.78 m wide. A new tangent arc, tapered entry and exit offsets, and shorter steering lookahead provide space for the body. The browser predicts a full stop before applying each autopilot command. It retains the original kerb collision rules. The roundabout path now accepts short positive sweeps without adding a full lap.

## Results

- All 216 mapped left turns exited in the intended lane without kerb impact. The test runs the Python controller with the actual Three.js dynamics and static road boundary in Node, without other road users. The controller updates every 100 ms with 50 ms command delay.
- All 24 additional Marina Junction runs passed. Each approach used six combinations of starting speed, delay, and lane offset. The minimum sampled clearance was 0.65 m. This estimate samples the body at 50 ms intervals.
- All 32 additional roundabout runs passed across eight first exits. The stationary re-engagement test also passed.
- The web production build passed. The Python test selection passed 208 tests and excluded 27 simulator or legacy tests.

## Limits

The separate 220-route headless traffic suite used synthetic detections and Python physics. It excludes the browser kerb guard. Of 220 routes, 179 completed. The suite recorded 31 pedestrian and 4 car contacts. In 25 contacts the ego speed was below 0.25 m/s. Missed automatic emergency braking episodes rose from 9 to 10 versus the previous local run, while false activations fell from 76 to 68. The revised roundabout map can change the routes selected for a given seed. These runs do not establish universal reliability.

See PROJECT_CONTEXT.md for the reproduction commands.
