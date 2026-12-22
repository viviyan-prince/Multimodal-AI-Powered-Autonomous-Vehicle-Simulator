---
name: face-authenticated-ignition
description: Configure and verify the existing AV Simulator face-authenticated ignition flow, including the private PetalEdge face export and owner allowlist. Use for face unlock, driver identity, authentication, or ignition-gating tasks. Do not use for real-vehicle deployment.
---

# Face-authenticated ignition for AV Simulator

## Objective

In the Three.js simulator, ignition may turn on only after the configured owner identity is authenticated by the existing PetalEdge face-recognition pipeline. An unknown face, a different enrolled identity, a missing model, camera failure, server failure, or inference error must leave the simulator locked with ignition off.

This is a **virtual simulator feature only**. Never present it as a validated real-vehicle immobilizer or security system.

## Mandatory project constraints

1. Read `PROJECT_CONTEXT.md` first. Work only on branch `av-simulator-final`.
2. Develop against the Three.js simulator at `/three.html`; do not modify the legacy MetaDrive view.
3. Preserve the existing architecture, command interface, sensor contracts, planners, safety supervision, model files, model weights, recognition thresholds, and 3-of-5 matching rule.
4. Do not refactor, optimise, rename, clean up, upgrade dependencies, or add unrelated features.
5. Inspect current source and `git status` before editing. Preserve all pre-existing user changes. Never reset, clean, overwrite, or discard unrelated work.
6. Make the smallest targeted change. Explain every changed file and its reason. Run the focused tests and report actual results; never claim a test passed unless it was run.

## Verified existing face-authentication design

- `avsim/petaledge/auth.py`: driver allowlist, identity confidence checks, and 3 matching frames in a 5-frame rolling window. It also defines commands permitted while locked.
- `avsim/petaledge/config.py`: merges shared configuration with the machine-only `config/petaledge.local.json`.
- `avsim/petaledge/api.py`: receives webcam frames, loads the private face model, updates authentication state, and rejects protected commands while locked.
- `avsim/server/app.py`: applies the server-side command refusal.
- `web/src/petaledge/main.ts`: initializes the vehicle with ignition off and selects Park; it turns ignition on after the server reports a successful face authentication.
- `web/src/petaledge/ui.tsx`: displays lock state and can select identity labels already present in the face package.
- `petaledge_runtime/face.py`: runs the Buffalo-L detector and recognizer from the exported package. It does not enroll a new person.
- The package path is `models/petaledge/face.pxe`. That file is intentionally excluded from Git.

Do not duplicate this system with a second webcam pipeline, browser-only check, or new command route. Do not bypass the existing server-side checks.

## Owner identity setup

1. Inspect only the expected project-local file `models/petaledge/face.pxe` first. Do not search the entire machine for biometric files.
2. If the file is absent, stop and tell the user that a private PetalEdge Buffalo-L face export is required. The user must perform enrollment/export using PetalEdge's supported process and place the export at the documented path. Do not synthesize embeddings, train/retrain a model, generate a fake package, or disable authentication just to make the simulator launch.
3. Validate an available package with the existing PetalEdge runtime verifier:
   `\.venv-petaledge\Scripts\python.exe -m petaledge_runtime --verify models\petaledge\face.pxe`
4. Read the labels exposed by the package/runtime. These are existing enrolled identities, not newly enrolled webcam images. If there is exactly one label, show that exact label to the user for confirmation before authorizing it. If there are multiple labels, show the available labels without exposing face images or embeddings and ask the user to identify their own exact label. Never guess a label from the person's name or account.
5. Save exactly the confirmed owner label in `config/petaledge.local.json` under `auth.authorized`, preserving any other local configuration keys. Prefer the existing `config.save_authorized()` helper rather than rewriting the local file manually.
6. Do not add additional authorized identities. Do not commit, upload, print, copy into reports, or otherwise expose `face.pxe`, raw face photos, embeddings, identity lists, or `config/petaledge.local.json`.
7. If the model is missing, corrupt, unreadable, or reports an error, leave authentication in `enforce` mode. The correct result is a locked simulator and a clear diagnostic—not a fallback to normal unlocked startup.

## Verification requirements

Run the focused authentication tests:

```powershell
.\.venv\Scripts\python.exe -m pytest tests/test_petaledge_auth.py
```

Then verify these scenarios using the existing test and simulator paths:

- Fresh page load: ignition off, gear P, lock screen visible.
- Confirmed owner face: authentication succeeds only after the existing 3-of-5 evidence rule; ignition turns on through the existing command interface.
- No face, unknown face, low-confidence match, or another enrolled identity: remains locked and ignition stays off.
- Missing/unreadable face package or face-runtime failure: remains locked; no automatic mode-off fallback.
- Protected HTTP and browser commands are refused while locked; safe stop/view commands continue to work.
- Reload/new page: starts locked again and requires face authentication.
- Gesture and voice inputs cannot drive or engage autopilot before authentication.

Run only the relevant tests/build checks. Do not run the full report-generating suite unless necessary, because it rewrites files under `reports/`.

## Completion report

Report:
- whether the private face package was present and passed verification (do not reveal its contents);
- the confirmed owner label was configured locally (do not commit or print the label);
- the exact source files changed;
- test commands and actual pass/fail results;
- any remaining blocker.

Do not claim face enrollment is complete unless the user supplied a valid PetalEdge face export that contains their confirmed identity.
