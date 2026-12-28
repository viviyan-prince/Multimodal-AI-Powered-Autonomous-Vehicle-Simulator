# Reusable Face-Scan Animation & Offline Voice Greeting Kit

Standalone copy-paste files extracted from the autonomous vehicle simulator. None of these files import anything from `avsim` or `zustand`.

## Files
- `voice_bot.py` — Offline `pyttsx3` voice greeting with:
  - `warm_up()` to pre-initialize SAPI5 while your face model loads (instant greeting on unlock)
  - `greet_driver()` to speak once per program run in a background daemon thread
  - Fresh `pyttsx3` engine per utterance (avoids the Windows `pyttsx3==2.99` SAPI5 bug where the 2nd sentence is skipped)
  - Prints and speaks `"Welcome to autonomous vehicle."`, waits `3.0` s, then prints and speaks `"What is your destination?"`
- `requirements.txt` — Python dependency (`pyttsx3==2.99`)
- `FaceScanOverlay.tsx` + `face_scan.css` — Drop-in React face-scanning overlay & tracked face-box animation (`idle` cyan, `good` green, `warn` amber, `bad` red, plus `prefers-reduced-motion` support)

## 1. Use `voice_bot.py` in another Python project
Copy `voice_bot.py` into your project root and install:
```bash
pip install -r requirements.txt
```
Test it standalone:
```bash
python voice_bot.py
```
Wire it into your face-authentication code with just 2 calls:
```python
from voice_bot import greet_driver, warm_up

# Optional: call when the camera / auth screen opens (runs on a background thread)
warm_up()

# Call ONLY when face authentication succeeds
if face_authenticated:
    greet_driver()
```
To customize the spoken lines or pause duration, edit `WELCOME_TEXT`, `DESTINATION_TEXT`, and `PAUSE_SECONDS` at the top of `voice_bot.py`.

## 2. Use the face-scanning animation in another React project
Copy `FaceScanOverlay.tsx` and `face_scan.css` into your React components folder, then render inside a `position: relative; overflow: hidden;` camera wrapper:
```tsx
import { FaceBoxScan, FaceScanOverlay } from "./FaceScanOverlay";

<div style={{ position: "relative", overflow: "hidden", aspectRatio: "4 / 3" }}>
  <video ref={videoRef} muted playsInline style={{ width: "100%", height: "100%" }} />
  {faceBox && <FaceBoxScan box={faceBox} tone={tone} />}
  <FaceScanOverlay active={isAuthenticating} hasFace={!!faceBox} tone={tone} />
</div>
```
- `tone`: `"idle"` (cyan), `"good"` (green), `"warn"` (amber), `"bad"` (red)
- `box`: normalized `[x1, y1, x2, y2]` coordinates in `0..1`
- If your `<video>` is mirrored (`transform: scaleX(-1)`), put `<FaceBoxScan />` inside the mirrored wrapper and `<FaceScanOverlay />` outside it so the badge text stays un-mirrored.
