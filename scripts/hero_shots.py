"""Capture fixed-viewpoint screenshots of the 150 m Hero Street (Marina Avenue, x=-205..-55)
at 1920x1080 High quality: driver view, chase view, street detail (day & night), dusk & AI frame check,
FPS / frame time / draw calls / triangles / JS heap, GPU VRAM (nvidia-smi), and WebGL renderer string.

Hides the 'Car locked' modal DOM element ONLY inside the screenshot browser session (zero app logic change).

Usage:
  .venv\\Scripts\\python scripts\\hero_shots.py --out reports/visual/hero_round1
"""
from __future__ import annotations

import base64
import json
import subprocess
import sys
import time
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parent.parent


def arg(name: str, default: str) -> str:
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def gpu_mem() -> dict:
    try:
        out = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=name,memory.used,memory.total", "--format=csv,noheader,nounits"],
            text=True,
        ).strip()
        parts = [p.strip() for p in out.split(",")]
        return {"gpu": parts[0], "vram_used_mb": int(parts[1]), "vram_total_mb": int(parts[2])}
    except Exception as exc:
        return {"error": str(exc)}


def wait_settled(pg, secs: float = 1.8):
    time.sleep(secs)
    pg.evaluate("() => new Promise(r => requestAnimationFrame(() => requestAnimationFrame(() => r())))")


def hide_lock_overlay(pg):
    pg.evaluate("""() => {
      document.querySelectorAll('div, section, aside').forEach(el => {
        if (el.textContent && el.textContent.includes('Car locked') && el.getBoundingClientRect().width > 200 && el.getBoundingClientRect().width < 900) {
          el.style.display = 'none';
        }
      });
      const st = document.createElement('style');
      st.textContent = '#lock-overlay, .face-lock-overlay, [class*="lock"] { display: none !important; }';
      document.head.appendChild(st);
    }""")


def capture(out: Path, quality: str = "high", port: int = 5182):
    out.mkdir(parents=True, exist_ok=True)
    srv = subprocess.Popen(
        f"npx vite preview --port {port} --strictPort --host 127.0.0.1",
        cwd=ROOT / "web",
        shell=True,
    )
    errs: list[str] = []
    warns: list[str] = []
    res: dict = {"quality": quality, "viewport": "1920x1080"}
    try:
        time.sleep(4)
        with sync_playwright() as p:
            browser = p.chromium.launch(
                channel="msedge",
                headless=False,
                args=["--ignore-gpu-blocklist"],
            )
            pg = browser.new_page(viewport={"width": 1920, "height": 1080})
            pg.on("console", lambda m: (errs.append(m.text) if m.type == "error" else warns.append(m.text) if m.type == "warning" else None))
            pg.on("pageerror", lambda e: errs.append(str(e)))
            url = f"http://127.0.0.1:{port}/three.html?q={quality}&ai=0&input=0&time=10.5"
            pg.goto(url, wait_until="domcontentloaded", timeout=60000)
            pg.wait_for_function("window.__avsim !== undefined", timeout=90000)
            pg.bring_to_front()
            wait_settled(pg, 4.5)
            hide_lock_overlay(pg)

            res["webgl"] = pg.evaluate("""() => {
              const c = document.querySelector('canvas');
              const gl = c ? (c.getContext('webgl2') || c.getContext('webgl')) : null;
              if (!gl) return { error: 'no webgl context' };
              const ext = gl.getExtension('WEBGL_debug_renderer_info');
              return {
                renderer: ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER),
                vendor: ext ? gl.getParameter(ext.UNMASKED_VENDOR_WEBGL) : gl.getParameter(gl.VENDOR),
                version: gl.getParameter(gl.VERSION),
              };
            }""")

            shots = [
                ("day", 10.5),
                ("dusk", 17.85),
                ("night", 22.0),
            ]
            for label, hr in shots:
                pg.evaluate(f"window.__avsim.time({hr})")
                pg.evaluate("window.__avsim.teleport('EW0+1', 42)")
                pg.evaluate("window.__avsim.setView('interior')")
                pg.evaluate("window.__avsim.freeView(null)")
                pg.evaluate(f"window.__avsim.command('headlights', {{ on: {'true' if label == 'night' else 'false'} }})")
                wait_settled(pg, 2.2)
                pg.screenshot(path=str(out / f"{label}_driver.png"))

                pg.evaluate("window.__avsim.setView('exterior')")
                wait_settled(pg, 1.5)
                pg.screenshot(path=str(out / f"{label}_chase.png"))

                st = pg.evaluate("window.__avsim.stats()")
                res[f"stats_{label}"] = st
                res[f"gpu_{label}"] = gpu_mem()

                if label in ("day", "night"):
                    pg.evaluate("window.__avsim.freeView([-185, 2.2, -3.2], [-145, 3.0, -13.5])")
                    wait_settled(pg, 1.2)
                    pg.screenshot(path=str(out / f"{label}_street_detail.png"))

                    pg.evaluate("window.__avsim.freeView([-172, 1.55, 1.8], [-152, 4.2, -12.5])")
                    wait_settled(pg, 1.0)
                    pg.screenshot(path=str(out / f"{label}_facade.png"))
                    pg.evaluate("window.__avsim.freeView(null)")

                # AI camera parity frame (restores position cleanly; captureFrame wrapped in finally)
                try:
                    ai_r = pg.evaluate("window.__avsim.captureFrame(7)")
                    (out / f"{label}_ai.jpg").write_bytes(base64.b64decode(ai_r["jpeg"]))
                except Exception as exc:
                    res[f"ai_err_{label}"] = str(exc)

            # Dynamic rain + wet puddle reflections + windshield wipers + cinematic mode shots
            pg.evaluate("window.__avsim.time(17.4)")
            pg.evaluate("window.__avsim.weather('rain', true)")
            pg.evaluate("window.__avsim.teleport('EW0+1', 42)")
            pg.evaluate("window.__avsim.command('headlights', { on: true })")
            pg.evaluate("window.__avsim.setView('interior')")
            pg.evaluate("window.__avsim.freeView(null)")
            wait_settled(pg, 2.0)
            pg.screenshot(path=str(out / "rain_driver.png"))

            pg.evaluate("window.__avsim.setView('exterior')")
            pg.evaluate("window.__avsim.cinematic(true)")
            wait_settled(pg, 1.5)
            pg.screenshot(path=str(out / "rain_chase_cinematic.png"))
            pg.evaluate("window.__avsim.cinematic(false)")
            try:
                ai_rain = pg.evaluate("window.__avsim.captureFrame(7)")
                (out / "rain_ai.jpg").write_bytes(base64.b64decode(ai_rain["jpeg"]))
            except Exception as exc:
                res["ai_err_rain"] = str(exc)

            pg.evaluate("window.__avsim.weather('clear', true)")
            pg.evaluate("window.__avsim.time(10.5)")
            pg.evaluate("window.__avsim.teleport('EW0+1', 42)")
            pg.evaluate("window.__avsim.setView('exterior')")
            pg.evaluate("window.__avsim.cinematic(true)")
            wait_settled(pg, 1.4)
            pg.screenshot(path=str(out / "day_chase_cinematic.png"))
            pg.evaluate("window.__avsim.cinematic(false)")

            # Reset to clean day driver view for unpaused steady FPS probe (3 samples)
            pg.evaluate("window.__avsim.resetTraffic()")
            pg.evaluate("window.__avsim.time(10.5)")
            pg.evaluate("window.__avsim.weather('clear', true)")
            pg.evaluate("window.__avsim.teleport('EW0+1', 42)")
            pg.evaluate("window.__avsim.setView('interior')")
            pg.evaluate("window.__avsim.freeView(null)")
            fps_samples = []
            for _ in range(3):
                wait_settled(pg, 1.5)
                fps_samples.append(pg.evaluate("window.__avsim.stats()"))
            res["fps_samples_day_driver"] = fps_samples
            res["gpu_final"] = gpu_mem()
            browser.close()
    finally:
        subprocess.run(f"taskkill /PID {srv.pid} /T /F", shell=True, capture_output=True)

    res["console_errors"] = errs
    res["console_warnings_count"] = len(warns)
    res["console_warnings_sample"] = warns[:15]
    (out / "metrics.json").write_text(json.dumps(res, indent=2))
    print(json.dumps({
        "out": str(out),
        "webgl": res.get("webgl"),
        "fps_day_driver": [round(s["fps"], 1) for s in res.get("fps_samples_day_driver", [])],
        "drawCalls": res.get("stats_day", {}).get("drawCalls"),
        "triangles": res.get("stats_day", {}).get("triangles"),
        "gpu_final": res.get("gpu_final"),
        "errors": len(errs),
        "warns": len(warns),
        "ai_errs": {k: v for k, v in res.items() if k.startswith("ai_err_")},
    }, indent=2))


if __name__ == "__main__":
    capture(ROOT / arg("--out", "reports/visual/hero_round1"), arg("--q", "high"), int(arg("--port", "5182")))
