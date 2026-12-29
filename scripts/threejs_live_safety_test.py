"""Live Chromium regression against an already running local simulator."""
import argparse
import json
from pathlib import Path
from playwright.sync_api import sync_playwright


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--channel", default="chrome")
    ap.add_argument("--offline", action="store_true", help="test manual emergency braking with no AI link")
    args = ap.parse_args()
    results = []
    output = Path("recordings/eval/live_safety_checks_offline.json" if args.offline else "recordings/eval/live_safety_checks.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as p:
        browser = p.chromium.launch(channel=args.channel, headless=True, args=["--use-angle=d3d11", "--ignore-gpu-blocklist"])
        page = browser.new_page(viewport={"width": 960, "height": 540})
        page.on("pageerror", lambda e: print("PAGE ERROR", e, flush=True))
        base = "http://127.0.0.1:" + str(args.port)
        page.goto(base + "/three.html?input=0&q=low" + ("&ai=0" if args.offline else ""), timeout=90000)
        page.wait_for_function("window.__avsim" if args.offline else "window.__avsim && window.__avsim.ai().state === 'ready'", timeout=120000)
        # The test server must use the project's supported isolated auth-off
        # mode. Do not change or bypass a real driver's configured authentication.
        page.wait_for_function("window.__avsim.status().ignition", timeout=15000)
        def status():
            return page.evaluate("window.__avsim.status()")
        def command(name, **kwargs):
            return page.evaluate("([n,a]) => window.__avsim.command(n,a)", [name, kwargs])
        def wait(expr, timeout=60000):
            try:
                page.wait_for_function(expr, timeout=timeout)
            except Exception:
                print("TIMEOUT", status(), page.evaluate("window.__avsim.stats()"), flush=True)
                raise
        def record(name):
            results.append({"name":name, "status":status()})
            output.write_text(json.dumps(results, indent=2), encoding="utf-8")
            print(name, status(), flush=True)

        page.evaluate("window.__avsim.scenario('straight', false); window.__avsim.time(12)")
        page.evaluate("window.__avsim.keys.KeyW = true")
        wait("window.__avsim.status().speed_kmh > 15")
        assert command("stop", mode="emergency")["ok"]
        wait("window.__avsim.status().speed_kmh < .3")
        page.wait_for_timeout(1000)
        assert status()["speed_kmh"] < .3 and status()["emergency_brake"]
        record("emergency_hold_with_pedal")
        page.evaluate("window.__avsim.keys.KeyW = false")
        page.wait_for_timeout(600)
        page.evaluate("window.__avsim.keys.KeyW = true")
        wait("!window.__avsim.status().emergency_brake && window.__avsim.status().speed_kmh > 5")
        page.evaluate("window.__avsim.keys.KeyW = false")
        record("manual_fresh_pedal_release")
        if not args.offline:
            page.evaluate("window.__avsim.scenario('straight', false)")
            # Wait for a fresh perception frame; do not lower the production
            # threshold to make an overloaded browser test pass.
            wait("window.__avsim.ai().autopilot || window.__avsim.engage() === null", 60000)
            wait("window.__avsim.ai().autopilot && window.__avsim.status().speed_kmh > 12", 60000)
            page.evaluate("window.__avsim.aiPause(true)")
            wait("window.__avsim.status().speed_kmh < .3", 30000)
            record("autopilot_stale_stop")
            page.evaluate("window.__avsim.aiPause(false)")
            wait("window.__avsim.status().speed_kmh > 5", 30000)
            record("autopilot_recovers_fresh_data")
        browser.close()
    output = Path("recordings/eval/live_safety_checks_offline.json" if args.offline else "recordings/eval/live_safety_checks.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()

