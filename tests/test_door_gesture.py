"""Door gesture model (door-command.pe) integration tests."""
from __future__ import annotations

import json
import re
from pathlib import Path

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from avsim.petaledge import api, config
from avsim.petaledge.auth import SAFE_COMMANDS
from avsim.server.threejs_bridge import VEHICLE_COMMANDS
from petaledge_runtime.packages import read_package

ROOT = Path(__file__).resolve().parents[1]
CFG = config.load()
DOOR_PKG = Path(CFG["models"]["door"])
have_door = pytest.mark.skipif(not DOOR_PKG.exists(), reason="door-command.pe not on this machine")


def _page_actions() -> set[str]:
    src = (ROOT / "web/src/petaledge/controller.ts").read_text("utf-8")
    return set(re.findall(r'"(\w+)"', re.search(r"export const ACTIONS = \[(.*?)\] as const", src, re.S).group(1)))


def test_door_command_registered_and_locked():
    assert "door" in VEHICLE_COMMANDS
    assert "door" not in SAFE_COMMANDS


@have_door
def test_door_model_labels_mapped_to_known_actions():
    pkg = read_package(DOOR_PKG)
    mapping = CFG["mappings"]["door"]
    assert set(mapping) == set(pkg.labels)
    assert mapping == {"Open": "door_open", "Close": "door_close"}
    assert set(mapping.values()) <= _page_actions()


@have_door
def test_door_gesture_refused_while_locked_and_matches_golden_cases(monkeypatch):
    monkeypatch.setattr(api.PE.auth, "mode", "enforce")
    monkeypatch.setattr(api.PE.auth, "authorized", ["somebody"])
    real_ensure = api.PE.ensure

    async def ensure(kind="face"):
        return True if kind == "face" else await real_ensure(kind)

    monkeypatch.setattr(api.PE, "ensure", ensure)
    app = FastAPI()
    app.include_router(api.router)

    golden = read_package(DOOR_PKG).manifest["landmark_contract"]["golden_cases"]

    def recv(ws, kind):
        while True:
            m = json.loads(ws.receive_text())
            if m["type"] == kind:
                return m

    with TestClient(app) as client:
        with client.websocket_connect("/ws/petaledge") as ws:
            ws.send_text(json.dumps({"type": "hello", "page": "door-test-page"}))
            while recv(ws, "state")["runtime"]["models"]["door"]["state"] != "ready":
                pass

            ws.send_text(json.dumps({"type": "door", "id": 1, "window": golden[0]["window"]}))
            assert recv(ws, "door") == {"type": "door", "id": 1, "error": "locked"}

            api.PE.auth.driver = "somebody"
            for i, g in enumerate(golden):
                ws.send_text(json.dumps({"type": "door", "id": 10 + i, "window": g["window"]}))
                r = recv(ws, "door")
                want = max(g["scores"], key=g["scores"].get)
                assert r["id"] == 10 + i
                assert r["predicted_label"] == want
                assert abs(r["scores"][want] - g["scores"][want]) <= 1e-4
    api.PE.auth.lock("Vehicle locked")
    api.shutdown()
