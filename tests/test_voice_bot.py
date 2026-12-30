"""Unit and WebSocket integration tests for face_voice_kit.voice_bot."""
from __future__ import annotations

import concurrent.futures
import json
import sys
import threading
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from avsim.petaledge import api
from avsim.petaledge.auth import DriverAuth
from face_voice_kit import voice_bot

DESTINATIONS = [
    "Central Railway Station",
    "City Hospital",
    "Municipal Corporation",
    "Marina Tower",
    "Temple Square",
    "Old Bazaar Market",
    "Silicon Gardens Tech Park",
    "Infinity IT Campus",
    "Eastgate Logistics Hub",
    "Container Yard",
    "Banyan Lake",
    "Hillside Residency",
    "Riverside Apartments",
    "Green Meadows Club",
    "Lotus Market",
    "Sunrise School",
    "Expressway Junction",
    "Banyan Park",
    "Marina Central",
    "Station Square",
    "Old Bazaar",
    "Civic Quarter",
    "Silicon Gardens",
    "Eastgate Industrial Estate",
    "Riverside Residency",
    "Green Meadows",
    "Sunrise Layout",
]


def _reset_state(monkeypatch):
    monkeypatch.setattr(voice_bot, "_greeted", False)
    monkeypatch.setattr(voice_bot, "_last_autopilot", None)


def _face(label="ann", sim=0.7, margin=0.4, eye=60):
    return {"label": label, "best": label or "ann", "similarity": sim, "margin": margin,
            "eye_px": eye, "det": 0.9, "box": [0.2, 0.2, 0.6, 0.6]}


def test_greet_driver_runs_once_in_background_thread(monkeypatch):
    _reset_state(monkeypatch)
    calls = []

    def fake_worker(driver_name=None, destinations=None, on_destination=None, on_busy=None):
        calls.append(driver_name)

    monkeypatch.setattr(voice_bot, "_worker", fake_worker)
    assert voice_bot.greet_driver("Viviyan Prince") is True
    assert voice_bot.greet_driver("Other Driver") is False
    assert voice_bot.greet_driver() is False

    for t in threading.enumerate():
        if t.name == "voice-greeting":
            t.join(timeout=2.0)
    assert calls == ["Viviyan Prince"]


def test_match_destination_handles_fillers_and_small_stt_mistakes():
    assert voice_bot.match_destination("City Hospital", DESTINATIONS) == "City Hospital"
    assert voice_bot.match_destination("take me to the central railway station", DESTINATIONS) == "Central Railway Station"
    assert voice_bot.match_destination("go to sity hospital", DESTINATIONS) == "City Hospital"
    assert voice_bot.match_destination("sentral railway station", DESTINATIONS) == "Central Railway Station"
    assert voice_bot.match_destination("lotas market", DESTINATIONS) == "Lotus Market"
    assert voice_bot.match_destination("banian lake", DESTINATIONS) == "Banyan Lake"
    assert voice_bot.match_destination("marina tower", DESTINATIONS) == "Marina Tower"
    assert voice_bot.match_destination("please drive to sunrise school", DESTINATIONS) == "Sunrise School"
    assert voice_bot.match_destination("airport", DESTINATIONS) is None
    assert voice_bot.match_destination("pizza hut", DESTINATIONS) is None
    assert voice_bot.match_destination("   ", DESTINATIONS) is None


def test_destination_dialog_matches_and_never_listens_while_speaking(monkeypatch):
    events = []

    def fake_enqueue(text, wait=False, use_edge=True):
        events.append(("speak", text, wait))

    def fake_listen():
        events.append(("listen",))
        return "ok", "go to sity hospital"

    chosen = []
    monkeypatch.setattr(voice_bot, "_enqueue_speech", fake_enqueue)
    monkeypatch.setattr(voice_bot, "_listen_once", fake_listen)
    monkeypatch.setattr(voice_bot, "_ensure_speaker", lambda: None)

    # Intercept direct queue.put for "Going to ..."
    fake_q = MagicMock()
    def fake_put(item):
        text, _use_edge, done = item
        events.append(("speak_async", text))
        if done is not None:
            done.set()
    fake_q.put.side_effect = fake_put
    monkeypatch.setattr(voice_bot, "_speech_q", fake_q)

    voice_bot._destination_dialog(DESTINATIONS, lambda d: (events.append(("dest", d)), chosen.append(d)))

    assert chosen == ["City Hospital"]
    assert events[0] == ("speak", "What is your destination?", True)
    assert events[1] == ("listen",)
    assert events[2] == ("speak_async", "Going to City Hospital.")
    assert events[3] == ("dest", "City Hospital")


def test_destination_dialog_retries_up_to_3_times_then_falls_back_to_screen(monkeypatch):
    spoken = []
    listens = [
        ("unknown", None),
        ("ok", "mars colony"),
        ("timeout", None),
        ("unknown", None),
    ]
    chosen = []

    monkeypatch.setattr(voice_bot, "_enqueue_speech", lambda text, wait=False, use_edge=True: spoken.append(text))
    monkeypatch.setattr(voice_bot, "_listen_once", lambda: listens.pop(0))

    voice_bot._destination_dialog(DESTINATIONS, chosen.append)
    assert chosen == []
    assert spoken[0] == "What is your destination?"
    assert spoken[-1] == "Please pick your destination on the screen."
    assert len(spoken) == 5  # initial + 3 retries + fallback


def test_destination_dialog_handles_fatal_mic_or_network_error(monkeypatch):
    spoken = []
    chosen = []
    monkeypatch.setattr(voice_bot, "_enqueue_speech", lambda text, wait=False, use_edge=True: spoken.append(text))
    monkeypatch.setattr(voice_bot, "_listen_once", lambda: ("fatal", None))

    voice_bot._destination_dialog(DESTINATIONS, chosen.append)
    assert chosen == []
    assert spoken == ["What is your destination?", "Please pick your destination on the screen."]


def test_autopilot_announcements_fire_only_on_changes_and_repeat(monkeypatch):
    _reset_state(monkeypatch)
    spoken = []
    monkeypatch.setattr(voice_bot, "_enqueue_speech", lambda text, wait=False, use_edge=True: spoken.append(text))

    assert voice_bot.announce_autopilot(False) is False  # initial manual state stays silent
    assert voice_bot.announce_autopilot(False) is False
    assert voice_bot.announce_autopilot(True) is True
    assert voice_bot.announce_autopilot(True) is False
    assert voice_bot.announce_autopilot(False) is True
    assert voice_bot.announce_autopilot(False) is False
    assert voice_bot.announce_autopilot(True) is True
    assert voice_bot.announce_autopilot(False) is True
    assert spoken == [
        "Autopilot engaged.",
        "Autopilot disengaged.",
        "Autopilot engaged.",
        "Autopilot disengaged.",
    ]


def test_cache_reuse_and_atomic_cleanup_on_failure(monkeypatch, tmp_path):
    monkeypatch.setattr(voice_bot, "_CACHE_DIR", tmp_path)
    save_calls = []

    async def fake_ok(text, voice, dest: Path):
        save_calls.append((text, voice))
        dest.write_bytes(b"ID3fake-mp3-data")

    monkeypatch.setattr(voice_bot, "_edge_save", fake_ok)

    path1, from_cache1 = voice_bot._ensure_cached_mp3("Hello test")
    path2, from_cache2 = voice_bot._ensure_cached_mp3("Hello test")
    assert path1 == path2 and path1.exists()
    assert from_cache1 is False and from_cache2 is True
    assert len(save_calls) == 1
    assert list(tmp_path.glob("*.tmp")) == []

    async def fake_empty(text, voice, dest: Path):
        dest.write_bytes(b"")

    monkeypatch.setattr(voice_bot, "_edge_save", fake_empty)
    with pytest.raises(RuntimeError, match="empty"):
        voice_bot._ensure_cached_mp3("Empty test")
    assert not voice_bot._cache_path("Empty test").exists()
    assert list(tmp_path.glob("*.tmp")) == []

    async def fake_crash(text, voice, dest: Path):
        dest.write_bytes(b"partial")
        raise ConnectionError("no internet")

    monkeypatch.setattr(voice_bot, "_edge_save", fake_crash)
    with pytest.raises(ConnectionError):
        voice_bot._ensure_cached_mp3("Crash test")
    assert not voice_bot._cache_path("Crash test").exists()
    assert list(tmp_path.glob("*.tmp")) == []


def test_corrupt_cache_is_deleted_and_regenerated(monkeypatch, tmp_path):
    monkeypatch.setattr(voice_bot, "_CACHE_DIR", tmp_path)
    target = voice_bot._cache_path("Corrupt line")
    target.write_bytes(b"not-an-mp3")

    regenerated = []

    async def fake_save(text, voice, dest: Path):
        regenerated.append(text)
        dest.write_bytes(b"valid-mp3")

    played = []

    def fake_play(path: Path):
        data = path.read_bytes()
        if data == b"not-an-mp3":
            raise RuntimeError("corrupt mp3")
        played.append(data)

    monkeypatch.setattr(voice_bot, "_edge_save", fake_save)
    monkeypatch.setattr(voice_bot, "_play_mp3", fake_play)

    voice_bot._speak_edge("Corrupt line")
    assert regenerated == ["Corrupt line"]
    assert played == [b"valid-mp3"]
    assert target.read_bytes() == b"valid-mp3"


def test_worker_greets_with_name_pauses_and_toggles_busy(monkeypatch):
    events = []
    sleeps = []

    class DummyCancel:
        def is_set(self):
            return False

        def wait(self, timeout):
            sleeps.append(timeout)
            return False

    monkeypatch.setattr(voice_bot, "_enqueue_speech", lambda text, wait=False, use_edge=True: events.append(("speak", text)))
    monkeypatch.setattr(voice_bot, "_ensure_cached_mp3", lambda text: (Path("x.mp3"), True))

    voice_bot._worker("Viviyan Prince", on_busy=lambda b: events.append(("busy", b)), cancel_event=DummyCancel())
    assert events == [
        ("busy", True),
        ("speak", "Welcome to autonomous vehicle, Viviyan Prince."),
        ("speak", "What is your destination?"),
        ("busy", False),
    ]
    assert sleeps and sleeps[0] > 2.5


def test_pygame_existing_mixer_is_not_quit_or_hijacked(monkeypatch, tmp_path):
    mp3 = tmp_path / "line.mp3"
    mp3.write_bytes(b"fake")

    fake_channel = MagicMock()
    fake_channel.get_busy.return_value = False

    fake_mixer = types.SimpleNamespace(
        get_init=MagicMock(return_value=(44100, -16, 2)),
        init=MagicMock(),
        quit=MagicMock(),
        Sound=MagicMock(return_value=MagicMock()),
        find_channel=MagicMock(return_value=fake_channel),
        music=MagicMock(),
    )
    fake_mixer.music.get_busy.return_value = True
    fake_pygame = types.SimpleNamespace(mixer=fake_mixer, error=RuntimeError)
    monkeypatch.setitem(sys.modules, "pygame", fake_pygame)

    voice_bot._play_mp3(mp3)
    fake_mixer.init.assert_not_called()
    fake_mixer.quit.assert_not_called()
    fake_mixer.music.load.assert_not_called()
    fake_mixer.music.play.assert_not_called()
    fake_channel.play.assert_called_once()


def test_ws_wires_destinations_greeting_and_autopilot_announcements(monkeypatch):
    cfg = {"mode": "enforce", "authorized": ["ann"], "min_similarity": 0.45, "min_margin": 0.08,
           "min_eye_px": 36, "frames_needed": 3, "frames_window": 5, "window_s": 8.0}
    auth_obj = DriverAuth(cfg)
    monkeypatch.setattr(api.PE, "auth", auth_obj)
    monkeypatch.setattr(api.PE, "info", {"face": {"file": "f.pe", "labels": ["ann"]}, "gesture": None, "door": None, "audio": None})
    monkeypatch.setattr(api.PE, "errors", {"face": "", "gesture": "", "door": "", "audio": ""})
    monkeypatch.setattr(api.PE, "destinations", [])
    monkeypatch.setattr(api.PE, "voice_busy", False)

    async def fake_ensure(kind="face"):
        return kind == "face"

    monkeypatch.setattr(api.PE, "ensure", fake_ensure)

    current_faces = []

    def fake_submit(op, **body):
        fut = concurrent.futures.Future()
        fut.set_result({"ok": True, "faces": current_faces, "ms": 10.0})
        return fut

    monkeypatch.setattr(api.PE.sidecar, "submit", fake_submit)
    monkeypatch.setattr(type(api.PE.sidecar), "running", property(lambda self: True))

    greet_calls = []
    ap_calls = []

    def fake_greet(driver_name=None, destinations=None, on_destination=None, on_busy=None):
        greet_calls.append((driver_name, destinations))
        return len(greet_calls) == 1

    monkeypatch.setattr(api, "greet_driver", fake_greet)
    monkeypatch.setattr(api, "announce_autopilot", lambda eng: ap_calls.append(eng))

    app = FastAPI()
    app.include_router(api.router)

    def send_face(ws, faces):
        nonlocal current_faces
        current_faces = faces
        ws.send_bytes(b"FACE\xff\xd8\xff\xd9")
        while True:
            msg = json.loads(ws.receive_text())
            if msg["type"] == "face":
                return msg

    with TestClient(app) as client:
        with client.websocket_connect("/ws/petaledge") as ws:
            ws.send_text(json.dumps({"type": "hello", "page": "p1", "destinations": ["City Hospital", "Marina Tower"]}))
            # Autopilot state ignored while locked.
            ws.send_text(json.dumps({"type": "autopilot_state", "engaged": True}))
            # Failed auth frames stay silent.
            for f in ([], [_face(None, 0.1)], [_face("bob", 0.9)], [_face(eye=20)]):
                r = send_face(ws, f)
                assert r["auth"]["locked"] is True
                assert greet_calls == []
            assert ap_calls == []

            assert send_face(ws, [_face("ann")])["auth"]["locked"] is True
            assert send_face(ws, [_face("ann")])["auth"]["locked"] is True
            r = send_face(ws, [_face("ann")])
            assert r["auth"]["locked"] is False and r.get("event") == "unlocked"
            assert greet_calls == [("ann", ["City Hospital", "Marina Tower"])]

            # Unlocked autopilot transitions are forwarded.
            ws.send_text(json.dumps({"type": "autopilot_state", "engaged": True}))
            ws.send_text(json.dumps({"type": "autopilot_state", "engaged": False}))
            send_face(ws, [_face("ann")])  # drain loop
            # Sync via lock message which sends a state reply.
            ws.send_text(json.dumps({"type": "lock"}))
            while json.loads(ws.receive_text())["type"] != "state":
                pass
            assert ap_calls == [True, False]


def test_destination_dialog_does_not_confirm_when_navigation_fails(monkeypatch):
    spoken = []

    def fail_nav(dest: str) -> bool:
        return False

    monkeypatch.setattr(voice_bot, "_enqueue_speech", lambda text, wait=False, use_edge=True: spoken.append(text))
    monkeypatch.setattr(voice_bot, "_listen_once", lambda: ("ok", "can you drop me off at city hospital"))
    monkeypatch.setattr(voice_bot, "_ensure_speaker", lambda: None)
    voice_bot._cancel_event.clear()

    voice_bot._destination_dialog(DESTINATIONS, fail_nav)
    assert spoken[0] == "What is your destination?"
    assert "Going to" not in " ".join(spoken)
    assert "couldn't start navigation" in spoken[-1]


def test_cancel_greeting_stops_worker_before_speaking(monkeypatch):
    events = []
    voice_bot._cancel_event.set()
    monkeypatch.setattr(voice_bot, "_enqueue_speech", lambda text, wait=False, use_edge=True: events.append(text))
    try:
        voice_bot._worker("Viviyan Prince", destinations=DESTINATIONS, on_destination=lambda d: None)
        assert events == []
    finally:
        voice_bot._cancel_event.clear()


def test_prune_cache_evicts_oldest_mp3s(monkeypatch, tmp_path):
    monkeypatch.setattr(voice_bot, "_CACHE_DIR", tmp_path)
    import os
    for i in range(4):
        p = tmp_path / f"f{i}.mp3"
        p.write_bytes(b"x" * 10)
        os.utime(p, (1000 + i, 1000 + i))
    voice_bot._prune_cache(max_files=2, max_bytes=100)
    remaining = sorted(p.name for p in tmp_path.glob("*.mp3"))
    assert remaining == ["f2.mp3", "f3.mp3"]
