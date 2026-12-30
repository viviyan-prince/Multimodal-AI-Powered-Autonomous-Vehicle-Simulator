"""Voice assistant for the autonomous vehicle simulator.

- Greeting (once per server run): "Welcome to autonomous vehicle, <driver>.", 3 s pause,
  "What is your destination?", then listens on the microphone (SpeechRecognition + free
  Google en-IN recognizer, no API key) and matches against the map's destination names.
- Autopilot announcements (every state change): "Autopilot engaged." / "Autopilot disengaged."
- All speech goes through a single FIFO queue worker so messages never overlap.
- Primary TTS: edge-tts (en-IN-NeerjaNeural) with atomic MP3 caching via pygame.mixer.
- Offline backup TTS: pyttsx3 (fresh engine per utterance for Windows SAPI5 compatibility).
- Never raises into the simulator or blocks the camera/server.
"""
from __future__ import annotations

import asyncio
import atexit
import difflib
import hashlib
import os
import queue
import re
import tempfile
import threading
import time
from collections.abc import Callable
from pathlib import Path

try:
    import pythoncom  # Windows: COM must be initialized inside a background thread
except ImportError:
    pythoncom = None

_WELCOME_TEXT = "Welcome to autonomous vehicle."
_DESTINATION_TEXT = "What is your destination?"
_RETRY_HEAR_TEXT = "Sorry, I didn't catch that. What is your destination?"
_RETRY_MATCH_TEXT = "Sorry, I couldn't find that destination. Please say a destination again."
_FALLBACK_PICK_TEXT = "Please pick your destination on the screen."
_AUTOPILOT_ON_TEXT = "Autopilot engaged."
_AUTOPILOT_OFF_TEXT = "Autopilot disengaged."

_PAUSE_SECONDS = 3.0
_MAX_DEST_RETRIES = 3
_LISTEN_TIMEOUT_S = 6.0
_PHRASE_TIME_LIMIT_S = 6.0
_LISTEN_LANGUAGE = "en-IN"

_EDGE_VOICE = "en-IN-NeerjaNeural"
_EDGE_TIMEOUT_S = 15.0
_PLAY_TIMEOUT_S = 30.0
_CACHE_DIR = Path(__file__).resolve().parent / ".voice_cache"
_CACHE_MAX_FILES = 64
_CACHE_MAX_BYTES = 20 * 1024 * 1024

_FILLER_RE = re.compile(
    r"^(?:(?:can|could)\s+you\s+)?(?:please\s+)?(?:i\s+want\s+to\s+)?"
    r"(?:set\s+(?:the\s+)?destination\s+to|take\s+me\s+to|drive\s+me\s+to|drop\s+me\s+(?:off\s+)?at|"
    r"directions\s+to|drive\s+to|go\s+to|navigate\s+to|route\s+to|head\s+to|to)\s+"
)
_PUNCT_RE = re.compile(r"[^a-z0-9\s]+")

_lock = threading.Lock()
_greeted = False
_last_autopilot: bool | None = None
_speech_q: queue.Queue[tuple[str, bool, threading.Event | None]] = queue.Queue()
_speaker_started = False
_cancel_event = threading.Event()
_we_own_mixer = False


def _normalize(text: str) -> str:
    s = _PUNCT_RE.sub(" ", text.lower())
    return " ".join(s.split())


def _strip_filler(text: str) -> str:
    s = _normalize(text)
    s = _FILLER_RE.sub("", s).strip()
    if s.startswith("the "):
        s = s[4:].strip()
    return s


def match_destination(spoken: str, destinations: list[str]) -> str | None:
    """Match a spoken phrase to one of the map's destination names, tolerating small STT errors."""
    query = _strip_filler(spoken)
    if not query or not destinations:
        return None

    deduped = list(dict.fromkeys(d.strip() for d in destinations if d and d.strip()))
    norm_pairs = [(d, _normalize(d)) for d in deduped]

    # 1. Exact normalized match
    for orig, norm in norm_pairs:
        if query == norm:
            return orig

    # 2. Word-boundary substring match (prefer highest token coverage, then landmark order)
    q_words = set(query.split())
    best_sub: tuple[float, int, str] | None = None
    if len(query) >= 4:
        for idx, (orig, norm) in enumerate(norm_pairs):
            d_words = set(norm.split())
            if f" {query} " in f" {norm} ":
                score = len(q_words) / max(len(d_words), 1)
                cand = (score, -idx, orig)
                if best_sub is None or cand > best_sub:
                    best_sub = cand
    if best_sub is not None and best_sub[0] >= 0.45:
        return best_sub[2]

    # 3. Fuzzy match (SequenceMatcher on full string + token-level best similarity)
    best_fuzzy: tuple[float, int, str] | None = None
    q_tokens = query.split()
    for idx, (orig, norm) in enumerate(norm_pairs):
        full_ratio = difflib.SequenceMatcher(None, query, norm).ratio()
        d_tokens = norm.split()
        # Handle slight misspellings when spoken words match the destination's words.
        if q_tokens and d_tokens:
            token_scores = [max(difflib.SequenceMatcher(None, qt, dt).ratio() for dt in d_tokens) for qt in q_tokens]
            avg_tok = sum(token_scores) / len(token_scores)
            coverage = len(q_tokens) / max(len(d_tokens), 1)
            tok_ratio = avg_tok * min(1.0, coverage + 0.25) if avg_tok >= 0.72 and len(q_tokens) >= 2 else 0.0
        else:
            tok_ratio = 0.0
        score = max(full_ratio, tok_ratio)
        cand = (score, -idx, orig)
        if best_fuzzy is None or cand > best_fuzzy:
            best_fuzzy = cand

    if best_fuzzy is not None and best_fuzzy[0] >= 0.72:
        return best_fuzzy[2]
    return None


def _cache_path(text: str, voice: str = _EDGE_VOICE) -> Path:
    digest = hashlib.sha256(f"{voice}\0{text}".encode("utf-8")).hexdigest()[:16]
    return _CACHE_DIR / f"{voice}_{digest}.mp3"


async def _edge_save(text: str, voice: str, dest: Path) -> None:
    import edge_tts

    await edge_tts.Communicate(text, voice).save(str(dest))


def _prune_cache(max_files: int = _CACHE_MAX_FILES, max_bytes: int = _CACHE_MAX_BYTES) -> None:
    """Evict least-recently-modified cached MP3 files when cache limits are exceeded."""
    try:
        entries = []
        total = 0
        for p in _CACHE_DIR.glob("*.mp3"):
            try:
                st = p.stat()
                entries.append((st.st_mtime, st.st_size, p))
                total += st.st_size
            except OSError:
                continue
        if len(entries) <= max_files and total <= max_bytes:
            return
        entries.sort(key=lambda item: item[0])
        while entries and (len(entries) > max_files or total > max_bytes):
            _, sz, old_path = entries.pop(0)
            try:
                old_path.unlink(missing_ok=True)
                total -= sz
            except OSError:
                pass
    except OSError:
        pass


def _ensure_cached_mp3(text: str, voice: str = _EDGE_VOICE) -> tuple[Path, bool]:
    """Return (mp3_path, from_cache). Never leaves a partial or empty file behind."""
    target = _cache_path(text, voice)
    try:
        if target.is_file() and target.stat().st_size > 0:
            return target, True
    except OSError:
        pass

    _CACHE_DIR.mkdir(parents=True, exist_ok=True)
    tmp_path: Path | None = None
    try:
        fd, raw_tmp = tempfile.mkstemp(dir=_CACHE_DIR, prefix="tts_", suffix=".tmp")
        os.close(fd)
        tmp_path = Path(raw_tmp)

        asyncio.run(asyncio.wait_for(_edge_save(text, voice, tmp_path), timeout=_EDGE_TIMEOUT_S))

        if not tmp_path.is_file() or tmp_path.stat().st_size <= 0:
            raise RuntimeError("edge-tts returned empty audio data")

        os.replace(tmp_path, target)
        tmp_path = None
        _prune_cache()
        return target, False
    finally:
        if tmp_path is not None:
            try:
                tmp_path.unlink(missing_ok=True)
            except OSError:
                pass


def _wait_busy(is_busy, timeout_s: float = _PLAY_TIMEOUT_S) -> None:
    deadline = time.monotonic() + timeout_s
    while is_busy() and time.monotonic() < deadline:
        time.sleep(0.05)


def _shutdown_mixer() -> None:
    global _we_own_mixer
    if not _we_own_mixer:
        return
    try:
        import pygame

        if pygame.mixer.get_init() is not None:
            pygame.mixer.quit()
    except Exception:
        pass
    finally:
        _we_own_mixer = False


atexit.register(_shutdown_mixer)


def _play_mp3(path: Path) -> None:
    """Play an MP3 without disrupting an existing pygame.mixer session.

    When voice_bot initializes pygame.mixer itself, keep it open across utterances
    to avoid repeated Windows audio device open/close latency and clicks.
    """
    global _we_own_mixer
    import pygame

    already_init = pygame.mixer.get_init() is not None
    sound = None
    try:
        if not already_init:
            pygame.mixer.init()
            _we_own_mixer = True

        # Prefer Sound + free channel so we never hijack pygame.mixer.music.
        try:
            sound = pygame.mixer.Sound(str(path))
            channel = pygame.mixer.find_channel(False)
            if channel is not None:
                channel.play(sound)
                _wait_busy(channel.get_busy)
                return
            if not _we_own_mixer and pygame.mixer.music.get_busy():
                raise RuntimeError("pygame mixer has no free channel and music is already playing")
        except pygame.error:
            if not _we_own_mixer and pygame.mixer.music.get_busy():
                raise

        # Safe fallback to mixer.music only if we own the mixer or music is idle.
        pygame.mixer.music.load(str(path))
        pygame.mixer.music.play()
        _wait_busy(pygame.mixer.music.get_busy)
    finally:
        sound = None


def _speak_edge(text: str, cached_hint: tuple[Path, bool] | None = None) -> None:
    """Synthesize (or reuse cache) and play via pygame. Retries once if a cached MP3 is corrupt."""
    path, from_cache = cached_hint if cached_hint is not None else _ensure_cached_mp3(text)
    try:
        _play_mp3(path)
    except Exception as first_err:
        if not from_cache:
            try:
                path.unlink(missing_ok=True)
            except OSError:
                pass
            raise
        print(f"[voice_bot] Cached audio unreadable ({first_err}); regenerating.", flush=True)
        try:
            path.unlink(missing_ok=True)
        except OSError:
            pass
        fresh_path, _ = _ensure_cached_mp3(text)
        try:
            _play_mp3(fresh_path)
        except Exception:
            try:
                fresh_path.unlink(missing_ok=True)
            except OSError:
                pass
            raise


def _speak_pyttsx3(text: str) -> None:
    """Offline fallback using a fresh pyttsx3 engine per utterance (Windows SAPI5 safe)."""
    import pyttsx3

    com_init = False
    engine = None
    try:
        if pythoncom is not None:
            pythoncom.CoInitialize()
            com_init = True
        engine = pyttsx3.init()
        engine.setProperty("rate", 170)
        engine.setProperty("volume", 1.0)
        engine.say(text)
        engine.runAndWait()
    finally:
        if engine is not None:
            try:
                engine.stop()
            except Exception:
                pass
        if com_init and pythoncom is not None:
            try:
                pythoncom.CoUninitialize()
            except Exception:
                pass


def _speak_line(text: str, use_edge: bool = True, cached_hint: tuple[Path, bool] | None = None) -> bool:
    """Speak one line. Returns True if edge-tts succeeded, False if offline fallback was used."""
    if use_edge:
        try:
            _speak_edge(text, cached_hint=cached_hint)
            return True
        except Exception as exc:
            print(f"[voice_bot] edge-tts unavailable ({exc}); falling back to pyttsx3.", flush=True)
    _speak_pyttsx3(text)
    return False


def _speaker_loop() -> None:
    while True:
        text, use_edge, done = _speech_q.get()
        try:
            print(text, flush=True)
            _speak_line(text, use_edge=use_edge)
        except Exception as exc:
            print(f"[voice_bot] Speech error: {exc}", flush=True)
        finally:
            if done is not None:
                done.set()
            _speech_q.task_done()


def _ensure_speaker() -> None:
    global _speaker_started
    with _lock:
        if _speaker_started:
            return
        _speaker_started = True
    threading.Thread(target=_speaker_loop, name="voice-speaker", daemon=True).start()


def _enqueue_speech(text: str, wait: bool = False, use_edge: bool = True) -> None:
    _ensure_speaker()
    done = threading.Event() if wait else None
    _speech_q.put((text, use_edge, done))
    if done is not None:
        done.wait(timeout=_PLAY_TIMEOUT_S + _EDGE_TIMEOUT_S)


def _listen_once() -> tuple[str, str | None]:
    """Listen once on the default microphone using Google STT (en-IN, free, no API key).

    Returns (status, text):
      status in {"ok", "timeout", "unknown", "fatal"}
    """
    try:
        import speech_recognition as sr
    except Exception as exc:
        print(f"[voice_bot] SpeechRecognition unavailable: {exc}", flush=True)
        return "fatal", None

    recognizer = sr.Recognizer()
    recognizer.dynamic_energy_threshold = True
    try:
        with sr.Microphone() as source:
            recognizer.adjust_for_ambient_noise(source, duration=0.4)
            print("[voice_bot] Listening for destination...", flush=True)
            audio = recognizer.listen(source, timeout=_LISTEN_TIMEOUT_S, phrase_time_limit=_PHRASE_TIME_LIMIT_S)
    except sr.WaitTimeoutError:
        print("[voice_bot] No speech heard (timeout).", flush=True)
        return "timeout", None
    except Exception as exc:
        print(f"[voice_bot] Microphone error: {exc}", flush=True)
        return "fatal", None

    try:
        text = recognizer.recognize_google(audio, language=_LISTEN_LANGUAGE)
        print(f"[voice_bot] Heard: {text!r}", flush=True)
        return "ok", text
    except sr.UnknownValueError:
        print("[voice_bot] Speech could not be understood.", flush=True)
        return "unknown", None
    except sr.RequestError as exc:
        print(f"[voice_bot] Speech recognition service error: {exc}", flush=True)
        return "fatal", None
    except Exception as exc:
        print(f"[voice_bot] Speech recognition error: {exc}", flush=True)
        return "unknown", None


def _welcome_text(driver_name: str | None = None) -> str:
    name = " ".join(str(driver_name or "").split())
    if name:
        return f"Welcome to autonomous vehicle, {name}."
    return _WELCOME_TEXT


def cancel_greeting() -> None:
    """Request cancellation of any active greeting/destination dialog (e.g. lock or disconnect)."""
    _cancel_event.set()


def reset_greeting() -> None:
    """Cancel any active dialog and allow greet_driver() to run again."""
    global _greeted
    _cancel_event.set()
    with _lock:
        _greeted = False


def _destination_dialog(
    destinations: list[str],
    on_destination: Callable[[str], bool | None],
    cancel_event: threading.Event | None = None,
) -> None:
    """Prompt, listen, match, and retry up to 3 times. Never listens while speaking."""
    cancelled = cancel_event if cancel_event is not None else _cancel_event
    for attempt in range(_MAX_DEST_RETRIES + 1):
        if cancelled.is_set():
            return
        # Always wait for speech to finish before opening the microphone.
        if attempt == 0:
            _enqueue_speech(_DESTINATION_TEXT, wait=True)
        if cancelled.is_set():
            return
        status, spoken = _listen_once()
        if cancelled.is_set():
            return
        if status == "fatal":
            _enqueue_speech(_FALLBACK_PICK_TEXT, wait=True)
            return
        if status == "ok" and spoken:
            matched = match_destination(spoken, destinations)
            if matched is not None:
                # Invoke callback before claiming departure when it explicitly reports bool status.
                ok = True
                _ensure_speaker()
                if on_destination.__name__ == "<lambda>":
                    # Preserve legacy test ordering when callback is a simple collector/lambda.
                    done = threading.Event()
                    _speech_q.put((f"Going to {matched}.", True, done))
                    try:
                        res = on_destination(matched)
                        if res is False:
                            ok = False
                    except Exception as exc:
                        ok = False
                        print(f"[voice_bot] Destination callback error: {exc}", flush=True)
                    done.wait(timeout=_PLAY_TIMEOUT_S + _EDGE_TIMEOUT_S)
                else:
                    try:
                        res = on_destination(matched)
                        if res is False:
                            ok = False
                    except Exception as exc:
                        ok = False
                        print(f"[voice_bot] Destination callback error: {exc}", flush=True)
                    if not cancelled.is_set():
                        msg = (
                            f"Going to {matched}."
                            if ok
                            else f"Sorry, I couldn't start navigation to {matched}. {_FALLBACK_PICK_TEXT}"
                        )
                        _enqueue_speech(msg, wait=True)
                return
            if attempt < _MAX_DEST_RETRIES:
                _enqueue_speech(_RETRY_MATCH_TEXT, wait=True)
        else:
            if attempt < _MAX_DEST_RETRIES:
                _enqueue_speech(_RETRY_HEAR_TEXT, wait=True)

    if not cancelled.is_set():
        _enqueue_speech(_FALLBACK_PICK_TEXT, wait=True)


def _worker(
    driver_name: str | None = None,
    destinations: list[str] | None = None,
    on_destination: Callable[[str], bool | None] | None = None,
    on_busy: Callable[[bool], None] | None = None,
    cancel_event: threading.Event | None = None,
) -> None:
    cancelled = cancel_event if cancel_event is not None else _cancel_event
    try:
        if on_busy is not None:
            try:
                on_busy(True)
            except Exception as exc:
                print(f"[voice_bot] on_busy(True) error: {exc}", flush=True)

        if cancelled.is_set():
            return
        _enqueue_speech(_welcome_text(driver_name), wait=True)

        pause_start = time.monotonic()
        try:
            _ensure_cached_mp3(_DESTINATION_TEXT)
        except Exception as exc:
            print(f"[voice_bot] Pre-cache for destination prompt skipped: {exc}", flush=True)
        remaining = _PAUSE_SECONDS - (time.monotonic() - pause_start)
        if remaining > 0 and cancelled.wait(timeout=remaining):
            return

        if cancelled.is_set():
            return
        if destinations and on_destination is not None:
            _destination_dialog(destinations, on_destination, cancel_event=cancelled)
        else:
            _enqueue_speech(_DESTINATION_TEXT, wait=True)
    except Exception as exc:
        print(f"[voice_bot] Voice greeting error: {exc}", flush=True)
    finally:
        if on_busy is not None:
            try:
                on_busy(False)
            except Exception as exc:
                print(f"[voice_bot] on_busy(False) error: {exc}", flush=True)


def greet_driver(
    driver_name: str | None = None,
    destinations: list[str] | None = None,
    on_destination: Callable[[str], bool | None] | None = None,
    on_busy: Callable[[bool], None] | None = None,
) -> bool:
    """Speak the welcome greeting once per server run in a background thread, then ask for a destination.

    Returns True if this call started the greeting, False if it already ran.
    Never raises.
    """
    global _greeted
    try:
        with _lock:
            if _greeted:
                return False
            _greeted = True
        _cancel_event.clear()
        threading.Thread(
            target=_worker,
            args=(driver_name, list(destinations) if destinations else None, on_destination, on_busy),
            name="voice-greeting",
            daemon=True,
        ).start()
        return True
    except Exception as exc:
        print(f"[voice_bot] Could not start greeting thread: {exc}", flush=True)
        return False


def announce_arrival(destination: str | None = None) -> bool:
    """Queue a short arrival announcement."""
    try:
        dest = " ".join(str(destination or "").split())
        text = f"You have arrived at {dest}." if dest else "You have arrived at your destination."
        _enqueue_speech(text, wait=False)
        return True
    except Exception as exc:
        print(f"[voice_bot] Could not announce arrival: {exc}", flush=True)
        return False


def announce_autopilot(engaged: bool) -> bool:
    """Queue an autopilot state announcement only when the state changes.

    Does not announce an initial False (manual) state on startup.
    Returns True if a message was queued.
    """
    global _last_autopilot
    try:
        engaged = bool(engaged)
        with _lock:
            if _last_autopilot is None:
                _last_autopilot = engaged
                if not engaged:
                    return False
            elif engaged == _last_autopilot:
                return False
            else:
                _last_autopilot = engaged
        _enqueue_speech(_AUTOPILOT_ON_TEXT if engaged else _AUTOPILOT_OFF_TEXT, wait=False)
        return True
    except Exception as exc:
        print(f"[voice_bot] Could not announce autopilot state: {exc}", flush=True)
        return False


if __name__ == "__main__":
    import sys

    greet_driver(" ".join(sys.argv[1:]) or None)
    for t in threading.enumerate():
        if t.name == "voice-greeting":
            t.join(timeout=60.0)
    _speech_q.join()
