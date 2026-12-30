"""Check the local simulator setup and rebuild the frontend only when inputs change."""
from __future__ import annotations

import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "web"
DIST = WEB / "dist"
SETUP_STAMP = ROOT / ".venv" / ".avsim-setup"
BUILD_STAMP = DIST / ".avsim-build"
SETUP_INPUTS = (
    ROOT / "uv.lock",
    ROOT / "pyproject.toml",
    ROOT / "petaledge_runtime" / "requirements.txt",
    ROOT / "scripts" / "check_files.py",
)
WEB_CONFIG = ("index.html", "three.html", "lab.html", "package.json", "package-lock.json",
              "tsconfig.json", "vite.config.ts")


def setup_key() -> str:
    digest = hashlib.sha256()
    for path in SETUP_INPUTS:
        digest.update(path.read_bytes())
    return digest.hexdigest()


def node_ready() -> bool:
    modules = WEB / "node_modules"
    lock = modules / ".package-lock.json"
    if not all(p.is_file() for p in (lock, modules / ".bin" / "tsc.cmd", modules / ".bin" / "vite.cmd")):
        return False
    return lock.stat().st_mtime_ns >= max((WEB / name).stat().st_mtime_ns for name in ("package-lock.json", "package.json"))


def setup_ready() -> bool:
    assets = ROOT / ".venv" / "Lib" / "site-packages" / "metadrive" / "assets" / "version.txt"
    required = (assets, ROOT / ".venv-petaledge" / "Scripts" / "python.exe", ROOT / "models" / "yolo26s_coco.pt",
                WEB / "public" / "mediapipe" / "0.10.35" / "SHA256SUMS")
    return (all(p.is_file() for p in required) and node_ready() and SETUP_STAMP.is_file()
            and SETUP_STAMP.read_text("ascii") == setup_key())


def web_key() -> str:
    inputs = [WEB / name for name in WEB_CONFIG]
    inputs.extend(file for folder in (WEB / "src", WEB / "public") for file in folder.rglob("*") if file.is_file())
    digest = hashlib.sha256()
    for path in sorted(inputs):
        info = path.stat()
        digest.update(f"{path.relative_to(WEB).as_posix()}\0{info.st_size}\0{info.st_mtime_ns}\n".encode())
    return digest.hexdigest()


def build_web() -> int:
    key = web_key()
    pages = ("index.html", "three.html", "lab.html")
    if (all((DIST / name).is_file() for name in pages) and BUILD_STAMP.is_file()
            and BUILD_STAMP.read_text("ascii") == key):
        print("[startup] Using the existing web build.")
        return 0
    print("[startup] Building the web app because its inputs changed.", flush=True)
    rc = subprocess.run(["npm.cmd", "run", "build"], cwd=WEB).returncode
    if rc == 0:
        BUILD_STAMP.write_text(key, encoding="ascii")
    return rc


def main(action: str) -> int:
    if action == "check-setup":
        return 0 if setup_ready() else 1
    if action == "check-node":
        return 0 if node_ready() else 1
    if action == "mark-setup":
        SETUP_STAMP.write_text(setup_key(), encoding="ascii")
        return 0
    if action == "build-web":
        return build_web()
    return 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
