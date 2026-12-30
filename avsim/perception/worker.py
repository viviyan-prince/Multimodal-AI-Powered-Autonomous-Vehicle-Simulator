"""Perception worker process: the only process that imports torch.

Reads the newest camera frame from the shared-memory ring, runs YOLO26s +
ByteTrack, and publishes structured detections on a queue (latest-wins).
"""
from __future__ import annotations

import queue
import time
import traceback

from avsim.ipc.shm_ring import FrameRing, RingSpec


def _put_latest(q, item):
    """Publish without blocking; drop the oldest result if the consumer is behind."""
    try:
        q.put_nowait(item)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            pass
        try:
            q.put_nowait(item)
        except queue.Full:
            pass


def perception_worker(spec: RingSpec, out_q, stop_event, model_path: str, device: str = "auto",
                      conf: float | None = None, imgsz: int | None = None, cpu_threads: int = 2,
                      max_hz: float | None = None):
    """Process entry point (must be importable for Windows spawn).

    CPU threads are capped to leave resources for the simulation process.
    """
    import os
    import sys
    from pathlib import Path

    # The local CUDA 12.8 pair is activated only after a successful GPU
    # smoke test. Leave the pinned simulator environment intact.
    cuda_runtime = Path(sys.prefix) / "perception-cu128"
    if device != "cpu" and (cuda_runtime / ".verified").is_file():
        sys.path.insert(0, str(cuda_runtime))
    for var in ("OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[var] = str(cpu_threads)
    try:
        import cv2
        import numpy as np
        import torch
        torch.set_num_threads(cpu_threads)
        cv2.setNumThreads(1)
        from avsim.perception.perception_engine import SIM_CONF, SIM_TRACKER, OptimizedPerception
        engine = OptimizedPerception(model_path, device=None if device == "auto" else device,
                                     imgsz=imgsz, conf=conf if conf is not None else SIM_CONF, tracker=SIM_TRACKER)
        engine.warmup((spec.height, spec.width, 3))
        # predict() warmup alone does not initialize ByteTrack or its dependencies.
        engine.detect(np.zeros((spec.height, spec.width, 3), dtype=np.uint8))
        engine.reset_tracker()
        ring = FrameRing.attach(spec)
        _put_latest(out_q, {"type": "ready", "device": engine.device_label, "imgsz": engine.imgsz,
                            "names": engine.names})
        last_id = generation = -1
        buf = None
        min_period = 1.0 / max_hz if max_hz else 0.0
        last_start = 0.0
        while not stop_event.is_set():
            # Read the generation on both sides of the frame copy. A reset can
            # race with an in-flight inference or reuse the very same frame ID.
            current = ring.generation
            if current != generation:
                if generation >= 0:
                    engine.reset_tracker()
                generation, last_id = current, -1
            fid = ring.latest_id
            if fid < 0 or fid == last_id or time.perf_counter() - last_start < min_period:
                time.sleep(0.002)
                continue
            got = ring.read(fid, out=buf)
            if got is None or generation != ring.generation:
                continue
            buf, fid, sim_time, capture_wall = got
            t0 = last_start = time.perf_counter()
            objects = engine.detect(buf)
            t1 = time.perf_counter()
            _put_latest(out_q, {
                "type": "detections", "generation": generation, "frame_id": fid, "sim_time": sim_time,
                "capture_wall": capture_wall, "done_wall": time.time(),
                "latency_ms": (t1 - t0) * 1000, "skipped": fid - last_id - 1 if last_id >= 0 else 0,
                "objects": objects,
            })
            last_id = fid
        ring.close()
    except Exception:  # surface the failure to the parent instead of dying silently
        _put_latest(out_q, {"type": "error", "traceback": traceback.format_exc()})
