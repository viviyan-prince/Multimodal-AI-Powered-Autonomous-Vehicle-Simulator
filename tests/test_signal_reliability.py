"""Camera-only signal fallback and stable stop-line identity regressions."""
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from avsim.control.signal_planner import SignalPlanner, SignalParams
from avsim.fusion.camera_model import CameraModel
from avsim.perception.signal_state import classify_mapped_head

CAM = CameraModel(960, 540, 60., 35.98, 1.32, .45)
COLORS = [(20, 70, 255), (0, 190, 255), (80, 245, 30)]


def image(head, state):
    frame = np.full((540, 960, 3), 205, np.uint8)
    lamps = np.tile(np.asarray(head, float), (3, 1))
    lamps[:, 0] -= .16
    lamps[:, 2] += [.34, 0, -.34]
    uv = CAM.project_ego(lamps)
    spacing = np.linalg.norm(uv[1] - uv[0])
    u, v = uv[1]
    cv2.rectangle(frame, (int(u - spacing * .58), int(uv[0, 1] - spacing * .6)),
                  (int(u + spacing * .58), int(uv[-1, 1] + spacing * .6)), (25, 25, 25), -1)
    if state is not None:
        cv2.circle(frame, tuple(np.round(uv[state]).astype(int)), max(1, round(spacing * .35)), COLORS[state], -1, cv2.LINE_AA)
    # Real transport is JPEG, including chroma subsampling.
    return cv2.imdecode(cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 82])[1], cv2.IMREAD_COLOR)


@pytest.mark.parametrize('distance', [18., 35., 60.])
@pytest.mark.parametrize('state', [0, 1, 2])
def test_mapped_pixel_classifier_without_yolo(distance, state):
    head = [distance, 5., 4.35]
    assert classify_mapped_head(image(head, state), CAM, head)['state'] == ('red', 'yellow', 'green')[state]


def test_unlit_or_green_background_never_grants_green():
    head = [30., 5., 4.35]
    assert classify_mapped_head(image(head, None), CAM, head)['state'] == 'unknown'
    frame = np.full((540, 960, 3), (80, 245, 30), np.uint8)
    assert classify_mapped_head(frame, CAM, head)['state'] == 'unknown'


def test_green_confirmation_survives_route_rebuild_and_red_at_line_holds():
    p = SignalPlanner(SignalParams(mapped_pixels=True))
    head = [35., 5., 4.35]
    for frame_id in range(3):
        seg = SimpleNamespace(id=f'route:{frame_id}', stops=[{'s': 20. + frame_id, 'heads': [head]}])
        r = p.update(frame_id * .1, image(head, 2), [], CAM, seg, 17.88 + frame_id, [0., 0.], 0., 0., 2.12, frame_id)
        assert r['decision'] == ('GO' if frame_id == 2 else 'STOP')
    # The car stayed stopped at the line (e.g. crossing traffic), so a
    # subsequent red must revoke GO, even at distance exactly zero.
    r = p.update(.3, image(head, 0), [], CAM, seg, 19.88, [0., 0.], 0., 0., 2.12, 3)
    assert r['decision'] == 'STOP' and r['state'] == 'red'


def test_tonemapped_green_and_intermittent_visibility(monkeypatch):
    # ACES/SRGB and JPEG desaturate a bright green lamp.
    COLOR = COLORS[2]
    try:
        COLORS[2] = (185, 248, 171)
        head = [27., 5., 4.35]
        assert classify_mapped_head(image(head, 2), CAM, head)["state"] == "green"
        planner = SignalPlanner(SignalParams(mapped_pixels=True))
        seg = SimpleNamespace(id="road", stops=[{"s": 10., "heads": [head]}])
        for i, state in enumerate([2, None, 2, None, 2]):
            r = planner.update(i*.12, image(head, state), [], CAM, seg, 6., [0.,0.], 0., 0., 2.12, i)
        assert r["decision"] == "GO"
        r = planner.update(.65, image(head, 0), [], CAM, seg, 6., [0.,0.], 0., 0., 2.12, 5)
        assert r["decision"] == "STOP"
    finally:
        COLORS[2] = COLOR
 
def test_all_mapped_signal_approaches_have_visible_head_at_stop_line():
    from avsim.eval.scenario_suite import load_v2_map
    from avsim.sim.threejs_map import ThreeMap
    from avsim.sim.lanes import world_to_ego
    count = 0
    for seg in ThreeMap(load_v2_map()).segments.values():
        for st in seg.stops:
            for lane in seg.lanes:
                station = st["s"] - 2.12 - 1.5
                pos, h = lane.position(station, 0.), lane.heading_theta_at(station)
                heads = np.asarray(st["heads"])
                xy = world_to_ego(heads[:, :2], pos, h)
                uv = CAM.project_ego(np.column_stack([xy, heads[:, 2]]))
                assert any(8 < u < 952 and 8 < v < 532 for u, v in uv), (seg.id, lane.id)
                count += 1
    assert count >= 50
