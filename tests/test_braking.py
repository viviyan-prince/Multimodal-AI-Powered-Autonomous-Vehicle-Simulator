"""Exercise raw scan prediction and the browser brake with the real simulator dynamics."""
import subprocess
from pathlib import Path

import numpy as np
import pytest

from avsim.control.crossing import CrossingMonitor
from avsim.eval.scenario_suite import Actor, _ray_boxes_intersect

PATH = np.array([[0., 0.], [20., 0.]])


def scan(x, y, heading=0., length=.65, width=.65):
    angles = heading + np.arange(720) * (np.pi / 360)
    actor = Actor(1, "pedestrian", "person", x, y, 0., 1., length, width, 1.7)
    return _ray_boxes_intersect(0., 0., np.cos(angles), np.sin(angles), [actor], 50.) / 50.


@pytest.mark.parametrize("side", [-1, 1])
def test_crossing_prediction_and_reset(side):
    monitor = CrossingMonitor()
    assert monitor.update(scan(10, side * 2.6), [0, 0], 0, 5, PATH, 0.) is None
    cloud = scan(8.5, side * 2.2)
    gap = monitor.update(cloud, [1.5, 0], 0, 5, PATH, .3)
    assert 5 < gap < 6.5
    monitor.reset()
    assert monitor.update(cloud, [1.5, 0], 0, 5, PATH, .4) is None
    assert monitor.update(scan(8.5, side * 1.8), [1.5, 0], 0, 5, PATH, 1.) is None


def test_turn_past_stationary_person_and_parallel_motion():
    for dx in [0., .4]:
        monitor = CrossingMonitor()
        monitor.update(scan(9, 2), [0, 0], 0, 5, PATH, 0.)
        cloud = scan(7.5 + dx, 2, .1)
        assert monitor.update(cloud, [1.5, 0], .1, 5, PATH, .3) is None


def test_browser_braking(tmp_path):
    root = Path(__file__).resolve().parents[1]
    esbuild = root / "web/node_modules/esbuild/bin/esbuild"
    if not esbuild.exists():
        pytest.skip("Install web dependencies for Three.js dynamics tests")
    bundle = tmp_path / "braking.mjs"
    subprocess.run(["node", str(esbuild), str(root / "tests/three_braking.ts"), "--bundle",
                    "--platform=node", "--format=esm", f"--outfile={bundle}"], check=True)
    subprocess.run(["node", str(bundle)], check=True)


@pytest.mark.parametrize("side", [-1, 1])
def test_adjacent_car_cut_in(side):
    for shift in [0., .4]:
        monitor = CrossingMonitor()
        for t in [0., .3]:
            cloud = scan(15 - 9 * t, side * (3.5 - shift * t / .3), 0., 4.5, 1.8)
            gap = monitor.update(cloud, [10 * t, 0], 0., 10., PATH, t)
        if shift:
            assert 7 < gap < 9
        else:
            assert gap is None


def test_do_not_queue_across_a_crossing():
    monitor = CrossingMonitor()
    monitor.update(scan(8, 7.3), [0, 0], 0, 4, PATH, 0.)
    cloud = scan(6.8, 7.)
    assert monitor.update(cloud, [1.2, 0], 0, 4, PATH, .3, stop_at=7.) is not None


@pytest.mark.parametrize("lateral", [-5., 5.])
def test_no_brake_for_walker_moving_away_while_passing(lateral):
    monitor = CrossingMonitor()
    monitor.update(scan(3, lateral), [0, 0], 0, 5, PATH, 0.)
    assert monitor.update(scan(1.5, lateral * 1.08), [1.5, 0], 0, 5, PATH, .3) is None
