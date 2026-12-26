import shutil
import subprocess
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest

from cup.benchmark import Scene
from cup.camera import Camera
from cup.config import load_config
from cup.controller import Controller
from cup.model import Pose
from cup.motion import project, wrap
from cup.route import RIGHT
from cup.sim import Plant
from cup.transport import encode
from cup.vision import observe
from cup.wire import robot_control_cmd_lcmt


@pytest.fixture(scope="module")
def signs(tmp_path_factory):
    tmp_path = tmp_path_factory.mktemp("rulebook")
    renderer = shutil.which("pdftoppm")
    if not renderer:
        pytest.skip("Poppler required for PDF fixture")
    pdf = next(Path(__file__).resolve().parents[2].glob("2025*.pdf"))
    subprocess.run(
        [
            renderer,
            "-f",
            "2",
            "-l",
            "3",
            "-scale-to",
            "580",
            "-png",
            str(pdf),
            str(tmp_path / "sample"),
        ],
        check=True,
        timeout=20,
    )
    result = {}
    for page, y, _stage, expected in [
        (2, 280, "A", ["A1", "A2"]),
        (3, 125, "B", ["B1", "B2"]),
        (3, 330, "arrow", ["left", "right"]),
    ]:
        image = cv2.imread(str(tmp_path / f"sample-{page}.png"))
        for x, tag in zip((145, 287), expected):
            result[tag] = image[y - 68 : y + 68, x - 69 : x + 69]
    return result


def test_rulebook_signs(signs):
    camera = load_config().camera
    for tag, image in signs.items():
        stage = "arrow" if tag in ("left", "right") else tag[0]
        assert observe(stage, image, 1.0, camera).label == tag


@pytest.mark.parametrize("a,b,arrow", [(1, 2, "left"), (2, 1, "right")])
def test_whole_route_from_pixels_to_lcm(signs, a, b, arrow):
    config = load_config()
    machine = Controller(config, 0.0)
    plant = Plant(a, b, arrow)
    camera = Camera(config.camera)
    dt = 0.08
    scene = None
    words = []
    for tick in range(int(900 / dt)):
        now = tick * dt
        step = machine.step
        sample = plant.sample(now, machine)
        camera.select(step, machine.probe)
        if step.kind == "scan":
            rgb = signs[sample.vision.label]
        elif step.kind == "curve":
            if scene is None:
                scene = Scene(config, reverse=step.heading == RIGHT, seed=45)
                origin = plant.pose
            x, y = project(origin, plant.pose, machine.reference)
            rgb = scene.image(Pose(x, y, wrap(plant.pose.yaw - machine.reference)), noise=True)
        elif step.kind == "light":
            z = sample.vision.light_range
            rgb = np.zeros((240, 320, 3), np.uint8)
            depth = np.full((240, 320), 4.0, np.float32)
            if z:
                radius = round(32 * config.camera.fx / (z + 0.10))
                cv2.circle(rgb, (160, 90), radius, (0, 255, 255), -1)
                cv2.circle(depth, (160, 90), radius, z, -1)
            camera.update_depth(now, depth)
        else:
            scene = None
            rgb = None
        if rgb is not None:
            camera.update_image(now, lambda rgb=rgb: rgb)
        sample = replace(sample, vision=camera.select(step, machine.probe))
        cmd = machine.tick(now, sample)
        if cmd.speech:
            words.append(cmd.speech)
        packet = robot_control_cmd_lcmt.decode(encode(config, cmd, tick))
        vx, vy, wz = packet.vel_des
        plant.advance(replace(cmd, forward=vx, lateral=vy, yaw=wz), dt)
        if machine.done:
            break
    assert machine.done and not machine.error, (machine.step, machine.error)
    assert words[-1] == "充电中" and words.count("5") == 1
    assert abs(plant.pose.x) < 0.02 and abs(plant.pose.y) < 0.02
