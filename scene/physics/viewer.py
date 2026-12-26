"""Native MuJoCo viewer, driving the same floating-base model as the browser console."""

import argparse
from math import degrees
from queue import Empty, SimpleQueue
from time import monotonic, sleep

import cv2
import glfw
import mujoco as mj
import mujoco.viewer
from simulator import DT, Problem

from .drive import yaw_of
from .paint import LAYOUTS
from .runtime import DEFAULT, World


def follow(camera, world, view):
    if view == 0:
        camera.type = mj.mjtCamera.mjCAMERA_FREE
        camera.lookat[:] = world.d.qpos[:3]
        camera.azimuth = degrees(yaw_of(world.d)) + 135
        camera.distance = 1.50
        camera.elevation = -20
    elif view == 1:
        camera.type = mj.mjtCamera.mjCAMERA_FIXED
        camera.fixedcamid = world.cam
    elif view == 2:
        camera.type = mj.mjtCamera.mjCAMERA_FREE
        camera.lookat[:] = (0, 0, 0)
        camera.azimuth = 90
        camera.elevation = -89.9
        camera.distance = 20
    else:
        camera.type = mj.mjtCamera.mjCAMERA_TRACKING
        camera.trackbodyid = world.m.body("cyberdog2").id


def run(args):
    queue = SimpleQueue()
    problem = Problem(args.a, args.b, args.arrow, args.lamp, args.rail)
    with World(
        problem, args.stage - 1, args.single, args.curve, args.manual, layout=args.layout
    ) as world:
        print(
            "Space: pause    Right: 50 ms    V: camera    Enter: confirm or continue    Esc: exit",
            flush=True,
        )
        with mj.viewer.launch_passive(
            world.m, world.d, key_callback=queue.put, show_left_ui=False, show_right_ui=False
        ) as handle:
            s = world.session
            mode = 0
            paused = args.paused
            last = None
            due = monotonic()
            while handle.is_running():
                step = confirm = False
                try:
                    while True:
                        key = queue.get_nowait()
                        if key == glfw.KEY_ESCAPE:
                            return
                        if key == glfw.KEY_SPACE:
                            paused = not paused
                        if key == glfw.KEY_RIGHT:
                            paused = step = True
                        if key == glfw.KEY_V:
                            mode = (mode + 1) % 4
                        if key == glfw.KEY_ENTER:
                            if s.paused_at_boundary:
                                s.paused_at_boundary = s.single = False
                            confirm = s.waiting
                            paused = False
                except Empty:
                    pass
                now = monotonic()
                with handle.lock():
                    if step or confirm or (not paused and now >= due):
                        world.advance(confirm)
                        due = max(due + DT / args.speed, now)
                        if s.finished and args.exit_at_finish:
                            if s.control.error:
                                raise RuntimeError(s.control.error)
                            return
                    else:
                        if paused:
                            due = now
                    if s.control.step is not last:
                        last = s.control.step
                        print(
                            f"{world.stepcount * DT:7.2f} s   {s.phase + 1:02d}   {last.name}",
                            flush=True,
                        )
                    if s.control.error and not paused:
                        print(s.control.error, flush=True)
                        paused = True
                    follow(handle.cam, world, mode)
                handle.sync()
                sleep(0.006)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=LAYOUTS, default="standard")
    parser.add_argument("--stage", type=int, choices=range(1, 15), default=3)
    parser.add_argument("--curve", action="store_true", help="Skip the approach in stage 3 or 12")
    parser.add_argument("--single", action="store_true")
    parser.add_argument("--manual", action="store_true")
    parser.add_argument("--paused", action="store_true")
    parser.add_argument("--exit-at-finish", action="store_true")
    parser.add_argument("--speed", type=float, choices=(0.25, 0.5, 1.0, 2.0, 4.0), default=1.0)
    parser.add_argument("--a", type=int, choices=(1, 2), default=DEFAULT.a)
    parser.add_argument("--b", type=int, choices=(1, 2), default=DEFAULT.b)
    parser.add_argument("--arrow", choices=("left", "right"), default=DEFAULT.arrow)
    parser.add_argument("--lamp", type=float, default=DEFAULT.lamp)
    parser.add_argument("--rail", type=float, default=DEFAULT.rail)
    args = parser.parse_args()
    if args.curve and args.stage not in (3, 12):
        parser.error("--curve needs stage 3 or 12")
    cv2.setNumThreads(1)
    run(args)


if __name__ == "__main__":
    main()
