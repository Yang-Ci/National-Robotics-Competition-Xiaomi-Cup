"""The competition rules, expressed without I/O or timing loops."""

from dataclasses import dataclass
from math import pi

FORWARD, LEFT, BACK, RIGHT = 0.0, pi / 2, pi, -pi / 2


@dataclass(frozen=True)
class Step:
    kind: str
    name: str
    heading: float = 0.0
    distance: float = 0.0
    profile: str = "flat"
    timeout: float = 25.0


def turn(heading):
    return Step("turn", f"转向 {round(heading * 180 / pi)}°", heading)


def walk(name, heading, distance, profile="flat", kind="walk"):
    return Step(kind, name, heading, distance, profile, 90.0)


def say(text):
    return Step("say", text, timeout=10.0)


def service(t, zone, number, job):
    heading = (FORWARD if number == 1 else BACK) if zone == "A" else LEFT
    distance = t[zone.lower() + "_bay_depth"]
    bay = f"{zone}-{number} {job}"
    yield turn(heading)
    yield walk("进入 " + bay, heading, distance, "bay")
    yield Step("lie", "趴下 " + bay)
    yield Step("wait", "等待确认 " + bay, timeout=120.0)
    yield Step("stand", "起身 " + bay)
    yield walk("退出 " + bay, heading, -distance, "bay")


def b_visits(t, b):
    """Cross directly from the unloading bay to the pickup bay."""
    first = BACK if b == 1 else FORWARD
    other = FORWARD if b == 1 else BACK
    yield turn(first)
    yield walk("对齐 B 区卸货位", first, t["junction"], "bay")
    yield from service(t, "B", b, "卸货")
    yield turn(other)
    yield walk("前往 B 区配货位", other, 2 * t["junction"], "bay")
    yield from service(t, "B", 3 - b, "取货")


def lane(config, lower, outbound, from_lower=None):
    t = config.track
    margin = config.motion.terrain_margin
    near = t["junction"] + (1 if lower else -1) * config.curve[-1][0]
    # Going from A towards B, the left branch runs towards -x.
    across = BACK if lower else FORWARD
    along = LEFT if outbound else RIGHT
    leave = FORWARD if lower else BACK
    # On return we already occupy one of the two branch mouths.
    if outbound or lower != from_lower:
        yield turn(across)
        yield walk(
            "进入下道" if lower else "进入上道", across, near if outbound else 2 * t["junction"]
        )
    yield turn(along)
    segments = [
        walk("引道", along, t["approach"] - margin, "bay"),
        walk(
            "石板" if lower else "坡道", along, t["terrain"] + margin, "stones" if lower else "ramp"
        ),
        walk(
            "限高杆" if lower else "黄灯",
            along,
            t["random_zone"],
            "crawl" if lower else "light",
            "walk" if lower else "light",
        ),
        walk("B 区引道", along, t["b_approach"], "bay"),
    ]
    yield from segments if outbound else reversed(segments)
    yield turn(leave)
    yield walk("离开环道", leave, t["junction"] if outbound else near)


def mission(config, *, scan_from_lane=False):
    """Use the lane's near end for a calibrated, fixed forward camera.

    The transport's default launch sequence is retained for other sensors.
    Both sequences travel the same approach distances.
    """
    t = config.track
    yield Step("stand", "离桩起身")
    yield walk("离桩", FORWARD, t["exit"], "bay")
    yield turn(RIGHT)
    approach = walk("抵达 A 区", RIGHT, t["charger_to_bays"])
    if scan_from_lane:
        yield approach
    a = int((yield Step("scan", "A"))[-1])
    yield say(f"A区库位{a}")
    if not scan_from_lane:
        yield approach
    yield from service(t, "A", a, "取货")
    yield turn(LEFT)
    yield walk("进入 S 弯", LEFT, t["aisle_to_curve"])
    yield turn(FORWARD)
    yield Step("curve", "去程 S 弯", FORWARD, profile="curve", timeout=150.0)
    yield turn(LEFT)
    junction = walk("接近路口", LEFT, t["curve_to_junction"], "bay")
    if not scan_from_lane:
        yield junction
    direction = yield Step("scan", "arrow")
    yield say("左侧路线" if direction == "left" else "右侧路线")
    if scan_from_lane:
        yield junction
    yield from lane(config, direction == "left", True)
    yield turn(LEFT)
    b = int((yield Step("scan", "B"))[-1])
    yield say(f"B区库位{b}")
    yield from b_visits(t, b)
    yield from lane(config, direction != "left", False, from_lower=b == 2)
    yield turn(RIGHT)
    yield walk("返回弯道入口", RIGHT, t["curve_to_junction"], "bay")
    yield Step("curve", "返程 S 弯", RIGHT, profile="curve", timeout=150.0)
    yield turn(RIGHT)
    yield walk("返回 A 区", RIGHT, t["aisle_to_curve"])
    yield from service(t, "A", 3 - a, "卸货")
    yield turn(LEFT)
    yield walk("对准充电站", LEFT, t["charger_to_bays"])
    yield turn(FORWARD)
    yield Step("dock", "倒车入桩", FORWARD, -t["exit"], "bay")
    yield Step("lie", "充电站趴下")
    yield Step("charge", "检测充电线", timeout=120.0)
    yield say("充电中")
