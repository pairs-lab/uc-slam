#!/usr/bin/env python3
"""Fly a test path with pairs_uav_system. The procedure and the safety rules are in runUAV.md, section 23.4.

Every path starts and ends at rest above the take-off spot, and its shape fits in a square of --size metres around that
spot. Coordinates are in local_origin, the frame of the pairs safety box: the origin is where the vehicle stood when the
pairs core started, x points where its nose pointed at that moment, y to its left and z up.

    python3 fly_trajectory.py circle --dry-run              length, time and speed, no ROS needed
    python3 fly_trajectory.py infinity --plot infinity.png  draw the path, no ROS needed
    python3 fly_trajectory.py circle --laps 2               fly it, while the vehicle hovers under pairs

Nothing moves before the path passed the pairs safety box and you answered y. Ctrl-C, a pilot takeover or a vision
bridge that stops sending ends the path, and the vehicle hovers. The bridge is UC-SLAM's, or with --bridge
/mocap_bridge/status the OptiTrack bridge of runUAV.md 23.6.
"""

import argparse
import math
import signal
import sys
import time

SHAPES = ("line", "circle", "square", "infinity", "helix", "lawnmower")
STEP = 0.01                                             # m between path points
DT = 0.2                                                # s between the points sent to pairs, the step of its tracker
ACCEL, YAW_RATE = 0.3, 0.4                              # planned limits, m/s^2 and rad/s
PAIRS_SLOW = {"m/s": 1.0, "m/s^2": 1.0, "rad/s": 0.5}   # the "slow" constraints of pairs, never exceeded


class Abort(Exception):
    pass


def say(text):
    try:
        print(text, flush=True)
    except OSError:                # the terminal is closed, the hover call must still follow
        pass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def lerp(a, b, f):
    return tuple(p + f * (q - p) for p, q in zip(a, b))


# ---- one closed lap around (0, 0), as points (x, y, height above --height), without the straight parts in between

def rounded(corners, r):
    """Lap through right-angle corners, rounded with radius r. It starts in the middle of the last edge."""
    mid = lerp(corners[-1], corners[0], 0.5)
    out = [mid]
    m = math.ceil(r * math.pi / 2 / STEP) + 1
    for i, c in enumerate(corners):
        a, b = corners[i - 1], corners[(i + 1) % len(corners)]
        u = [(q - p) / math.dist(a, c) for p, q in zip(a, c)]
        w = [(q - p) / math.dist(c, b) for p, q in zip(c, b)]
        for k in range(m + 1):
            s, d = math.sin(k * math.pi / 2 / m), 1 - math.cos(k * math.pi / 2 / m)
            out.append(tuple(p - r * (1 - s) * e + r * d * g for p, e, g in zip(c, u, w)))
    return [(x, y, 0.0) for x, y in out + [mid]]


def lap(shape, size, climb):
    h = size / 2
    turns = 2 if shape == "helix" else 1
    n = math.ceil(turns * math.pi * size / STEP)
    t = [2 * math.pi * turns * k / n for k in range(n + 1)]
    if shape == "line":            # forward, back through the start, home
        return [(0, 0, 0), (h, 0, 0), (-h, 0, 0), (0, 0, 0)]
    if shape == "circle":
        return [(h * math.cos(a), h * math.sin(a), 0) for a in t]
    if shape == "infinity":        # size wide (left to right), half as deep, starts at the crossing
        return [(h / 2 * math.sin(2 * a), h * math.sin(a), 0) for a in t]
    if shape == "helix":           # one turn up, one turn down
        return [(h * math.cos(a), h * math.sin(a), climb * (1 - math.cos(a / 2)) / 2) for a in t]
    if shape == "square":
        return rounded([(h, h), (-h, h), (-h, -h), (h, -h)], size / 8)
    q = h / 3                      # lawnmower: four lanes along x, then back along the edge
    return rounded([(-h, -h), (h, -h), (h, -q), (-h, -q), (-h, q), (h, q), (h, h), (-h, h)], size / 8)


def route(args):
    """Take-off spot, the laps and back, with a point at least every STEP."""
    home = (0.0, 0.0, args.height)
    one = [(x, y, z + args.height) for x, y, z in lap(args.shape, args.size, args.climb)]
    out = [home]
    for p in one[:-1] * args.laps + [one[0], home]:
        a, n = out[-1], math.ceil(math.dist(out[-1], p) / STEP - 1e-6)
        out += [lerp(a, p, k / n) for k in range(1, n + 1)]
    return out


# ---- timing

def headings(path, mode):
    if mode == "path":
        psi = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(path, path[1:])]
        return psi + psi[-1:]
    if mode == "center":           # the center itself has no direction to the center, so its neighbour counts
        psi = [math.atan2(-y, -x) for x, y, _ in path[1:-1]]
        return psi[:1] + psi + psi[-1:]
    return [0.0] * len(path)


def times(path, psi, speed):
    """Arrival time at every point: slower in bends and while the heading turns, at rest at both ends."""
    ds = [math.dist(a, b) for a, b in zip(path, path[1:])]
    v = [speed] * len(path)
    for i, d in enumerate(ds):
        turn = abs(wrap(psi[i + 1] - psi[i])) / d
        if turn > 0:
            v[i], v[i + 1] = min(v[i], YAW_RATE / turn), min(v[i + 1], YAW_RATE / turn)
        if i:
            (ax, ay, _), (bx, by, _), (cx, cy, _) = path[i - 1:i + 2]
            bend = abs(wrap(math.atan2(cy - by, cx - bx) - math.atan2(by - ay, bx - ax))) * 2 / (ds[i - 1] + d)
            if bend > 0:
                v[i] = min(v[i], math.sqrt(ACCEL / bend))
    v[0] = v[-1] = 0.0
    for i, d in enumerate(ds):
        v[i + 1] = min(v[i + 1], math.sqrt(v[i] ** 2 + 2 * ACCEL * d))
    for i in reversed(range(len(ds))):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * ACCEL * ds[i]))
    t = [0.0]
    for i, d in enumerate(ds):
        t.append(t[-1] + 2 * d / (v[i] + v[i + 1]))
    return t


def sample(path, psi, t):
    """Points (x, y, z, heading) every DT seconds."""
    out, i = [], 0
    for k in range(math.ceil(t[-1] / DT) + 1):
        now = min(k * DT, t[-1])
        while t[i + 1] < now:
            i += 1
        f = (now - t[i]) / (t[i + 1] - t[i])
        out.append((*lerp(path[i], path[i + 1], f), wrap(psi[i] + f * wrap(psi[i + 1] - psi[i]))))
    return out


def peaks(points):
    """Highest speed, acceleration and heading rate, measured on the sampled points."""
    vel = [[(b - a) / DT for a, b in zip(p[:3], q[:3])] for p, q in zip(points, points[1:])]
    return {"m/s": max(math.hypot(*v) for v in vel),
            "m/s^2": max(math.dist(v, w) / DT for v, w in zip(vel, vel[1:])),
            "rad/s": max(abs(wrap(q[3] - p[3])) / DT for p, q in zip(points, points[1:]))}


def draw(points, args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a, b) = plt.subplots(1, 2, figsize=(9, 4))
    x, y = [p[0] for p in points], [p[1] for p in points]
    a.plot(y, x)
    a.plot(y[0], x[0], "o")
    a.set(xlabel="y, left (m)", ylabel="x, forward (m)", title=f"{args.shape}, from above", aspect="equal")
    a.invert_xaxis()
    b.plot([k * DT for k in range(len(points) - 1)],
           [math.dist(p[:3], q[:3]) / DT for p, q in zip(points, points[1:])])
    b.set(xlabel="time (s)", ylabel="speed (m/s)")
    for ax in (a, b):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(args.plot, dpi=150)
    print(f"drawing: {args.plot}")


# ---- flight

def fly(points, args):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Point
    from pairs_msgs.msg import ControlManagerDiagnostics, Float64Stamped, Reference
    from pairs_msgs.srv import TrajectoryReferenceSrv
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # Ctrl-C must still be able to call hover
    node = rclpy.create_node("fly_trajectory")
    manager, origin = f"/{args.uav}/control_manager", f"{args.uav}/local_origin"
    newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    last = {}                                                      # newest message of a topic and its arrival time

    def listen(key, kind, topic):
        node.create_subscription(kind, topic, lambda m: last.update({key: (time.monotonic(), m)}), newest)

    listen("pairs", ControlManagerDiagnostics, f"{manager}/diagnostics")
    listen("height", Float64Stamped, f"/{args.uav}/estimation_manager/height_agl")
    frames = Buffer()
    TransformListener(frames, node)
    if not args.no_vio:
        listen("bridge", DiagnosticArray, args.bridge)

    def problem():
        """Why the vehicle must not follow the path now, or an empty string."""
        now = time.monotonic()
        if "pairs" not in last or now - last["pairs"][0] > 2:
            return f"no message on {manager}/diagnostics"
        if not last["pairs"][1].flying_normally:
            return "pairs is not in normal flight (on the ground, landing, or the pilot took over)"
        if not args.no_vio:
            if "bridge" not in last or now - last["bridge"][0] > 3:
                return f"no status from the bridge on {args.bridge}"
            state = {v.key: v.value for v in last["bridge"][1].status[0].values}.get("state", "unknown")
            if state != "sending":
                return f"the bridge is at {state}"
        return ""

    def ready():
        """Fresh messages and no problem within 5 s."""
        end = time.monotonic() + 5
        while problem():
            if time.monotonic() > end:
                raise Abort(problem())
            rclpy.spin_once(node, timeout_sec=0.1)

    def check_origin():
        """local_origin must be on the floor. It is not if the core started while somebody carried the vehicle."""
        end = time.monotonic() + 5
        while "height" not in last or not frames.can_transform(origin, f"{args.uav}/fcu", Time()):
            if time.monotonic() > end:
                raise Abort(f"no height over the floor, or no frame {origin}")
            rclpy.spin_once(node, timeout_sec=0.1)
        here = frames.lookup_transform(origin, f"{args.uav}/fcu", Time()).transform.translation
        floor = here.z - last["height"][1].value
        print(f"vehicle at x {here.x:.2f}, y {here.y:.2f}, z {here.z:.2f} in local_origin, floor at z {floor:.2f}")
        if abs(floor) > 0.4:
            raise Abort("local_origin is not on the floor. Land, then start the pairs core again on the take-off spot")

    def wait(done, timeout):
        end = time.monotonic() + timeout
        while not done(last["pairs"][1].tracker_status):
            if time.monotonic() > end:
                return False
            rclpy.spin_once(node, timeout_sec=0.1)
            if problem():
                raise Abort(problem())
        return True

    def call(kind, name, request):
        client = node.create_client(kind, f"{manager}/{name}")
        if not client.wait_for_service(timeout_sec=5):
            raise Abort(f"no service {manager}/{name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        if not future.done():
            raise Abort(f"no answer from {name}")
        if not future.result().success:
            raise Abort(f"{name} refused: {future.result().message}")
        return future.result()

    for s in (signal.SIGTERM, signal.SIGHUP):                      # a closed terminal stops the path like Ctrl-C
        signal.signal(s, signal.default_int_handler)
    moving = False
    try:
        ready()
        check_origin()
        request = TrajectoryReferenceSrv.Request()
        request.trajectory.header.frame_id = origin
        request.trajectory.use_heading = args.heading != "keep"
        request.trajectory.dt = DT
        request.trajectory.points = [Reference(position=Point(x=p[0], y=p[1], z=p[2]), heading=p[3]) for p in points]
        if call(TrajectoryReferenceSrv, "trajectory_reference", request).modified:
            raise Abort("the path leaves the safety box of world_config.yaml, so it was not flown")
        print("pairs accepted the path, it is inside the safety box")
        if not args.yes and input(f"Pilot ready to take over with SB up. Fly the {args.shape}? [y/N] ").lower() != "y":
            raise Abort("not confirmed")
        ready()

        moving = True
        call(Trigger, "goto_trajectory_start", Trigger.Request())
        wait(lambda s: s.have_goal, 2)
        if not wait(lambda s: not s.have_goal, 60):
            raise Abort("the start point was not reached in 60 s")
        call(Trigger, "start_trajectory_tracking", Trigger.Request())
        if not wait(lambda s: s.tracking_trajectory, 3):
            raise Abort("pairs did not start the path")
        start, duration = time.monotonic(), (len(points) - 1) * DT
        if not wait(lambda s: not s.tracking_trajectory, duration + 10):
            raise Abort("the path did not end in time")
        if time.monotonic() - start < 0.9 * duration:
            moving = False                                         # do not cancel what the other command does
            raise Abort("another command ended the path early")
        print("path done, the vehicle hovers above the take-off spot")
        return 0
    except (Exception, KeyboardInterrupt) as e:
        reason = str(e) or type(e).__name__
        say(f"\nSTOPPED: {reason}")
        if "bridge" in reason or moving and "no message" in reason:
            say("PILOT, take over now. SB up, and SA to Altitude")
        if moving and last["pairs"][1].flying_normally:
            try:
                call(Trigger, "hover", Trigger.Request())
                say("pairs stops the vehicle and hovers")
            except Abort as e2:
                say(f"hover not confirmed, {e2}. PILOT, take over now")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("shape", choices=SHAPES)
    p.add_argument("--size", type=float, default=3.0, help="side of the square that holds the path, m (default 3)")
    p.add_argument("--height", type=float, default=1.0, help="flight height, m (default 1)")
    p.add_argument("--speed", type=float, default=0.4, help="cruise speed, m/s (default 0.4)")
    p.add_argument("--laps", type=int, default=1)
    p.add_argument("--heading", choices=("keep", "path", "center"), default="keep",
                   help="keep the nose as it is (default), along the path, or to the center")
    p.add_argument("--climb", type=float, default=0.5, help="height gain of the helix, m (default 0.5)")
    p.add_argument("--uav", default="uav1")
    p.add_argument("--dry-run", action="store_true", help="print the numbers only")
    p.add_argument("--plot", metavar="FILE", help="draw the path into an image and do not fly")
    p.add_argument("--yes", action="store_true", help="do not ask, for the simulator")
    p.add_argument("--bridge", default="/ucslam/px4_bridge/status", metavar="TOPIC",
                   help="status of the vision bridge (default UC-SLAM's), /mocap_bridge/status for OptiTrack")
    p.add_argument("--no-vio", action="store_true", help="do not need a vision bridge, for the simulator")
    args = p.parse_args()
    if min(args.size, args.height, args.speed, args.laps, args.climb) <= 0:
        p.error("--size, --height, --speed, --laps and --climb must be positive")

    path = route(args)
    psi = headings(path, args.heading)
    points = sample(path, psi, times(path, psi, args.speed))
    top = peaks(points)

    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    print(f"{args.shape}: {length:.1f} m in {(len(points) - 1) * DT:.0f} s, peak "
          + ", ".join(f"{v:.2f} {u}" for u, v in top.items()))
    print("local_origin: " + ", ".join(f"{n} {min(c):.2f} to {max(c):.2f}" for n, c in zip("xyz", zip(*path)))
          + " m")
    over = [f"{top[u]:.2f} {u} is above {limit} {u}" for u, limit in PAIRS_SLOW.items() if top[u] > limit]
    if over:
        sys.exit("refused: " + ", ".join(over) + ", the slow limit of pairs. Use a lower --speed")
    if args.plot:
        draw(points, args)
    if args.plot or args.dry_run:
        return 0
    return fly(points, args)


if __name__ == "__main__":
    sys.exit(main())
