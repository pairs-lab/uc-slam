#!/usr/bin/env python3
"""Fly the test paths of fly_trajectory.py in the PX4 simulator, on PX4 alone without pairs. See runUAV.md 23.5.

Start the simulator of section 5.7, run this script, then arm. Two seconds later the vehicle climbs to --height, flies
the path in Offboard mode and lands on the take-off spot. The path frame is the one of fly_trajectory.py, x where the
nose points when you arm, y to its left and z up.

    python3 fly_px4_sim.py circle
    python3 fly_px4_sim.py infinity --laps 2 --log infinity.csv

A mode button, Land or Emergency Stop ends the script at once, and you fly. Ctrl-C makes the vehicle hover (Hold).
The script refuses a vehicle that is not the PX4 simulator. It needs nothing beyond Python 3.

In the Gazebo window the camera stops following the vehicle and stays behind the take-off spot, over a 1 m grid,
with the path drawn as orange dots. --gz "" leaves the window as it is.
"""

import argparse
import math
import re
import shlex
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

import fly_trajectory as ft

# MAVLink 2, only the messages used here. Message id: fields in the order they are sent, checksum seed
MSG = {0: ("<IBBBBB", 50),         # HEARTBEAT
       20: ("<hBB16s", 214),       # PARAM_REQUEST_READ
       22: ("<fHH16sB", 220),      # PARAM_VALUE
       30: ("<Iffffff", 39),       # ATTITUDE
       32: ("<Iffffff", 185),      # LOCAL_POSITION_NED
       76: ("<7fHBBB", 152),       # COMMAND_LONG
       84: ("<I11fHBBB", 143),     # SET_POSITION_TARGET_LOCAL_NED
       253: ("<B50s", 83)}         # STATUSTEXT
MODES = {1: "Manual", 2: "Altitude", 3: "Position", 5: "Acro", 6: "Offboard", 7: "Stabilized"}
AUTO = {2: "Takeoff", 3: "Hold", 4: "Mission", 5: "Return", 6: "Land", 9: "Precision land"}
OFFBOARD, HOLD, LAND = (6, 0), (4, 3), (4, 6)  # PX4 main and sub mode
SIM_ONLY = b"SIM_GZ_EC_FUNC1"                   # a parameter that only the Gazebo simulator has
HOVER = round(2 / ft.DT)                        # 2 s at rest after the path


def name(mode):
    return "no mode yet" if mode is None else AUTO.get(mode[1], "Auto") if mode[0] == 4 else MODES.get(mode[0], "?")


def x25(data):
    c = 0xFFFF
    for b in data:
        t = (b ^ c) & 0xFF
        t ^= (t << 4) & 0xFF
        c = (c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
    return c


class PX4:
    """The simulated vehicle, over the UDP port its offboard link sends to."""

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.01)
        self.peer = self.target = self.mode = self.pos = self.yaw = None
        self.seq, self.seen, self.ms, self.armed, self.params = 0, time.monotonic(), 0, False, {}

    def send(self, mid, *fields):
        fmt, seed = MSG[mid]
        body = struct.pack(fmt, *fields)
        head = bytes([len(body), 0, 0, self.seq, 245, 191, mid & 255, mid >> 8 & 255, mid >> 16])
        self.seq = (self.seq + 1) & 255
        self.sock.sendto(b"\xfd" + head + body + x25(head + body + bytes([seed])).to_bytes(2, "little"), self.peer)

    def command(self, cmd, *p):
        self.send(76, *p, *[0.0] * (7 - len(p)), cmd, self.target, 1, 0)

    def set_mode(self, mode):
        self.command(176, 1, *mode)

    def setpoint(self, ned, vel, acc, yaw):
        """Position and heading, with the velocity and the acceleration as feed-forward."""
        self.send(84, 0, *ned, *vel, *acc, yaw, 0, 0x800, self.target, 1, 1)

    def update(self):
        """Read one packet, waiting at most 10 ms."""
        try:
            data, peer = self.sock.recvfrom(65536)
        except socket.timeout:
            return
        i = 0
        while i + 8 <= len(data):
            if data[i] == 0xFD:                                    # MAVLink 2
                n, start, sysid, compid = data[i + 1], i + 10, data[i + 5], data[i + 6]
                mid, end = int.from_bytes(data[i + 7:i + 10], "little"), i + 12 + n + (13 if data[i + 2] & 1 else 0)
            elif data[i] == 0xFE:                                  # MAVLink 1
                n, start, sysid, compid, mid = data[i + 1], i + 6, data[i + 3], data[i + 4], data[i + 5]
                end = start + n + 2
            else:
                i += 1
                continue
            if mid in MSG and end <= len(data):
                fmt, seed = MSG[mid]
                check = int.from_bytes(data[start + n:start + n + 2], "little")
                if x25(data[i + 1:start + n] + bytes([seed])) != check:
                    i += 1
                    continue
                size = struct.calcsize(fmt)
                body = data[start:start + n].ljust(size, b"\0")[:size]       # MAVLink 2 cuts trailing zeros
                self.handle(sysid, compid, mid, struct.unpack(fmt, body), peer)
            i = end

    def handle(self, sysid, compid, mid, f, peer):
        if mid == 0 and compid == 1 and f[2] == 12 and self.target in (None, sysid):     # the PX4 autopilot
            self.target, self.peer, self.seen = sysid, peer, time.monotonic()
            self.armed, self.mode = bool(f[3] & 128), (f[0] >> 16 & 255, f[0] >> 24)
        if sysid != self.target:
            return
        if mid == 32:
            self.ms, self.pos = f[0], f[1:4]
        elif mid == 30:
            self.yaw = f[3]
        elif mid == 22:
            self.params[f[3].rstrip(b"\0")] = f[0]
        elif mid == 253 and f[0] <= 4:                             # warnings and worse
            ft.say("PX4: " + f[1].rstrip(b"\0").decode(errors="replace"))


# ---- the flight in the path frame, and PX4 local NED (x north, y east, z down)

def plan(args):
    """Points (x, y, z, heading) every DT. The climb, then the path with a turn to its first heading and a hover at the
    end. Also the length of the path."""
    path = ft.route(args)
    psi = ft.headings(path, args.heading)
    route = ft.sample(path, psi, ft.times(path, psi, args.speed))
    n = math.ceil(args.height / ft.STEP)
    up = [(0.0, 0.0, args.height * k / n) for k in range(n + 1)]
    climb = ft.sample(up, [0.0] * len(up), ft.times(up, [0.0] * len(up), args.speed))
    turn = math.ceil(abs(route[0][3]) / ft.YAW_RATE / ft.DT)
    first = [(*route[0][:3], route[0][3] * k / turn) for k in range(turn)]
    return climb, first + route + [route[-1]] * HOVER, sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def at(points, tau):
    """Point, velocity and acceleration of the plan tau seconds after its start."""
    k = min(int(max(tau, 0) / ft.DT), len(points) - 1)
    f = min(max(tau, 0) / ft.DT - k, 1.0)

    def vel(i):                                    # on the step from point i to i + 1, at rest after the end
        i = max(i, 0)
        if i >= len(points) - 1:
            return (0.0,) * 3
        return tuple((q - p) / ft.DT for p, q in zip(points[i][:3], points[i + 1][:3]))

    if k == len(points) - 1:
        return points[-1], (0.0,) * 3, (0.0,) * 3
    a, b = points[k], points[k + 1]
    acc = tuple((q - p) / (2 * ft.DT) for p, q in zip(vel(k - 1), vel(k + 1)))
    return (*ft.lerp(a[:3], b[:3], f), a[3] + f * ft.wrap(b[3] - a[3])), vel(k), acc


def ned(p, o):
    """Path point (x forward, y left, z up) in local NED, for the take-off pose o = (north, east, down, yaw)."""
    c, s = math.cos(o[3]), math.sin(o[3])
    return o[0] + c * p[0] + s * p[1], o[1] + s * p[0] - c * p[1], o[2] - p[2]


def flu(q, o):
    """Local NED back to the path frame."""
    c, s, dn, de = math.cos(o[3]), math.sin(o[3]), q[0] - o[0], q[1] - o[1]
    return c * dn + s * de, s * dn - c * de, o[2] - q[2]


# ---- the Gazebo window (x east, y north, z up)

def world(points, pose):
    """Path points in the Gazebo world, for the model pose (x, y, z, yaw) at the take-off spot."""
    c, s = math.cos(pose[3]), math.sin(pose[3])
    return [(pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1], pose[2] + p[2]) for p in points]


def model_pose(text):
    """Position and yaw from the output of gz model -p."""
    nums = [g.split() for g in re.findall(r"\[([-+.\deE ]+)\]", text.split("Pose", 1)[1])]
    (x, y, z), (_, _, yaw) = [[float(v) for v in n] for n in nums if len(n) == 3][:2]
    return x, y, z, yaw


def show(gz, instance, points, size, height):
    """Camera behind the take-off spot, a 1 m grid and the path as orange dots. Runs beside the flight."""
    def run(*a):
        r = subprocess.run(gz + list(a), capture_output=True, text=True, timeout=10)
        if r.returncode:
            raise RuntimeError((r.stderr.strip().splitlines() or [f"exit {r.returncode}"])[-1])
        if "timed out" in r.stdout + r.stderr:                    # gz still exits with 0
            raise RuntimeError("no answer from Gazebo to gz " + " ".join(a[:3]))
        return r.stdout

    def call(service, kind, req, reply="Boolean"):
        out = run("service", "-s", service, "--reqtype", "gz.msgs." + kind, "--reptype", "gz.msgs." + reply,
                  "--timeout", "3000", "--req", req)
        if reply == "Boolean" and "data: true" not in out:
            raise RuntimeError(f"{service} refused")

    def xyz(p):
        return "{x: %.3f, y: %.3f, z: %.3f}" % tuple(p)

    def paint(r, g, b):
        c = "{r: %.2f, g: %.2f, b: %.2f, a: 1}" % (r, g, b)
        return f"material: {{ambient: {c}, diffuse: {c}, emissive: {c}}}"

    try:
        names = re.findall(r"^\s*- (\S+)$", run("model", "--list"), re.M)
        mine = [n for n in names if n.endswith(f"_{instance}")]
        if len(mine) != 1:
            raise RuntimeError(f"no vehicle ending in _{instance} among {', '.join(names) or 'no models'}")
        x, y, z, yaw = pose = model_pose(run("model", "-m", mine[0], "-p"))
        back, up = 1.3 * size, 1.2 * size                          # look at the flight height from behind
        pitch, cy, sy = math.atan2(up - height, back), math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cam = (x - back * math.cos(yaw), y - back * math.sin(yaw), z + up)
        call("/gui/follow", "StringMsg", 'data: ""')
        call("/gui/move_to/pose", "GUICamera", f"pose: {{position: {xyz(cam)}, orientation: "
             f"{{w: {cy * cp:.4f}, x: {-sy * sp:.4f}, y: {cy * sp:.4f}, z: {sy * cp:.4f}}}}}")
        n, lines = math.ceil(size / 2) + 1, []
        for m in range(-n, n + 1):
            lines += [(m, -n, 0), (m, n, 0), (-n, m, 0), (n, m, 0)]
        call("/marker", "Marker", f'ns: "grid", id: 1, type: LINE_LIST, {paint(.3, .3, .3)}, '
             + ", ".join("point: " + xyz(p) for p in world(lines, (x, y, z + 0.03, yaw))), "Empty")
        gap, dots = max(0.12, sum(math.dist(a[:3], b[:3]) for a, b in zip(points, points[1:])) / 300), []
        for p in world(points, pose):                              # at most 300 dots, a gz argument has a limit
            if not dots or math.dist(p, dots[-1]) >= gap:
                dots.append(p)
        call("/marker", "Marker", 'action: DELETE_ALL, ns: "path"', "Empty")
        call("/marker_array", "Marker_V", " ".join(
            f'marker: {{action: ADD_MODIFY, ns: "path", id: {k + 1}, type: SPHERE, pose: {{position: {xyz(p)}}}, '
            f'scale: {{x: 0.07, y: 0.07, z: 0.07}}, {paint(.96, .45, .19)}}}' for k, p in enumerate(dots)))
        ft.say("Gazebo: the camera stays behind the take-off spot, the path shows as orange dots")
    except (OSError, subprocess.SubprocessError, RuntimeError, ValueError, IndexError) as e:
        ft.say(f"Gazebo view not set, {e}. The flight does not need it")


def fly(climb, path, args):
    px4, sent, o, phase, log = PX4(args.port), [0.0, None], None, "connect", None

    def tick(sp):
        """Read PX4, and send the setpoint (position, velocity, acceleration, yaw) every 50 ms."""
        px4.update()
        if time.monotonic() - px4.seen > 3:
            raise ft.Abort("no heartbeat from PX4 for 3 s")
        if sp and time.monotonic() - sent[0] >= 0.05:
            px4.setpoint(*sp)
            sent[:] = time.monotonic(), sp

    def target(points, tau):
        p, v, a = at(points, tau)
        flat = (0, 0, 0, o[3])
        return ned(p, o), ned(v, flat), ned(a, flat), ft.wrap(o[3] - p[3])

    def flying():
        if not px4.armed:
            raise ft.Abort("disarmed in the air")
        if px4.mode != OFFBOARD:
            raise ft.Abort(f"{name(px4.mode)}, from you or a PX4 failsafe. The script stops, you fly")

    def switch(mode, sp):
        """Ask for mode until PX4 shows it, and keep the setpoints coming. A mode change by somebody else ends it."""
        end, asked, before = time.monotonic() + 3, 0.0, px4.mode
        while px4.mode != mode:
            if not px4.armed:
                raise ft.Abort("disarmed")
            if px4.mode != before:
                raise ft.Abort(f"{name(px4.mode)}, from you or a PX4 failsafe. The script stops, you fly")
            if time.monotonic() > end:
                raise ft.Abort(f"PX4 did not switch to {name(mode)}")
            if time.monotonic() - asked > 0.5:
                px4.set_mode(mode)
                asked = time.monotonic()
            tick(sp)

    def follow(points, t_log):
        """Fly the points on the clock of the vehicle. Returns the largest distance to the plan."""
        t0, worst, ms, total = px4.ms, 0.0, None, (len(points) - 1) * ft.DT
        while True:
            flying()
            tau = (px4.ms - t0) / 1000
            sp = target(points, tau)
            if px4.ms != ms:                                       # a new position
                ms, worst = px4.ms, max(worst, math.dist(px4.pos, sp[0]))
                if log:
                    plan_now = at(points, tau)[0]
                    row = ((px4.ms - t_log) / 1000, *plan_now, *flu(px4.pos, o), ft.wrap(o[3] - px4.yaw))
                    log.write(",".join(f"{v:.3f}" for v in row) + "\n")
            if tau > total:
                return worst
            tick(sp)

    for s in (signal.SIGTERM, signal.SIGHUP):                      # a closed terminal stops like Ctrl-C
        signal.signal(s, signal.default_int_handler)
    try:
        ft.say(f"waiting for the simulator on UDP port {args.port}")
        end = time.monotonic() + 30
        while px4.pos is None or px4.yaw is None:
            if time.monotonic() > end:
                raise ft.Abort("no PX4 on this port. Is the simulator of runUAV.md 5.7 running?")
            px4.update()
        for mid, hz in ((0, 5), (30, 30), (32, 30)):              # heartbeat, attitude, position
            px4.command(511, mid, 1e6 / hz)
        end, asked = time.monotonic() + 3, 0.0
        while SIM_ONLY not in px4.params:
            if time.monotonic() > end:
                raise ft.Abort("this is not the PX4 simulator. The script flies only there")
            if time.monotonic() - asked > 0.5:
                px4.send(20, -1, px4.target, 1, SIM_ONLY)
                asked = time.monotonic()
            tick(None)
        if px4.armed:
            raise ft.Abort("the vehicle is armed. Land and disarm, the path starts on the ground")
        if args.gz:
            threading.Thread(target=show, daemon=True, args=(shlex.split(args.gz), px4.target - 1, climb + path,
                                                             args.size, args.height)).start()
        ft.say(f"simulator found, vehicle {px4.target} in {name(px4.mode)}.\n"
               f"Arm now. 2 s later it climbs to {args.height:.1f} m, flies the {args.shape} and lands here.\n"
               "In the climb move the left stick slowly to the middle, in about 3 s. A fast stick move takes over.\n"
               "SA takes over, SD lands, SF stops the motors, Ctrl-C hovers.")
        phase = "arm"
        while not px4.armed:
            tick((px4.pos, (0.0,) * 3, (0.0,) * 3, px4.yaw))
        o, end, mode0 = (*px4.pos, px4.yaw), time.monotonic() + 2, px4.mode
        ft.say("armed, let go of the sticks")
        while time.monotonic() < end:                              # PX4 takes the release of a stick for a takeover
            if not px4.armed or px4.mode != mode0:
                raise ft.Abort(f"{'disarmed' if not px4.armed else name(px4.mode)} before the start")
            tick((o[:3], (0.0,) * 3, (0.0,) * 3, o[3]))
        phase = "offboard"
        log = open(args.log, "w") if args.log else None
        if log:
            log.write("t,x_plan,y_plan,z_plan,heading_plan,x,y,z,heading\n")
        switch(OFFBOARD, target(climb, 0))
        ft.say(f"Offboard, climbing to {args.height:.1f} m")
        t_log = px4.ms
        follow(climb, t_log)
        top, end, since = target(climb, 1e9), time.monotonic() + 15, None
        while since is None or px4.ms - since < 1000:              # PX4 takes a few seconds to settle after take-off
            flying()
            if math.dist(px4.pos, top[0]) > 0.1:
                since = None
            elif since is None:
                since = px4.ms
            if time.monotonic() > end:
                ft.say(f"still {math.dist(px4.pos, top[0]):.2f} m from the start point after 15 s, starting anyway")
                break
            tick(top)
        ft.say(f"{args.shape} started")
        worst = follow(path, t_log)
        phase = "land"
        switch(LAND, target(path, 1e9))
        ft.say(f"{args.shape} done, landing. Largest distance to the path {worst:.2f} m")
        end = time.monotonic() + 60
        while px4.armed:
            if px4.mode != LAND:
                raise ft.Abort(f"{name(px4.mode)} during the landing. The script stops, you fly")
            if time.monotonic() > end:
                raise ft.Abort("still armed 60 s after the start of the landing")
            tick(None)
        ft.say(f"landed and disarmed, {math.dist(px4.pos[:2], o[:2]):.2f} m from the take-off spot")
        back, end, asked = mode0 if mode0 != OFFBOARD else (3, 0), time.monotonic() + 2, 0.0
        while time.monotonic() < end and px4.mode != back:        # PX4 goes back to Offboard after the landing
            if time.monotonic() - asked > 0.5:
                px4.set_mode(back)
                asked = time.monotonic()
            tick(None)
        ft.say(f"back in {name(px4.mode)}")
        return 0
    except (ft.Abort, KeyboardInterrupt) as e:
        ft.say(f"\nSTOPPED: {str(e) or 'Ctrl-C'}")
        if isinstance(e, KeyboardInterrupt) and phase == "offboard" and px4.armed and px4.mode == OFFBOARD:
            try:
                switch(HOLD, sent[1])
                ft.say("the vehicle hovers in Hold. SD lands, or fly it yourself")
            except (ft.Abort, KeyboardInterrupt) as e2:
                ft.say(f"Hold not confirmed, {str(e2) or 'Ctrl-C'}. Fly it yourself")
        elif phase == "land" and px4.armed and px4.mode == LAND:
            ft.say("PX4 goes on with the landing")
        return 1
    finally:
        if log:
            log.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("shape", choices=ft.SHAPES)
    p.add_argument("--size", type=float, default=3.0, help="side of the square that holds the path, m (default 3)")
    p.add_argument("--height", type=float, default=1.0, help="flight height, m (default 1)")
    p.add_argument("--speed", type=float, default=0.4, help="cruise speed, m/s (default 0.4)")
    p.add_argument("--laps", type=int, default=1)
    p.add_argument("--heading", choices=("keep", "path", "center"), default="keep",
                   help="keep the nose as it is (default), along the path, or to the center")
    p.add_argument("--climb", type=float, default=0.5, help="height gain of the helix, m (default 0.5)")
    p.add_argument("--port", type=int, default=14541, help="UDP port PX4 sends to, 14540 plus the -i of the simulator")
    p.add_argument("--log", metavar="FILE", help="write the planned and the flown path into a CSV file")
    p.add_argument("--gz", metavar="CMD", default="docker exec px4_sim gz",
                   help='runs gz in the simulator, for the Gazebo view (default "docker exec px4_sim gz"), "" for none')
    args = p.parse_args()
    if min(args.size, args.height, args.speed, args.laps, args.climb) <= 0:
        p.error("--size, --height, --speed, --laps and --climb must be positive")
    climb, path, length = plan(args)
    top = ft.peaks(climb + path)
    print(f"{args.shape}: {length:.1f} m in {(len(path) - 1) * ft.DT:.0f} s after a climb of "
          f"{(len(climb) - 1) * ft.DT:.0f} s, peak " + ", ".join(f"{v:.2f} {u}" for u, v in top.items()))
    over = [f"{top[u]:.2f} {u} is above {limit} {u}" for u, limit in ft.PAIRS_SLOW.items() if top[u] > limit]
    if over:
        sys.exit("refused: " + ", ".join(over) + ", the slow limit of pairs on the real vehicle. Use a lower --speed")
    return fly(climb, path, args)


if __name__ == "__main__":
    sys.exit(main())
