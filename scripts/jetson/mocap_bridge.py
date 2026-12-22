#!/usr/bin/env python3
"""OptiTrack to PX4. The OptiTrack pose of the vehicle becomes the vision input of PX4, for flights without UC-SLAM.
The procedure is in runUAV.md, section 23.6.

Reads the rigid body pose of vrpn_mocap (geometry_msgs/PoseStamped) and sends at most --rate poses per second to
MAVROS as nav_msgs/Odometry, frame odom (ENU) and child base_link (FLU), on the topic the UC-SLAM bridge uses. It sends
nothing while the pose is lost, frozen or jumps, so PX4 stops vision fusion instead of flying on a wrong pose. The
status on /mocap_bridge/status has the key state, which is "sending" only while poses go out, and the pose in x, y, z
and yaw for the axis check. fly_trajectory.py --bridge /mocap_bridge/status checks it.

    python3 mocap_bridge.py                       # rigid body x500, Motive streams Z up
    python3 mocap_bridge.py --up y                # Motive streams Y up
    python3 mocap_bridge.py --test                # checks of the logic, no ROS needed

Make the rigid body in Motive with the vehicle level and its nose along Motive +X. Then its axes are x forward, y left
and z up, and the pose needs no mount.
"""

import argparse
import math
import sys

FROZEN_S = 0.25     # the same pose for this long: Motive lost the body and repeats its last pose
LOST_S = 0.2        # no pose for this long
SETTLE_S = 0.5      # consistent poses needed before sending, at the start and after a hold
MAX_SPEED = 3.0     # m/s between two poses, more is a jump (for example a marker swap in Motive)
MAX_RATE = 6.0      # rad/s between two poses
MIN_DT = 0.01       # s, the least time step of the jump check. vrpn_mocap stamps a pose when it handles it, so the
                    # poses of one of its loops carry almost the same stamp
Y_UP = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)   # w, x, y, z of +90 deg about x, from Motive Y up to Z up


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def z_up(p, q, up):
    """Position and quaternion (w, x, y, z) in a Z-up frame. A Y-up stream turns by +90 deg about x, world and body."""
    if up == "z":
        return tuple(p), tuple(q)
    c, ci = Y_UP, (Y_UP[0], -Y_UP[1], -Y_UP[2], -Y_UP[3])
    return (p[0], -p[2], p[1]), qmul(qmul(c, q), ci)


def angle(a, b):
    """Rotation angle between two unit quaternions, rad."""
    return 2 * math.acos(min(1.0, abs(sum(x * y for x, y in zip(a, b)))))


def yaw(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Gate:
    """Decides which poses go to PX4. Times in seconds. No ROS inside, so --test runs anywhere."""

    def __init__(self, rate):
        self.period = 1.0 / rate
        self.state = "waiting for poses"
        self.last = None            # stamp, position and quaternion of the newest valid pose
        self.same_since = None      # receive time of the first repeat of the newest pose
        self.good_since = None      # receive time since the poses are consistent
        self.seen = None            # receive time of the newest pose
        self.sent_stamp = None
        self.n = dict(received=0, sent=0, invalid=0, old=0, jumps=0, frozen=0, lost=0)

    def hold(self, why):
        if self.state != f"hold: {why}":
            self.n["jumps" if why == "jump" else why] += 1
        self.state, self.good_since = f"hold: {why}", None

    def pose(self, stamp, p, q, now):
        """A pose from OptiTrack, q as (w, x, y, z). Returns the unit quaternion when the pose goes to PX4, else
        None."""
        self.n["received"] += 1
        self.seen = now
        norm = math.sqrt(sum(v * v for v in q))
        if not all(math.isfinite(v) for v in (stamp, *p, *q)) or norm < 0.5:
            self.n["invalid"] += 1
            return None
        q = tuple(v / norm for v in q)
        last = self.last
        if last and tuple(p) == last[1] and q == last[2]:
            self.same_since = self.same_since or now
            if now - self.same_since > FROZEN_S:
                self.hold("frozen")
            return None
        self.same_since = None
        if last and stamp <= last[0]:
            self.n["old"] += 1
            return None
        self.last = (stamp, tuple(p), q)
        if last and stamp - last[0] < 0.5:
            dt = max(stamp - last[0], MIN_DT)
            if math.dist(p, last[1]) > MAX_SPEED * dt + 0.01 or angle(q, last[2]) > MAX_RATE * dt + 0.02:
                self.hold("jump")
                return None
        if self.good_since is None:
            self.good_since = now
        if now - self.good_since < SETTLE_S:
            if not self.state.startswith("hold"):
                self.state = "settling"
            return None
        self.state = "sending"
        if self.sent_stamp is not None and stamp - self.sent_stamp < self.period - 1e-6:
            return None
        self.sent_stamp = stamp
        self.n["sent"] += 1
        return q

    def tick(self, now):
        """Called often. A pose that stopped coming is lost."""
        if self.seen is not None and now - self.seen > LOST_S:
            self.hold("lost")


def selftest():
    """Checks of the frame change and the gate, without ROS."""
    ok = []

    def check(name, cond):
        ok.append(bool(cond))
        print(("PASS " if cond else "FAIL ") + name)

    close = lambda a, b: all(abs(u - v) < 1e-9 for u, v in zip(a, b))  # noqa: E731
    yaw90 = (math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0)     # Y up: +90 deg about the up axis y
    p, q = z_up((1.0, 2.0, 3.0), yaw90, "y")
    check("Y up: x stays, height y becomes z, Motive z becomes -y", close(p, (1.0, -3.0, 2.0)))
    check("Y up: a turn left about the up axis becomes yaw +90 deg", abs(math.degrees(yaw(q)) - 90) < 1e-9)
    check("Z up: unchanged", z_up((1, 2, 3), (1, 0, 0, 0), "z") == ((1, 2, 3), (1, 0, 0, 0)))
    level = z_up((0, 0, 0), (1, 0, 0, 0), "y")[1]
    check("Y up: the body made level stays level", angle(level, (1, 0, 0, 0)) < 1e-9)

    g, t, sent, ident = Gate(50.0), 0.0, 0, (1.0, 0.0, 0.0, 0.0)

    def feed(seconds, rate=120.0, speed=0.4, start=None, jump=0.0):
        nonlocal t, sent
        x0 = g.last[1][0] if g.last and start is None else (start or 0.0)
        count = 0
        for k in range(int(seconds * rate)):
            t += 1 / rate
            x = x0 + jump + speed * (k + 1) / rate
            if g.pose(t, (x, 0.0, 1.0), ident, t) is not None:
                count += 1
            g.tick(t)
        sent += count
        return count

    feed(0.4)
    check("settling for the first 0.5 s, nothing sent", g.state == "settling" and sent == 0)
    n = feed(2.0)
    check(f"sending at most 50 Hz from a 120 Hz stream ({n / 2:.0f} Hz)", g.state == "sending" and 35 <= n / 2 <= 50)
    feed(0.05, jump=0.5)
    check("a 0.5 m step is a jump and holds", g.state == "hold: jump")
    n = feed(0.4)
    check("no pose sent within 0.5 s after the jump", n == 0 and g.state == "hold: jump")
    n = feed(0.6)
    check("sending again after 0.5 s of consistent poses", n > 0 and g.state == "sending")
    for k in range(60):                                          # Motive repeats the last pose
        t += 1 / 120
        g.pose(t, g.last[1], g.last[2], t)
        g.tick(t)
    check("a repeated pose for 0.5 s is frozen", g.state == "hold: frozen")
    feed(1.0)
    t += 0.3
    g.tick(t)
    check("no pose for 0.3 s is lost", g.state == "hold: lost")
    feed(0.6)
    jumps = g.n["jumps"]
    for k in range(60):                                          # vrpn_mocap handles two poses in one loop
        t += 1 / 60
        x = g.last[1][0]
        for s, dx in ((t, 2.0 / 120), (t + 1e-5, 4.0 / 120)):    # 2 m/s at 120 Hz, stamps 10 us apart
            g.pose(s, (x + dx, 0.0, 1.0), ident, s)
        g.tick(t)
    check("two poses of one loop at 2 m/s are no jump", g.n["jumps"] == jumps and g.state == "sending")
    t += 1 / 60
    x = g.last[1][0]
    g.pose(t, (x + 0.008, 0.0, 1.0), ident, t)
    g.pose(t + 1e-5, (x + 0.058, 0.0, 1.0), ident, t + 1e-5)
    check("a 5 cm step between two poses of one loop is a jump", g.state == "hold: jump")
    check("bad quaternion refused", g.pose(t + 0.01, (0, 0, 1), (0, 0, 0, 0), t + 0.01) is None
          and g.n["invalid"] == 1)
    check("old stamp refused", g.pose(g.last[0] - 0.1, (9, 9, 9), ident, t + 0.02) is None and g.n["old"] == 1)
    print(f"{sum(ok)}/{len(ok)} PASS")
    return 0 if all(ok) else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--topic", default="/vrpn_mocap/x500/pose", help="OptiTrack pose (default /vrpn_mocap/x500/pose)")
    p.add_argument("--up", choices=("z", "y"), default="z", help="up axis of the Motive stream (default z)")
    p.add_argument("--out", default="/uav1/mavros/odometry/out", help="MAVROS odometry input")
    p.add_argument("--rate", type=float, default=50.0, help="at most this many poses per second to PX4 (default 50)")
    p.add_argument("--test", action="store_true", help="run the checks of the logic and exit")
    args, ros_args = p.parse_known_args()
    if args.test:
        return selftest()

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = rclpy.create_node("mocap_bridge")
    gate, nan = Gate(args.rate), float("nan")
    now = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731
    out = node.create_publisher(Odometry, args.out, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    status = node.create_publisher(DiagnosticArray, "~/status", 10)
    counts, window = [], [now(), gate.n["received"], gate.n["sent"]]

    def on_pose(msg):
        o, pp = msg.pose.orientation, msg.pose.position
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        p, q = z_up((pp.x, pp.y, pp.z), (o.w, o.x, o.y, o.z), args.up)
        q = gate.pose(stamp, p, q, now())
        if q is None:
            return
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = msg.header.stamp, "odom", "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = p
        m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y, \
            m.pose.pose.orientation.z = q
        m.pose.covariance = [1e-4 if i % 7 == 0 else 0.0 for i in range(36)]
        m.twist.twist.linear.x = m.twist.twist.linear.y = m.twist.twist.linear.z = nan    # PX4 ignores NaN velocity
        m.twist.twist.angular.x = m.twist.twist.angular.y = m.twist.twist.angular.z = nan
        out.publish(m)

    def on_timer():
        t = now()
        gate.tick(t)
        if t - window[0] >= 1.0:
            span = t - window[0]
            counts[:] = [(gate.n["received"] - window[1]) / span, (gate.n["sent"] - window[2]) / span]
            window[:] = [t, gate.n["received"], gate.n["sent"]]
        s = DiagnosticStatus(name="mocap_bridge", hardware_id="optitrack", message=gate.state)
        s.level = DiagnosticStatus.OK if gate.state == "sending" else DiagnosticStatus.WARN
        values = [("state", gate.state)] + [(k, str(v)) for k, v in gate.n.items()]
        if counts:
            values += [("rate_in_hz", "%.1f" % counts[0]), ("rate_out_hz", "%.1f" % counts[1])]
        if gate.last:
            values += [(k, "%.3f" % v) for k, v in zip("xyz", gate.last[1])]
            values.append(("yaw_deg", "%.1f" % math.degrees(yaw(gate.last[2]))))
        s.values = [KeyValue(key=k, value=v) for k, v in values]
        a = DiagnosticArray()
        a.header.stamp = node.get_clock().now().to_msg()
        a.status.append(s)
        status.publish(a)
        if gate.state != on_timer.state:
            node.get_logger().info(f"state {gate.state}")
            on_timer.state = gate.state

    on_timer.state = None
    best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)   # takes reliable publishers too
    node.create_subscription(PoseStamped, args.topic, on_pose, best_effort)
    node.create_timer(0.05, on_timer)
    node.get_logger().info(f"{args.topic} (Motive {args.up.upper()} up) -> {args.out}, at most {args.rate:.0f} Hz")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
