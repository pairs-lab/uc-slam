#!/usr/bin/env python3
"""Shows the D455 images side by side in one window while the camera runs, for example during a recording.

Started by ucslam_d455.launch.py view:=true. Each image shows its name and rate, in red when it stops. Press q or
Esc, or close the window, to stop the viewer only. The camera and the recording go on. It does not count AprilGrid
tags: the aruco detector of OpenCV 4.5 misses most Kalibr tags on a tilted board, so a count would mislead.

  ros2 run ucslam_ros d455_view.py --topics /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw
"""
import argparse
import collections
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image

WINDOW = "d455_view"
RED, WHITE = (0, 0, 255), (255, 255, 255)


def to_bgr(cv2, msg):
    """sensor_msgs/Image (mono8, rgb8 or bgr8) as a BGR uint8 array, or None for another encoding."""
    h, w = msg.height, msg.width
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, msg.step)
    if msg.encoding in ("mono8", "8UC1"):
        return cv2.cvtColor(np.ascontiguousarray(buf[:, :w]), cv2.COLOR_GRAY2BGR)
    if msg.encoding in ("rgb8", "bgr8"):
        img = np.ascontiguousarray(buf[:, :w * 3]).reshape(h, w, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img
    return None


class Viewer(Node):
    def __init__(self, topics):
        super().__init__("d455_view")
        self.lock = threading.Lock()
        self.latest = {t: None for t in topics}
        self.arrivals = {t: collections.deque(maxlen=120) for t in topics}
        for t in topics:
            self.create_subscription(Image, t, lambda m, t=t: self.on_image(t, m), qos_profile_sensor_data)

    def on_image(self, topic, msg):
        with self.lock:
            self.latest[topic] = msg
            self.arrivals[topic].append(time.monotonic())

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            out = []
            for t, msg in self.latest.items():
                a = [x for x in self.arrivals[t] if now - x <= 2.0]
                rate = (len(a) - 1) / (a[-1] - a[0]) if len(a) > 2 and a[-1] > a[0] else 0.0
                age = now - self.arrivals[t][-1] if self.arrivals[t] else None
                out.append((t, msg, rate, age))
            return out


def draw(cv2, items, size):
    tiles = []
    for topic, msg, rate, age in items:
        img = to_bgr(cv2, msg) if msg is not None else None
        if img is None:
            img = np.zeros((size[1], size[0], 3), np.uint8)
        if img.shape[1] != size[0] or img.shape[0] != size[1]:
            img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
        text, colour = f"{topic.rsplit('/', 2)[-2]}  {rate:4.1f} Hz", WHITE
        if msg is None:
            text, colour = f"{topic}  no image yet", RED
        elif age is not None and age > 1.0:
            text, colour = f"{topic.rsplit('/', 2)[-2]}  no image for {age:.0f} s", RED
        elif msg.encoding not in ("mono8", "8UC1", "rgb8", "bgr8"):
            text, colour = f"{topic}  encoding {msg.encoding} not shown", RED
        cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(img, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 1, cv2.LINE_AA)
        tiles.append(img)
    return np.hstack(tiles)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--topics", nargs="+", required=True, help="image topics, shown side by side")
    ap.add_argument("--rate", type=float, default=15.0, help="window refresh rate [Hz]")
    ap.add_argument("--max-width", type=int, default=1800, help="the window is scaled down to this width [px]")
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Viewer(args.topics)
    log = node.get_logger()
    try:
        import cv2
    except ImportError:
        log.warning("python3-opencv is missing, no viewer")
        return 0
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        log.warning("no DISPLAY, no viewer. The camera and the recording go on")
        return 0
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)   # the window takes the size of the (scaled) frame
    except cv2.error as e:
        log.warning(f"cannot open a window ({e}), no viewer")
        return 0

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin():
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    spin = threading.Thread(target=_spin, daemon=True)
    spin.start()
    log.info(f"showing {', '.join(args.topics)}. q, Esc or closing the window stops the viewer only")
    tile = (848, 480)
    period = 1.0 / max(args.rate, 1.0)
    shown = False   # the visible flag reads 0 until the window is first mapped, so "closed" needs it seen once
    try:
        while rclpy.ok():
            t0 = time.monotonic()
            items = node.snapshot()
            first = next((m for _, m, _, _ in items if m is not None), None)
            if first is not None:
                tile = (first.width, first.height)
            frame = draw(cv2, items, tile)
            if frame.shape[1] > args.max_width:
                s = args.max_width / frame.shape[1]
                frame = cv2.resize(frame, (args.max_width, int(frame.shape[0] * s)), interpolation=cv2.INTER_AREA)
            cv2.imshow(WINDOW, frame)
            key = cv2.waitKey(max(1, int(1000 * (period - (time.monotonic() - t0))))) & 0xFF
            visible = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) >= 1
            shown = shown or visible
            if key in (ord("q"), 27) or (shown and not visible):
                log.info("viewer closed, the camera and the recording go on")
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        executor.shutdown(timeout_sec=1.0)
        spin.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
