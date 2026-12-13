"""Run sticker detection on the desktop using the robot's ROS camera feed."""
import argparse
import json
import os
import plistlib
import sys
from pathlib import Path
import shlex
import struct
import subprocess


def run(connection, detector, show_window):
    import cv2
    import numpy as np
    from detect import CenterTracker, draw

    tracker = CenterTracker()
    previous_stamp = 0
    reply = None
    while True:
        connection.stdin.write(json.dumps(reply).encode() + b"\n")
        connection.stdin.flush()
        header = connection.stdout.read(12)
        if not header and connection.wait() == 0:
            return
        if len(header) != 12:
            raise ConnectionError("Camera relay disconnected")
        stamp, size = struct.unpack("!QI", header)
        reply = None
        if size:
            if size > 8_000_000:
                raise ConnectionError("Invalid camera frame header")
            data = connection.stdout.read(size)
            if len(data) != size:
                raise ConnectionError("Incomplete camera frame")
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("Invalid camera JPEG")
            if not 0 < stamp - previous_stamp <= 10**9:
                tracker = CenterTracker()
            previous_stamp = stamp
            h, w = frame.shape[:2]
            state = tracker.update(detector.detect(frame), w, h)
            reply = {key: state[key] for key in
                     ("frame_size", "selected", "aligned", "centered_frames", "found")}
            if show_window:
                cv2.imshow("Maze stickers", draw(frame, state))
        if show_window and cv2.waitKey(1) & 0xff in (27, ord("q")):
            return


def install_agent(args):
    if sys.platform != "darwin":
        raise SystemExit("The login agent requires macOS.")
    from importlib.util import find_spec
    if any(find_spec(name) is None for name in ("ultralytics", "cv2", "numpy")):
        raise SystemExit("Install sticker-detection/requirements.txt with this Python first.")
    label = "org.finalproject149.sticker-watch"
    path = Path.home() / "Library" / "LaunchAgents" / (label + ".plist")
    log = Path.home() / "Library" / "Logs" / "maze-stickers.log"
    command = [sys.executable, "-u", str(Path(__file__).resolve()), args.host,
               "--watch", "--domain", str(args.domain)]
    if args.no_window:
        command.append("--no-window")
    config = dict(Label=label, ProgramArguments=command, RunAtLoad=True,
                  KeepAlive=True, ThrottleInterval=10, StandardErrorPath=str(log))
    path.parent.mkdir(parents=True, exist_ok=True)
    log.parent.mkdir(parents=True, exist_ok=True)
    domain = f"gui/{os.getuid()}"
    subprocess.run(["launchctl", "bootout", f"{domain}/{label}"], capture_output=True)
    path.write_bytes(plistlib.dumps(config))
    subprocess.run(["launchctl", "bootstrap", domain, str(path)], check=True)
    print(f"Installed {label} for {args.host}. Log: {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="SSH destination, e.g. yahboom@172.20.10.5")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--watch", action="store_true", help="Wait for navigation before starting YOLO")
    mode.add_argument("--install", action="store_true", help="Install the navigation watcher at macOS login")
    mode.add_argument("--nav-dir", help="Start navigation too, using this repository path on the ROS host")
    parser.add_argument("--domain", type=int, default=40, help="ROS_DOMAIN_ID on the robot")
    parser.add_argument("--no-window", action="store_true")
    args = parser.parse_args()
    if args.install:
        install_agent(args)
        return
    relay = Path(__file__).with_name("ros_camera.py").read_text()
    command = (f". /opt/ros/humble/setup.sh && export ROS_DOMAIN_ID={args.domain} "
               f"RCUTILS_LOGGING_USE_STDOUT=0 && exec python3 -u -c {shlex.quote(relay)}")
    if args.watch:
        command += " --watch"
    if args.nav_dir:
        command += " " + shlex.quote(args.nav_dir)
    ssh = ["ssh", "-T", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2"]
    if args.watch:
        ssh += ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "StrictHostKeyChecking=yes"]
    with subprocess.Popen([*ssh, "--", args.host, command],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE) as connection:
        try:
            if args.watch and connection.stdout.readline() != b"READY\n":
                raise ConnectionError("Navigation watcher disconnected")
            from detect import StickerDetector
            run(connection, StickerDetector(), not args.no_window)
        except KeyboardInterrupt:
            pass
        except (ConnectionError, OSError, ValueError) as error:
            raise SystemExit(str(error)) from error
        finally:
            # EOF lets the relay stop any navigation process it started.
            try:
                connection.stdout.close()
                connection.stdin.close()
                connection.wait(timeout=5)
            except (BrokenPipeError, subprocess.TimeoutExpired):
                connection.terminate()
            if not args.no_window and "cv2" in sys.modules:
                sys.modules["cv2"].destroyAllWindows()


if __name__ == "__main__":
    main()
