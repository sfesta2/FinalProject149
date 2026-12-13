import math
import sys

import rclpy
from rclpy.signals import SignalHandlerOptions

import robot
from robot import DIRECTIONS, Robot

if len(sys.argv) < 3 or sys.argv[1] not in ("o", "a", "f") or sys.argv[2] not in ("1", "2", "3"):
    sys.exit("usage: python3 calibrate.py o|a|f 1|2|3 [axle_cm]")

sign = 1 if sys.argv[1] == "a" else -1
count = int(sys.argv[2])
if len(sys.argv) > 3:
    robot.AXLE_OFFSET = float(sys.argv[3]) / 100

rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
bot = Robot()
try:
    bot.reference((0, 0), 0)
    start = bot._fresh("odom").pose.pose.position
    if sys.argv[1] == "f":
        bot.driveTo(bot.centre((count, 0), robot.AXLE_OFFSET), steer=True)
    else:
        for _ in range(count):
            bot.face(DIRECTIONS[(bot.heading + sign) % 4])
    end = bot._fresh("odom").pose.pose.position
    print(f"Done, odom distance {math.hypot(end.x - start.x, end.y - start.y) * 100:.1f} cm", flush=True)
finally:
    bot.stop()
    bot.destroy_node()
    rclpy.shutdown()
