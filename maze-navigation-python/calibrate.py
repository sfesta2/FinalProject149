import sys

import rclpy
from rclpy.signals import SignalHandlerOptions

import robot
from robot import DIRECTIONS, Robot

if len(sys.argv) < 3 or sys.argv[1] not in ("o", "a") or sys.argv[2] not in ("1", "2", "3"):
    sys.exit("usage: python3 calibrate.py o|a 1|2|3 [shift_cm]")

sign = 1 if sys.argv[1] == "a" else -1
quarters = int(sys.argv[2])
if len(sys.argv) > 3:
    robot.TURN_SHIFT = float(sys.argv[3]) / 100

rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
bot = Robot()
try:
    bot.heading = 0
    bot.yaw0 = bot.readYaw()
    for _ in range(quarters):
        bot.face(DIRECTIONS[(bot.heading + sign) % 4])
    print(f"Done: {quarters} quarter(s) {'counterclockwise' if sign > 0 else 'clockwise'}, shift {robot.TURN_SHIFT * 100:.1f} cm", flush=True)
finally:
    bot.stop()
    bot.destroy_node()
    rclpy.shutdown()
