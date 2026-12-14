"""Main-based SLAM task entry point; defaults to a read-only preflight."""
import argparse
import json
from pathlib import Path
import sys
import signal
import fcntl

from main import loadMap
from route_plan import load_route


def run_route(robot, data):
    cells, heading = load_route(data)
    robot.reference(cells[0], heading)
    visited = [cells[0]]
    for here, target in zip(cells, cells[1:]):
        if robot.readLidar(here, [target]).get(target) == 1:
            raise RuntimeError('Recorded validation route is blocked at '+str(target))
        robot.move(here, target)
        visited.append(target)
    return visited


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true', help='Enable motion after feedback preflight')
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument('--map', type=Path, help='Explicit new task map; otherwise wait for a new editor submission')
    inputs.add_argument('--route', type=Path, help='Validate a complete recorded route without photographs')
    parser.add_argument('--scan-topic', default='/slam/scan')
    parser.add_argument('--body-frame', default='slam_body')
    parser.add_argument('--no-stickers', action='store_true')
    parser.add_argument('--external-stickers', action='store_true')
    args = parser.parse_args()
    lock = None
    if args.drive:
        lock = open('/tmp/maze-auto-task.lock', 'a')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('An automatic task is already running')
    data = json.loads((args.map or args.route).read_text()) if args.map or args.route else None
    if args.route:
        load_route(data)
    elif args.map:
        loadMap(data)
        if type(data.get('heading')) is not int or data['heading'] not in range(4):
            parser.error('Map requires the actual start heading 0..3')

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'slam'))
    from check import check
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    robot = None
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    try:
        report = check(args.scan_topic, args.body_frame)
        print(json.dumps(report, indent=2), flush=True)
        if not report['ok']:
            return 1
        if not args.drive:
            return 0
        from slam_navigation import SlamNavigation
        from robot import DATA_DIR
        robot = SlamNavigation(not args.no_stickers, not args.external_stickers,
                               args.scan_topic, args.body_frame)
        if args.route:
            visited = run_route(robot, data)
            (DATA_DIR/'route-result.json').write_text(json.dumps({'cells': visited, 'complete': True}, indent=2))
        else:
            from main import Mission
            robot.pending_map = data
            mission = Mission(robot)
            print('Waiting for a new editor submission' if data is None else 'Starting supplied task', flush=True)
            while rclpy.ok():
                mission.step()
                robot._pump()
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f'Task stopped: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        if robot is not None:
            robot.stop()
            robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
