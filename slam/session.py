"""One-command mission lifecycle. Motion still requires a new editor Save."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from urllib.parse import urlsplit, urlunsplit

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = os.environ.get('ROS_DOMAIN_ID', '0')
BOOT = Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def process(pid):
    """Read a same-user process identity; PID reuse must never target a stranger."""
    try:
        p = Path('/proc') / str(pid)
        if p.stat().st_uid != os.getuid():
            return None
        stat = (p/'stat').read_text().rsplit(')', 1)[1].split()
        if stat[0] == 'Z':
            return None
        return {'pid': int(pid), 'start': stat[19], 'boot': BOOT,
                'args': (p/'cmdline').read_bytes().decode().strip('\0').split('\0')}
    except (OSError, ValueError, IndexError, UnicodeError):
        return None


def alive(record):
    now = process(record['pid'])
    return now is not None and record.get('boot') == BOOT and now['start'] == record['start']


def processes():
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        p = process(int(path.name))
        if p is None:
            continue
        try:
            env = dict(row.split('=', 1) for row in (path/'environ').read_bytes().decode().split('\0') if '=' in row)
        except (OSError, UnicodeError):
            continue
        if env.get('ROS_DOMAIN_ID', '0') == DOMAIN:
            yield p


def has_file(p, filename):
    try:
        cwd = Path('/proc', str(p['pid']), 'cwd').resolve()
        return any(arg and not arg.startswith('-') and (cwd/arg).resolve() == filename.resolve()
                   for arg in p['args'])
    except (OSError, RuntimeError):
        return False


def halt(record, group=False):
    """Allow the controller's zero-command shutdown and ros2 launch cleanup."""
    for sig, timeout in [(signal.SIGINT, 8), (signal.SIGTERM, 5)]:
        if not alive(record):
            return
        try:
            if group and os.getpgid(record['pid']) == record['pid']:
                os.killpg(record['pid'], sig)
            else:
                os.kill(record['pid'], sig)
        except ProcessLookupError:
            return
        end = time.monotonic()+timeout
        while alive(record) and time.monotonic() < end:
            time.sleep(.1)
    if alive(record):
        raise RuntimeError('Process did not stop: '+str(record['pid']))


def camera_base_url(value):
    """Convert Robot Manager's MJPEG URL to the firmware HTTP API origin."""
    url = urlsplit(value)
    if url.scheme not in ('http', 'https') or not url.hostname or url.username or url.password:
        raise ValueError('Camera URL must be an HTTP(S) address without credentials')
    port = url.port
    if url.path.rstrip('/') not in ('', '/stream') or url.query or url.fragment:
        raise ValueError('Camera URL must be a base address or the vendor /stream URL')
    host = f'[{url.hostname}]' if ':' in url.hostname else url.hostname
    if port is not None and not (port == 81 and url.path.rstrip('/') == '/stream'):
        host += ':'+str(port)
    return urlunsplit((url.scheme, host, '', '', ''))


class Session:
    def __init__(self, root=ROOT, camera_url=None, detector="onboard", camera_backend='esp32'):
        self.root = root
        self.camera_url = camera_base_url(camera_url) if camera_url else None
        self.detector = detector
        self.camera_backend = camera_backend
        self.directory = root/'data'/'.mission'
        self.directory.mkdir(parents=True, exist_ok=True)
        self.state_file = self.directory/'session.json'
        self.children = []
        self.handles = []
        self.stopping = False
        self.phase = 'stopped'
        self.capture_directory = None

    def read(self):
        try:
            return json.loads(self.state_file.read_text())
        except (OSError, ValueError):
            return {}

    def save(self):
        data = {'manager': process(os.getpid()), 'phase': self.phase,
                'domain': DOMAIN, 'root': str(self.root), 'children': self.children,
                'training_capture': str(self.capture_directory) if self.capture_directory else None,
                'camera_backend': self.camera_backend,
                'esp32_camera': self.camera_url, 'esp32_detector': self.detector if self.camera_backend == 'esp32' else None}
        tmp = self.state_file.with_suffix('.tmp')
        tmp.write_text(json.dumps(data, indent=2))
        tmp.replace(self.state_file)

    def spawn(self, kind, args, env=None):
        log = self.directory/(kind+'.log')
        with log.open('w') as output:
            child = subprocess.Popen(args, cwd=self.root, env=env, stdin=subprocess.DEVNULL,
                                     stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        record = process(child.pid)
        if record is None:
            child.wait()
            raise RuntimeError(kind+' failed to start; see '+str(log))
        self.handles.append(child)
        record.update(kind=kind, log=str(log))
        self.children.append(record)
        self.save()
        return child

    def stop_branch(self):
        # Also support this checkout's pre-script task/launch. Signal their
        # launch parent individually, never an unknown terminal's process group.
        names = ['maze-navigation-python/auto_task.py', 'slam/online.launch.py',
                 'slam/scan_geometry.py', 'slam/mapper.yaml', 'sticker-detection/collect_mission.py',
                 'sticker-detection/esp32_camera.py']
        for name in names:
            for p in list(processes()):
                if has_file(p, self.root/name):
                    halt(p)

    def stop(self):
        state = self.read()
        manager = state.get('manager')
        if state.get('phase') != 'stopped' and manager and alive(manager):
            halt(manager)
        # Recover a crashed manager's task/SLAM groups, using saved start time.
        for child in reversed(state.get('children', [])):
            if child['kind'] in ('task', 'mapper', 'collector', 'esp32_camera'):
                halt(child, group=True)
        self.stop_branch()
        print('Task and SLAM stopped. You may reposition the robot. Base/camera stay connected.', flush=True)

    def ensure_base(self):
        from ament_index_python.packages import get_package_share_directory
        from microros_v2_bringup.robot_tools.robot_tool import GetRobotType, GetCameraUrl
        share = Path(get_package_share_directory('microros_v2_bringup'))
        car = GetRobotType()
        commands = {
            'agent': ('micro_ros_agent', ['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'udp4', '--port', '8090', '-v', '3']),
            'base': ('base_driver', ['ros2', 'run', 'microros_v2_bringup', 'base_driver', '--ros-args', '-r', '__node:=base_driver', '--params-file', str(share/'config/common.yaml'), '-p', 'camera_type:='+car]),
            'ekf': ('ekf_node', ['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '-r', '__node:=ekf_filter_node', '--params-file', str(share/'config/ekf.yaml'), '-r', '/odometry/filtered:=/odom']),
            'joints': ('joint_state_publisher', ['ros2', 'run', 'joint_state_publisher', 'joint_state_publisher', '--ros-args', '-p', 'source_list:=[ptz_status]', '--log-level', 'warn']),
        }
        if self.camera_backend == 'esp32':
            self.camera_url = self.camera_url or camera_base_url(GetCameraUrl())
            python = self.root/'sticker-detection/.venv-vm/bin/python'
            commands['esp32_camera'] = ('esp32_camera.py',
                [str(python) if python.is_file() else sys.executable,
                 str(self.root/'sticker-detection/esp32_camera.py'), '--url', self.camera_url,
                 '--detector', self.detector])
            print(f'Camera backend: ESP32 {self.detector} at {self.camera_url}', flush=True)
        else:
            commands['camera'] = ('camera_driver', ['ros2', 'run', 'microros_v2_bringup', 'camera_driver', '--ros-args', '-p', 'camera_url:='+GetCameraUrl(), '-p', 'ost_file:='+str(share/'config/ost.yaml'), '-p', 'img_save_path:=/home/yahboom/microros_ws/cache/image.png'])
        existing = list(processes())
        stopped = set()
        for p in existing:
            if any(Path(arg).name == 'esp32_camera.py' for arg in p['args']):
                raise RuntimeError('Another ESP32 camera bridge is running. Stop its mission first.')
            if self.camera_backend == 'esp32' and any(Path(arg).name == 'camera_driver' for arg in p['args']):
                halt(p)
                stopped.add(p['pid'])
        existing = [p for p in existing if p['pid'] not in stopped]
        if not any(any(Path(arg).name == 'robot_state_publisher' for arg in p['args']) for p in existing):
            description = Path(get_package_share_directory('robot_description'))/'urdf/microros_v2.urdf.xacro'
            urdf = subprocess.check_output(['xacro', str(description), 'camera_type:='+car], text=True)
            commands['tf'] = ('robot_state_publisher', ['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', '--ros-args', '-p', 'robot_description:='+json.dumps(urdf), '--log-level', 'warn'])
        for kind, (executable, args) in commands.items():
            if any(any(Path(arg).name == executable for arg in p['args']) for p in existing):
                continue
            env = os.environ.copy()
            if kind == 'camera':
                env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(share/'config/fastdds_shm.xml')
            print('Starting '+kind, flush=True)
            self.spawn(kind, args, env)

    def camera_ready(self):
        if self.camera_backend == 'legacy':
            return True
        for child in self.children:
            if child['kind'] != 'esp32_camera':
                continue
            if not alive(child):
                raise RuntimeError('ESP32 camera exited; see '+child['log'])
            for line in Path(child['log']).read_text().splitlines():
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                if isinstance(event, dict) and event.get('event') == 'frame':
                    return True
        return False

    def ready(self):
        deadline = time.monotonic()+45
        report = ''
        while not self.stopping and time.monotonic() < deadline:
            self.camera_ready()  # Fail promptly if the camera process exited.
            for child in self.children:
                if child['kind'] == 'mapper' and not alive(child):
                    raise RuntimeError('SLAM exited; see '+child['log'])
            with (self.directory/'preflight.log').open('w') as log:
                probe = subprocess.Popen(['bash', str(self.root/'slam/start-task.sh')],
                                         cwd=self.root, stdout=log, stderr=subprocess.STDOUT)
                while probe.poll() is None:
                    if self.stopping or time.monotonic() >= deadline:
                        probe.terminate()
                        probe.wait(timeout=5)
                        if self.stopping:
                            return False
                        raise RuntimeError('Feedback check timed out; see '+str(self.directory/'preflight.log'))
                    time.sleep(.1)
            report = (self.directory/'preflight.log').read_text()
            if probe.returncode == 0 and self.camera_ready():
                return True
            print('Waiting for ESP32 camera frame...' if probe.returncode == 0 else 'Waiting for SLAM/sensor connection...', flush=True)
        if self.stopping:
            return False
        raise RuntimeError('Feedback not ready. '+report[-3000:])

    def start_collector(self):
        name = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S-%fZ')
        self.capture_directory = self.root/'data/training-captures'/name
        child = self.spawn('collector', [sys.executable, str(self.root/'sticker-detection/collect_mission.py'),
                                        '--output', str(self.capture_directory)])
        deadline = time.monotonic()+10
        while not (self.capture_directory/'capture.json').exists():
            if self.stopping:
                return child
            if child.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('Training collector did not become ready; see '+str(self.directory/'collector.log'))
            time.sleep(.1)
        print('Training images will be saved to '+str(self.capture_directory), flush=True)
        return child

    def run(self, check_only=False, collect_training=False):
        with (self.directory/'session.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('This mission session is already running. Use stop first.')
            if any(has_file(p, self.root/'maze-navigation-python/auto_task.py') for p in processes()):
                raise RuntimeError('A task from this checkout is already running. Use stop first.')
            self.phase = 'starting'
            self.save()
            try:
                self.stop_branch()
                # A mapper from another checkout must not share map -> odom.
                if any(any(Path(a).name in ('async_slam_toolbox_node', 'sync_slam_toolbox_node', 'localization_slam_toolbox_node') for a in p['args']) for p in processes()):
                    raise RuntimeError('Another SLAM stack is running in this ROS domain.')
                self.ensure_base()
                if self.stopping:
                    return 0
                self.spawn('mapper', ['bash', str(self.root/'slam/start-slam.sh')])
                if not self.ready():
                    return 0
                if check_only:
                    print('Read-only startup check passed. No motion task was started.', flush=True)
                    return 0
                collector = self.start_collector() if collect_training else None
                if self.stopping:
                    return 0
                task_args = ['bash', str(self.root/'slam/start-task.sh'), '--drive']
                if self.camera_backend == 'esp32':
                    task_args.append('--external-stickers')
                task = self.spawn('task', task_args)
                self.phase = 'starting_task'
                self.save()
                print('Preparing task. Wait for the map prompt before clicking Save. Ctrl+C stops task and SLAM.', flush=True)
                prompted, tail, capture_warned = False, '', False
                with (self.directory/'task.log').open() as log:
                    while task.poll() is None and not self.stopping:
                        if collector is not None and collector.poll() is not None and not capture_warned:
                            print('Training capture exited; mission continues. See '+str(self.directory/'collector.log'), flush=True)
                            capture_warned = True
                        text = log.read()
                        if text:
                            print(text, end='', flush=True)
                            if not prompted and 'Waiting for a new editor submission' in tail+text:
                                prompted = True
                                self.phase = 'active'
                                self.save()
                                print('Choose data folder: '+str(self.root/'data'), flush=True)
                                print('Set the actual start/heading, then Save map to begin.', flush=True)
                            tail = (tail+text)[-100:]
                        time.sleep(.1)
                    print(log.read(), end='', flush=True)
                return 0 if self.stopping else task.returncode
            finally:
                for child in reversed(self.children):
                    if child['kind'] in ('task', 'mapper', 'collector', 'esp32_camera'):
                        halt(child, group=True)
                self.phase = 'stopped'
                self.save()
                for child in self.handles:
                    child.poll()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'stop', 'status', 'check'])
    parser.add_argument('--collect-training', action='store_true', help='Passively collect unannotated mission images')
    parser.add_argument('--camera-backend', choices=['esp32', 'legacy'], default='esp32', help='ESP32 firmware API (default), or original ROS camera/local YOLO')
    parser.add_argument('--esp32-camera', help='Override firmware HTTP address; default is the saved Robot Manager camera IP')
    parser.add_argument('--esp32-detector', choices=['onboard', 'yolo'], default='onboard', help='Onboard QAT or original YOLO on the same firmware images')
    args = parser.parse_args()
    if args.collect_training and args.action != 'start':
        parser.error('--collect-training is only valid with start')
    if args.esp32_camera and args.action not in ('start', 'check'):
        parser.error('--esp32-camera is only valid with start/check')
    if args.camera_backend == 'legacy' and args.esp32_camera:
        parser.error('--esp32-camera cannot be combined with --camera-backend legacy')
    try:
        session = Session(camera_url=args.esp32_camera, detector=args.esp32_detector, camera_backend=args.camera_backend)
    except ValueError as exc:
        parser.error(str(exc))
    if args.action in ('start', 'check'):
        def interrupt(*_):
            session.stopping = True
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupt)
    try:
        if args.action == 'stop':
            session.stop()
        elif args.action == 'status':
            state = session.read()
            print(json.dumps({'manager_running': bool(state.get('manager') and alive(state['manager'])),
                              'phase': state.get('phase', 'stopped'), 'logs': str(session.directory),
                              'training_capture': state.get('training_capture')}, indent=2))
        else:
            return session.run(check_only=args.action == 'check', collect_training=args.collect_training)
    except Exception as exc:
        print(str(exc), file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
