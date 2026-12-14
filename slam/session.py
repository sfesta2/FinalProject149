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


class Session:
    def __init__(self, root=ROOT):
        self.root = root
        self.directory = root/'data'/'.mission'
        self.directory.mkdir(parents=True, exist_ok=True)
        self.state_file = self.directory/'session.json'
        self.children = []
        self.handles = []
        self.stopping = False
        self.phase = 'stopped'

    def read(self):
        try:
            return json.loads(self.state_file.read_text())
        except (OSError, ValueError):
            return {}

    def save(self):
        data = {'manager': process(os.getpid()), 'phase': self.phase,
                'domain': DOMAIN, 'root': str(self.root), 'children': self.children}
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
                 'slam/scan_geometry.py', 'slam/mapper.yaml']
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
            if child['kind'] in ('task', 'mapper'):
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
            'camera': ('camera_driver', ['ros2', 'run', 'microros_v2_bringup', 'camera_driver', '--ros-args', '-p', 'camera_url:='+GetCameraUrl(), '-p', 'ost_file:='+str(share/'config/ost.yaml'), '-p', 'img_save_path:=/home/yahboom/microros_ws/cache/image.png']),
        }
        existing = list(processes())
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

    def ready(self):
        deadline = time.monotonic()+45
        report = ''
        while not self.stopping and time.monotonic() < deadline:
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
            if probe.returncode == 0:
                return True
            print('Waiting for SLAM/sensor connection...', flush=True)
        if self.stopping:
            return False
        raise RuntimeError('Feedback not ready. '+report[-3000:])

    def run(self, check_only=False):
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
                task = self.spawn('task', ['bash', str(self.root/'slam/start-task.sh'), '--drive'])
                self.phase = 'starting_task'
                self.save()
                print('Preparing task. Wait for the map prompt before clicking Save. Ctrl+C stops task and SLAM.', flush=True)
                prompted, tail = False, ''
                with (self.directory/'task.log').open() as log:
                    while task.poll() is None and not self.stopping:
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
                    if child['kind'] in ('task', 'mapper'):
                        halt(child, group=True)
                self.phase = 'stopped'
                self.save()
                for child in self.handles:
                    child.poll()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'stop', 'status', 'check'])
    args = parser.parse_args()
    session = Session()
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
                              'phase': state.get('phase', 'stopped'), 'logs': str(session.directory)}, indent=2))
        else:
            return session.run(check_only=args.action == 'check')
    except Exception as exc:
        print(str(exc), file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
