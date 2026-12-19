"""Lifecycle regressions use harmless sleep children, never robot commands."""
import contextlib
import fcntl
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import session


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        (self.root/'slam').mkdir()
        for name in ['start-slam.sh', 'start-task.sh']:
            (self.root/'slam'/name).write_text('#!/bin/sh\nexec sleep 120\n')
        self.session = session.Session(self.root)

    def tearDown(self):
        for child in self.session.children:
            session.halt(child, group=True)
        for child in self.session.handles:
            child.wait(timeout=3)
        self.temp.cleanup()

    def test_default_backend_is_onboard_with_saved_address_resolution(self):
        self.assertEqual(self.session.camera_backend, 'esp32')
        self.assertEqual(self.session.detector, 'onboard')
        self.assertIsNone(self.session.camera_url)
        self.assertEqual(session.camera_base_url('http://192.0.2.10:81/stream'), 'http://192.0.2.10')
        self.assertEqual(session.camera_base_url('http://192.0.2.10:8080/'), 'http://192.0.2.10:8080')
        self.assertEqual(session.camera_base_url('http://[::1]:8080/'), 'http://[::1]:8080')
        for invalid in ['file:///tmp/frame', 'http://user:secret@camera', 'http://camera/mission/frame']:
            with self.assertRaises(ValueError):
                session.camera_base_url(invalid)

    def test_status_records_actual_backend(self):
        self.session.save()
        self.assertEqual(self.session.read()['camera_backend'], 'esp32')
        self.assertEqual(self.session.read()['esp32_detector'], 'onboard')

    def test_camera_requires_valid_frame_and_detects_bridge_exit(self):
        bridge = self.session.spawn('esp32_camera', ['sleep', '120'])
        log = self.session.directory/'esp32_camera.log'
        log.write_text('{"event":"ready"}\n')
        self.assertFalse(self.session.camera_ready())
        log.write_text('ROS startup message\n{"event":"frame"}\n')
        self.assertTrue(self.session.camera_ready())
        bridge.terminate()
        bridge.wait()
        with self.assertRaisesRegex(RuntimeError, 'ESP32 camera exited'):
            self.session.camera_ready()

    def test_legacy_camera_does_not_require_esp32_frames(self):
        self.session.camera_backend = 'legacy'
        self.assertTrue(self.session.camera_ready())

    def test_stale_process_identity_cannot_kill_an_unrelated_process(self):
        child = subprocess.Popen(['sleep', '120'])
        try:
            record = session.process(child.pid)
            for field in ['start', 'boot']:
                wrong = dict(record, **{field: 'stale'})
                session.halt(wrong)
                self.assertIsNone(child.poll())
        finally:
            child.terminate()
            child.wait()

    def test_stop_recovers_task_and_mapper_after_manager_is_gone(self):
        task = self.session.spawn('task', ['sleep', '120'])
        mapper = self.session.spawn('mapper', ['sleep', '120'])
        collector = self.session.spawn('collector', ['sleep', '120'])
        state = self.session.read()
        state['phase'] = 'running'
        state['manager']['start'] = 'stale'
        self.session.state_file.write_text(json.dumps(state))
        with patch.object(session, 'processes', side_effect=lambda: iter(())), contextlib.redirect_stdout(io.StringIO()):
            self.session.stop()
        self.assertIsNotNone(task.poll())
        self.assertIsNotNone(mapper.poll())
        self.assertIsNotNone(collector.poll())

    def test_interrupt_cleanup_keeps_base_and_stops_task_and_slam(self):
        started = threading.Event()
        task_commands = []
        original_spawn = self.session.spawn
        def spawn(kind, args, env=None):
            p = original_spawn(kind, args, env)
            if kind == 'task':
                task_commands.append(args)
                started.set()
            return p
        errors = []
        def run():
            try:
                self.session.run(collect_training=True)
            except Exception as e:
                errors.append(e)
        with patch.object(session, 'processes', side_effect=lambda: iter(())), \
             patch.object(self.session, 'ensure_base', side_effect=lambda: self.session.spawn('base', ['sleep', '120'])), \
             patch.object(self.session, 'ready', return_value=True), \
             patch.object(self.session, 'start_collector', side_effect=lambda: self.session.spawn('collector', ['sleep', '120'])), \
             patch.object(self.session, 'spawn', side_effect=spawn), \
             contextlib.redirect_stdout(io.StringIO()):
            thread = threading.Thread(target=run)
            thread.start()
            try:
                self.assertTrue(started.wait(5))
                self.session.stopping = True
            finally:
                self.session.stopping = True
                thread.join(10)
            self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertIn('--external-stickers', task_commands[0])
        for child in self.session.children:
            self.assertEqual(session.alive(child), child['kind'] == 'base')
        self.assertEqual(self.session.read()['phase'], 'stopped')

    def test_check_never_creates_a_task(self):
        with patch.object(session, 'processes', side_effect=lambda: iter(())), \
             patch.object(self.session, 'ensure_base'), \
             patch.object(self.session, 'ready', return_value=True), \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(self.session.run(check_only=True, collect_training=True), 0)
        self.assertEqual([c['kind'] for c in self.session.children], ['mapper'])
        self.assertFalse(session.alive(self.session.children[0]))

    def test_failed_collector_startup_cleans_mapper_without_starting_motion_task(self):
        with patch.object(session, 'processes', side_effect=lambda: iter(())), \
             patch.object(self.session, 'ensure_base'), \
             patch.object(self.session, 'ready', return_value=True), \
             patch.object(self.session, 'start_collector', side_effect=RuntimeError('collector failed')):
            with self.assertRaisesRegex(RuntimeError, 'collector failed'):
                self.session.run(collect_training=True)
        self.assertEqual([c['kind'] for c in self.session.children], ['mapper'])
        self.assertFalse(session.alive(self.session.children[0]))

    def test_repeated_start_does_not_reset_the_running_session(self):
        with (self.session.directory/'session.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with patch.object(self.session, 'ensure_base') as base:
                with self.assertRaisesRegex(RuntimeError, 'already running'):
                    self.session.run()
                base.assert_not_called()
        self.assertEqual(self.session.children, [])

    @unittest.skipIf(importlib.util.find_spec('ament_index_python') is None, 'Requires installed ROS vendor packages')
    def test_partial_base_restores_only_missing_components(self):
        agent = {'pid': 1, 'args': ['/bin/micro_ros_agent']}
        planned = []
        with patch.object(session, 'processes', return_value=iter([agent])), \
             patch.object(self.session, 'spawn', side_effect=lambda kind, args, env=None: planned.append((kind, args))), \
             patch.object(subprocess, 'check_output', return_value='<robot name="test"/>'), \
             contextlib.redirect_stdout(io.StringIO()):
            self.session.ensure_base()
        self.assertEqual({kind for kind, _ in planned}, {'base', 'esp32_camera', 'ekf', 'joints', 'tf'})
        camera_args = dict(planned)['esp32_camera']
        self.assertEqual(camera_args[-2:], ['--detector', 'onboard'])
        self.assertNotIn(':81/stream', camera_args[camera_args.index('--url')+1])
        base_args = dict(planned)['base']
        self.assertIn('--params-file', base_args)
        self.assertIn('camera_type:=ptz', base_args)

    @unittest.skipIf(importlib.util.find_spec('ament_index_python') is None, 'Requires installed ROS vendor packages')
    def test_legacy_backend_restores_original_camera_driver(self):
        self.session.camera_backend = 'legacy'
        planned = []
        with patch.object(session, 'processes', return_value=iter(())), \
             patch.object(self.session, 'spawn', side_effect=lambda kind, args, env=None: planned.append((kind, args))), \
             patch.object(subprocess, 'check_output', return_value='<robot name="test"/>'), \
             contextlib.redirect_stdout(io.StringIO()):
            self.session.ensure_base()
        self.assertIn('camera', dict(planned))
        self.assertNotIn('esp32_camera', dict(planned))

    @unittest.skipIf(importlib.util.find_spec('ament_index_python') is None, 'Requires installed ROS vendor packages')
    def test_onboard_stops_legacy_driver_before_starting_bridge(self):
        legacy = {'pid': 1, 'args': ['/bin/camera_driver']}
        planned = []
        with patch.object(session, 'processes', return_value=iter([legacy])), \
             patch.object(session, 'halt') as halt, \
             patch.object(self.session, 'spawn', side_effect=lambda kind, args, env=None: planned.append(kind)), \
             patch.object(subprocess, 'check_output', return_value='<robot name="test"/>'), \
             contextlib.redirect_stdout(io.StringIO()):
            self.session.ensure_base()
        halt.assert_called_once_with(legacy)
        self.assertIn('esp32_camera', planned)
        self.assertNotIn('camera', planned)


if __name__ == '__main__':
    unittest.main()
