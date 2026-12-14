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
        state = self.session.read()
        state['phase'] = 'running'
        state['manager']['start'] = 'stale'
        self.session.state_file.write_text(json.dumps(state))
        with patch.object(session, 'processes', side_effect=lambda: iter(())), contextlib.redirect_stdout(io.StringIO()):
            self.session.stop()
        self.assertIsNotNone(task.poll())
        self.assertIsNotNone(mapper.poll())

    def test_interrupt_cleanup_keeps_base_and_stops_task_and_slam(self):
        started = threading.Event()
        original_spawn = self.session.spawn
        def spawn(kind, args, env=None):
            p = original_spawn(kind, args, env)
            if kind == 'task':
                started.set()
            return p
        errors = []
        def run():
            try:
                self.session.run()
            except Exception as e:
                errors.append(e)
        with patch.object(session, 'processes', side_effect=lambda: iter(())), \
             patch.object(self.session, 'ensure_base', side_effect=lambda: self.session.spawn('base', ['sleep', '120'])), \
             patch.object(self.session, 'ready', return_value=True), \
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
        for child in self.session.children:
            self.assertEqual(session.alive(child), child['kind'] == 'base')
        self.assertEqual(self.session.read()['phase'], 'stopped')

    def test_check_never_creates_a_task(self):
        with patch.object(session, 'processes', side_effect=lambda: iter(())), \
             patch.object(self.session, 'ensure_base'), \
             patch.object(self.session, 'ready', return_value=True), \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(self.session.run(check_only=True), 0)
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
        self.assertEqual({kind for kind, _ in planned}, {'base', 'camera', 'ekf', 'joints', 'tf'})
        base_args = dict(planned)['base']
        self.assertIn('--params-file', base_args)
        self.assertIn('camera_type:=ptz', base_args)


if __name__ == '__main__':
    unittest.main()
