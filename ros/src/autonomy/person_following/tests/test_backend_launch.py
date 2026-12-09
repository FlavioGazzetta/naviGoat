"""Exercise the actual launch selection functions without ROS installed."""

import ast
import os
from pathlib import Path
from types import SimpleNamespace
import unittest


class BackendLaunchTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[3] / 'core/launch/jetson2_perception.launch.py'
        tree = ast.parse(path.read_text())
        selected = [n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name in ('following_commands', 'launch_following')]
        class Config:
            def __init__(self, name):
                self.name = name
            def perform(self, context):
                return context[self.name]
        self.scope = dict(os=os, LaunchConfiguration=Config,
                          ExecuteProcess=lambda **kw: SimpleNamespace(**kw))
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(path), 'exec'), self.scope)

    def launch(self, backend, drive, enabled='true'):
        return self.scope['launch_following'](dict(follow=enabled, follow_backend=backend, follow_drive=drive,
                                                  follow_input_timeout='1.0', follow_distance='0.4'), '/repo/ros/src')

    def test_nav2_default_path_keeps_only_nav2_runner_and_optional_bridge(self):
        for drive in ('false', 'true'):
            commands = [p.cmd for p in self.launch('nav2', drive)]
            self.assertEqual(len(commands), 2 if drive == 'true' else 1)
            self.assertIn('/repo/ros/src/autonomy/person_following/ros_nav2_follow.py', commands[0])
            self.assertNotIn('ros_velocity_follow.py', repr(commands))
            if drive == 'true':
                self.assertTrue(commands[1][-1].endswith('follow_to_navigation.py'))

    def test_velocity_has_one_runner_no_nav2_bridge_and_explicit_execution(self):
        for drive in ('false', 'true'):
            commands = [p.cmd for p in self.launch('velocity', drive)]
            self.assertEqual(len(commands), 1)
            self.assertIn('/repo/ros/src/autonomy/person_following/ros_velocity_follow.py', commands[0])
            self.assertNotIn('follow_to_navigation.py', repr(commands))
            self.assertNotIn('ros_nav2_follow.py', repr(commands))
            self.assertEqual('--execute-velocity' in commands[0], drive == 'true')
            self.assertEqual(commands[0][commands[0].index('--following-distance') + 1], '0.4')

    def test_follow_disabled_starts_neither_runner(self):
        for backend in ('nav2', 'velocity'):
            self.assertEqual(self.launch(backend, 'true', enabled='false'), [])

    def test_invalid_backend_cannot_start_a_runner(self):
        with self.assertRaises(ValueError):
            self.launch('both', 'true')


class BaseRoutingLaunchTests(unittest.TestCase):
    def test_base_driver_remap_is_scoped_and_standalone_default_is_preserved(self):
        path = Path(__file__).resolve().parents[3] / 'bringup/launch/base.launch.py'
        tree = ast.parse(path.read_text())
        definitions = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
        def entity(kind):
            return lambda *args, **kw: SimpleNamespace(kind=kind, args=args, **kw)
        scope = dict(PIONEER_PORT='/dev/pioneer', LaunchDescription=lambda actions: actions,
                     DeclareLaunchArgument=entity('argument'), GroupAction=entity('group'),
                     IncludeLaunchDescription=entity('include'), SetRemap=entity('remap'),
                     LaunchConfiguration=lambda name: SimpleNamespace(config=name),
                     PythonLaunchDescriptionSource=lambda value: value,
                     PathJoinSubstitution=lambda parts: '/'.join(parts), FindPackageShare=lambda name: name,
                     IfCondition=lambda value: value)
        exec(compile(ast.Module(body=definitions, type_ignores=[]), str(path), 'exec'), scope)
        actions = scope['generate_launch_description']()
        defaults = {a.args[0]: a.default_value for a in actions if a.kind == 'argument'}
        self.assertEqual(defaults['base_cmd_vel_topic'], '/cmd_vel')
        driver_group = next(a for a in actions if a.kind == 'group')
        remap, driver = driver_group.actions
        self.assertTrue(driver_group.scoped)
        self.assertEqual(remap.src, 'cmd_vel')
        self.assertEqual(remap.dst.config, 'base_cmd_vel_topic')
        self.assertTrue(driver.args[0].endswith('p2os_driver_launch.py'))
        for topic in ('/cmd_vel', '/cmd_vel_selected'):
            context = dict(defaults, base_cmd_vel_topic=topic)
            self.assertEqual(context[remap.dst.config], topic)
        outside = [a for a in actions if a.kind == 'include']
        self.assertEqual(len(outside), 1)
        self.assertTrue(outside[0].args[0].endswith('enable_motors_launch.py'))
