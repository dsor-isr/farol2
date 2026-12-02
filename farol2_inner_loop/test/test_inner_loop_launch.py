"""Real-node regressions for ownership, mode selection and reference lifecycle."""
import math
from pathlib import Path
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_prefix
from farol2_inner_loop.msg import InnerLoopStatus
from farol2_inner_loop.srv import ChangePidParams, SetModes
from farol2_interfaces.msg import NavigationState, ThrusterRPM
from geometry_msgs.msg import TransformStamped, Vector3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Float32, Int8
from tf2_ros import StaticTransformBroadcaster


@pytest.mark.launch_test
def generate_test_description():
    params = {
        'ref_timeout': .3, 'nav_timeout': .4,
        'vehicle.linear_axes': ['surge', 'sway', 'heave'],
        'vehicle.angular_axes': ['roll', 'pitch', 'yaw'],
        'available_modes.vertical': ['idle', 'depth', 'altitude'],
    }
    for channel in ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw',
                    'roll_rate', 'pitch_rate', 'yaw_rate', 'depth', 'altitude'):
        params.update({channel + '.kp': 2., channel + '.ki': 0., channel + '.kd': 0.,
                       channel + '.delta_implementation': False,
                       channel + '.use_ref_lpf': False})
    return LaunchDescription([
        DeclareLaunchArgument('node_executable'), DeclareLaunchArgument('mblack_config'),
        Node(package='farol2_inner_loop', executable=LaunchConfiguration('node_executable'),
             name='inner_loop', namespace='mode_test',
             parameters=[LaunchConfiguration('mblack_config'), params]),
        Node(package='farol2_inner_loop', executable=LaunchConfiguration('node_executable'),
             name='inner_loop', namespace='asv_test',
             parameters=[LaunchConfiguration('mblack_config')]),
        Node(package='farol2_inner_loop', executable=LaunchConfiguration('node_executable'),
             name='inner_loop', namespace='open_test', parameters=[params, {
                 'available_modes.velocity': ['open_loop', 'velocity_water_2d'],
                 'startup_modes.velocity': 'open_loop',
                 'open_loop.max_rpm': [2200., 2200.],
                 'open_loop.require_mission_active': True,
             }]),
        Node(package='farol2_allocation', executable='allocation_node',
             namespace='allocation_test', parameters=[{
                 'node_frequency': 10., 'allocation.type': 'thrust',
                 'allocation.thrusters.base_frame': 'test_base',
                 'allocation.thrusters.frames': ['test_port', 'test_starboard'],
                 'rpm_conversion.coef_fwd': [0.00000177778, 0., 0.],
                 'rpm_conversion.coef_bwd': [-0.00000177778, 0., 0.],
                 'rpm_conversion.max_rpm': 5000., 'rpm_conversion.min_rpm': -5000.,
             }]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestModes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_modes_and_lifecycle(self):
        node = rclpy.create_node('probe', namespace='mode_test')
        self.addCleanup(node.destroy_node)
        pubs = {name: node.create_publisher(Vector3, name + '_ref', 1)
                for name in ('velocity', 'attitude', 'angular_velocity')}
        pubs.update({name: node.create_publisher(Float32, name + '_ref', 1)
                     for name in ('depth', 'altitude')})
        nav_pub = node.create_publisher(NavigationState, 'nav_state', 1)
        statuses, outputs = [], [[] for _ in range(6)]
        node.create_subscription(InnerLoopStatus, 'status', statuses.append, 10)
        for i, topic in enumerate(('thrust_x', 'thrust_y', 'thrust_z',
                                   'torque_x', 'torque_y', 'torque_z')):
            node.create_subscription(Float32, topic, outputs[i].append, 10)
        client = node.create_client(SetModes, 'set_modes')
        tuning = node.create_client(ChangePidParams, 'change_pid_params')
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        nav = NavigationState()
        nav.velocity_over_ground.x = .8
        nav.velocity_through_water.x = .2
        nav.speed_over_ground = 1.2
        nav.attitude.yaw = 20.
        nav.course_over_ground = 40.
        nan = float('nan')
        messages = {}

        def pump(seconds=.4, navigation=True):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if navigation:
                    nav_pub.publish(nav)
                for key, msg in messages.items():
                    pubs[key].publish(msg)
                rclpy.spin_once(node, timeout_sec=.01)
                time.sleep(.01)
            self.assertTrue(statuses)

        def mode(**kwargs):
            future = client.call_async(SetModes.Request(**kwargs))
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            self.assertTrue(future.done())
            return future.result()

        def value(axis, expected):
            self.assertTrue(outputs[axis])
            self.assertAlmostEqual(outputs[axis][-1].data, expected, places=4)

        pump()
        self.assertFalse(any(statuses[-1].active))
        self.assertEqual(statuses[-1].attitude_mode, 'idle')
        messages['velocity'] = Vector3(x=.8, y=.3, z=nan)
        messages['attitude'] = Vector3(x=nan, y=nan, z=30.)
        pump()
        value(0, 0.)
        value(1, .6)
        value(5, 2 * math.radians(10))
        self.assertTrue(mode(velocity_mode='velocity_water_2d').success)
        pump()
        value(0, 1.2)
        # Body-rate reference wins on its axis; other NaN axes remain independent.
        messages['angular_velocity'] = Vector3(x=nan, y=nan, z=5.)
        pump()
        value(5, 2 * math.radians(5))
        self.assertEqual(statuses[-1].source[5], 'yaw_rate')
        self.assertEqual(statuses[-1].attitude_mode, 'angular_velocity')
        self.assertEqual(statuses[-1].attitude_reference_mode, 'attitude')
        # A simultaneous attitude-controlled axis is reported as mixed.
        messages['attitude'].x = 10.
        pump()
        self.assertEqual(statuses[-1].attitude_mode, 'mixed')
        messages['attitude'].x = nan
        # NaN releases rates immediately; attitude resumes without a mode service call.
        messages['angular_velocity'].z = nan
        pump()
        value(5, 2 * math.radians(10))
        self.assertEqual(statuses[-1].attitude_mode, 'attitude')
        messages['angular_velocity'].z = 5.
        pump()
        self.assertEqual(statuses[-1].attitude_mode, 'angular_velocity')
        messages.pop('angular_velocity')
        pump(.6)
        value(5, 2 * math.radians(10))
        self.assertEqual(statuses[-1].source[5], 'yaw')
        self.assertEqual(statuses[-1].attitude_mode, 'attitude')
        # Survey feedback uses magnitude/course, not ground x/heading.
        self.assertTrue(mode(velocity_mode='survey_speed_ground',
                             attitude_mode='survey_course_ground').success)
        pump()
        value(0, -.8)
        value(5, -2 * math.radians(10))
        self.assertEqual(statuses[-1].attitude_mode, 'survey_course_ground')
        self.assertEqual(statuses[-1].attitude_reference_mode, 'survey_course_ground')
        messages['angular_velocity'] = Vector3(x=nan, y=nan, z=5.)
        pump()
        self.assertEqual(statuses[-1].attitude_mode, 'angular_velocity')
        messages.pop('angular_velocity')
        pump(.6)
        self.assertEqual(statuses[-1].attitude_mode, 'survey_course_ground')
        value(1, 0.)
        # Reject unknown combinations atomically.
        self.assertFalse(mode(velocity_mode='velocity_water_2d',
                              attitude_mode='bogus').success)
        pump()
        self.assertEqual(statuses[-1].velocity_mode, 'survey_speed_ground')
        # 3D velocity and depth coexist at zero heave, exclusively owning Fz.
        messages['velocity'] = Vector3(x=.8, y=.3, z=0.)
        self.assertTrue(mode(velocity_mode='velocity_ground_3d',
                             attitude_mode='attitude', vertical_mode='depth').success)
        messages['depth'] = Float32(data=2.)
        pump()
        value(2, 4.)
        self.assertEqual(statuses[-1].source[2], 'depth')
        messages['velocity'].z = .5
        pump()
        value(2, 1.)
        self.assertEqual(statuses[-1].vertical_mode, 'idle')
        self.assertFalse(mode(vertical_mode='altitude').success)
        messages['velocity'].z = 0.
        pump()
        self.assertEqual(statuses[-1].vertical_mode, 'idle')
        value(2, 0.)
        self.assertTrue(mode(vertical_mode='altitude').success)
        messages['altitude'] = Float32(data=2.)
        pump()
        value(2, -4.)
        # A nonzero ignored z in 2D does not disable vertical control.
        self.assertTrue(mode(velocity_mode='velocity_ground_2d').success)
        messages['velocity'].z = 10.
        pump()
        self.assertEqual(statuses[-1].vertical_mode, 'altitude')
        value(2, -4.)
        messages['velocity'].x = nan
        pump()
        value(0, 0.)
        self.assertEqual(statuses[-1].reason[0], 'invalid_reference')
        messages.pop('velocity')
        pump(.6)
        value(1, 0.)
        self.assertEqual(statuses[-1].reason[1], 'reference_timeout')
        messages.clear()
        pump(.6)
        self.assertFalse(any(statuses[-1].active))
        for i in range(6):
            if outputs[i]:
                value(i, 0.)
        counts = [len(axis) for axis in outputs]
        pump(.4)
        self.assertEqual([len(axis) for axis in outputs], counts)
        messages['velocity'] = Vector3(x=.8, y=0., z=nan)
        pump()
        value(0, 0.)
        pump(.6, navigation=False)
        self.assertEqual(statuses[-1].reason[0], 'navigation_unavailable')
        value(0, 0.)
        # Runtime tuning persists across controller reconstruction.
        self.assertTrue(tuning.wait_for_service(timeout_sec=3))
        future = tuning.call_async(ChangePidParams.Request(controller='surge', kp=3.))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        self.assertTrue(future.result().success)
        self.assertTrue(mode(velocity_mode='velocity_water_2d').success)
        pump()
        value(0, 1.8)

    def test_asv_ignores_unavailable_axes(self):
        node = rclpy.create_node('asv_probe', namespace='asv_test')
        self.addCleanup(node.destroy_node)
        statuses = []
        node.create_subscription(InnerLoopStatus, 'status', statuses.append, 10)
        velocity = node.create_publisher(Vector3, 'velocity_ref', 1)
        nav = node.create_publisher(NavigationState, 'nav_state', 1)
        client = node.create_client(SetModes, 'set_modes')
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        end = time.monotonic() + .6
        while time.monotonic() < end:
            nav.publish(NavigationState())
            velocity.publish(Vector3(x=.5, y=99., z=99.))
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.01)
        self.assertTrue(statuses[-1].active[0])
        self.assertEqual(statuses[-1].reason[1], 'unsupported_axis')
        self.assertEqual(statuses[-1].reason[2], 'unsupported_axis')
        future = client.call_async(SetModes.Request(vertical_mode='depth'))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        self.assertFalse(future.result().success)

    def test_allocation_clears_last_command_when_all_inputs_expire(self):
        node = rclpy.create_node('allocation_probe', namespace='allocation_test')
        self.addCleanup(node.destroy_node)
        broadcaster = StaticTransformBroadcaster(node)
        transforms = []
        for frame, y in [('test_port', -.3), ('test_starboard', .3)]:
            transform = TransformStamped()
            transform.header.stamp = node.get_clock().now().to_msg()
            transform.header.frame_id = 'test_base'
            transform.child_frame_id = frame
            transform.transform.translation.y = y
            transform.transform.rotation.w = 1.
            transforms.append(transform)
        broadcaster.sendTransform(transforms)
        pub = node.create_publisher(Float32, 'thrust_x', 1)
        commands = []
        node.create_subscription(ThrusterRPM, 'rpm_command', commands.append, 10)
        deadline = time.monotonic() + 10
        while not commands or not any(abs(rpm) > 1 for rpm in commands[-1].rpm):
            self.assertLess(time.monotonic(), deadline)
            pub.publish(Float32(data=10.))
            rclpy.spin_once(node, timeout_sec=.05)
            time.sleep(.01)
        deadline = time.monotonic() + .6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        self.assertTrue(commands[-1].rpm)
        self.assertTrue(all(abs(rpm) < 1e-6 for rpm in commands[-1].rpm))
        direct = node.create_publisher(ThrusterRPM, 'rpm_request', 1)
        end = time.monotonic() + .5
        while time.monotonic() < end:
            pub.publish(Float32(data=10.))
            direct.publish(ThrusterRPM(rpm=[660., 660.]))
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.01)
        self.assertEqual(list(commands[-1].rpm), [660., 660.])
        end = time.monotonic() + .5
        while time.monotonic() < end:
            pub.publish(Float32(data=10.))
            rclpy.spin_once(node, timeout_sec=.02)
        self.assertEqual(list(commands[-1].rpm), [0., 0.])
        # Explicit release restores force allocation.
        end = time.monotonic() + .5
        while time.monotonic() < end:
            direct.publish(ThrusterRPM())
            pub.publish(Float32(data=10.))
            rclpy.spin_once(node, timeout_sec=.02)
        end = time.monotonic() + .3
        while time.monotonic() < end:
            pub.publish(Float32(data=10.))
            rclpy.spin_once(node, timeout_sec=.02)
        self.assertTrue(any(abs(rpm) > 1 for rpm in commands[-1].rpm))

    def test_open_loop_mode(self):
        node = rclpy.create_node('open_probe', namespace='open_test')
        self.addCleanup(node.destroy_node)
        velocity = node.create_publisher(Vector3, 'velocity_ref', 1)
        mission = node.create_publisher(Int8, 'mission_status', 1)
        mission_active = 0
        nav = node.create_publisher(NavigationState, 'nav_state', 1)
        statuses, rpms, forces = [], [], []
        node.create_subscription(InnerLoopStatus, 'status', statuses.append, 10)
        node.create_subscription(ThrusterRPM, 'rpm_request', rpms.append, 10)
        for topic in ('thrust_x', 'thrust_y', 'thrust_z'):
            node.create_subscription(Float32, topic, forces.append, 10)
        client = node.create_client(SetModes, 'set_modes')
        self.assertTrue(client.wait_for_service(timeout_sec=10))

        def pump(message=None, navigation=False, seconds=.4):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                mission.publish(Int8(data=mission_active))
                if message is not None:
                    velocity.publish(message)
                if navigation:
                    nav.publish(NavigationState())
                rclpy.spin_once(node, timeout_sec=.01)
                time.sleep(.01)

        def mode(value):
            f = client.call_async(SetModes.Request(velocity_mode=value))
            rclpy.spin_until_future_complete(node, f, timeout_sec=3)
            self.assertTrue(f.result().success)

        pump(Vector3(x=.3))
        self.assertEqual(list(rpms[-1].rpm), [0., 0.])
        self.assertEqual(statuses[-1].rpm_reason, 'mission_inactive')
        mission_active = 1
        for unused in (0., float('nan')):
            pump(Vector3(x=.3, y=unused, z=unused))
            self.assertEqual(list(rpms[-1].rpm), [660., 660.])
            self.assertTrue(statuses[-1].rpm_active)
            self.assertFalse(any(statuses[-1].active[:3]))
            self.assertFalse(forces)  # No velocity controller/force, even without navigation.
        for invalid in (float('nan'), float('inf'), -.1, 1.1):
            pump(Vector3(x=invalid))
            self.assertEqual(list(rpms[-1].rpm), [0., 0.])
            self.assertFalse(statuses[-1].rpm_active)
        pump(Vector3(x=1.))
        self.assertEqual(list(rpms[-1].rpm), [2200., 2200.])
        pump(seconds=.6)
        self.assertEqual(list(rpms[-1].rpm), [0., 0.])
        self.assertEqual(statuses[-1].rpm_reason, 'reference_timeout')
        mode('velocity_water_2d')
        pump(navigation=True)
        self.assertFalse(rpms[-1].rpm)  # Explicit bypass release.
        self.assertFalse(any(statuses[-1].active))
        pump(Vector3(x=.3, y=0., z=0.), navigation=True)
        self.assertTrue(statuses[-1].active[0])
        mode('open_loop')
        pump()
        self.assertEqual(list(rpms[-1].rpm), [0., 0.])  # Changed mode needs new reference.
        count = len(forces)
        pump(Vector3(x=.3))
        self.assertEqual(list(rpms[-1].rpm), [660., 660.])
        self.assertEqual(len(forces), count)

    def test_vehicle_configs_and_startup_rejection(self):
        executable = str(Path(get_package_prefix('farol2_inner_loop')) /
                         'lib/farol2_inner_loop/inner_loop_node')
        root = Path(__file__).resolve().parents[2]
        configs = sorted((root / 'farol2_bringup/config').glob('*/default/inner_loop.yaml'))
        self.assertTrue(configs)
        for config in configs:
            with self.subTest(config=str(config)):
                process = subprocess.Popen(
                    [executable, '--ros-args', '--params-file', str(config),
                     '-r', '__ns:=/startup_probe'],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                try:
                    time.sleep(.5)
                    if process.poll() is not None:
                        self.fail(process.communicate()[0])
                finally:
                    process.terminate()
                    process.communicate(timeout=5)
        for parameter, value in [('startup_modes.velocity', 'survey_speed_ground'),
                                 ('startup_modes.attitude', 'survey_course_ground')]:
            result = subprocess.run(
                [executable, '--ros-args', '-p', parameter + ':=' + value],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('Survey modes cannot be startup defaults', result.stdout)
