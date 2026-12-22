"""Path start must select horizontal velocity without taking over depth control."""
from pathlib import Path
import time
import unittest

from farol2_inner_loop.msg import InnerLoopStatus
from farol2_inner_loop.srv import SetModes
from farol2_interfaces.msg import NavigationState
from farol2_planning.msg import PathData
from geometry_msgs.msg import Vector3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, Int8
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    root = Path(__file__).resolve().parents[2]
    configs = root / 'farol2_bringup/config/myellow/default'
    pf = str(configs / 'path_following.yaml')
    remaps = [('inner_loop_status', 'status'), ('inner_loop_set_modes', 'set_modes')]
    return LaunchDescription([
        DeclareLaunchArgument('node_executable'),
        Node(package='farol2_path_following', executable=LaunchConfiguration('node_executable'),
             namespace='pf_modes_mock', parameters=[pf], remappings=remaps),
        Node(package='farol2_path_following', executable=LaunchConfiguration('node_executable'),
             namespace='pf_depth', parameters=[pf], remappings=remaps + [
                 ('state', 'nav_state'), ('surge', 'velocity_ref'), ('yaw', 'attitude_ref')]),
        Node(package='farol2_inner_loop', executable='inner_loop_node', name='inner_loop',
             namespace='pf_depth', parameters=[str(configs / 'inner_loop.yaml'), {
                 'startup_modes.velocity': 'velocity_water_3d',
                 'startup_modes.vertical': 'depth', 'depth.kp': 2., 'depth.ki': 0.,
                 'depth.kd': 0., 'depth.use_ref_lpf': False,
             }]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPathStartModes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_mode_requests_and_rejection(self):
        node = rclpy.create_node('probe', namespace='pf_modes_mock')
        self.addCleanup(node.destroy_node)
        status = node.create_publisher(InnerLoopStatus, 'status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        requests, missions, references = [], [], []
        accept = False

        def select(req, res):
            requests.append(req)
            # Mission start and references must wait for this reply.
            self.assertNotIn(6, missions)
            self.assertFalse(references)
            res.success = accept
            res.message = 'accepted' if accept else 'unavailable mode'
            return res

        node.create_service(SetModes, 'set_modes', select)
        node.create_subscription(Int8, 'mission_status', lambda msg: missions.append(msg.data), 10)
        node.create_subscription(Vector3, 'surge', references.append, 10)
        start = node.create_client(Trigger, 'start_pf')
        stop = node.create_client(Trigger, 'stop_pf')
        self.assertTrue(start.wait_for_service(timeout_sec=10))

        def pump(seconds=.3):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)

        def call(client, request):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=4)
            self.assertTrue(future.done())
            return future.result().success

        self.assertFalse(call(start, Trigger.Request()))  # Missing status.
        self.assertFalse(requests)
        status.publish(InnerLoopStatus(velocity_mode='velocity_water_3d'))
        pump()
        self.assertFalse(call(start, Trigger.Request()))  # Service rejection.
        self.assertEqual(requests[-1].velocity_mode, 'velocity_water_2d')
        accept = True
        for selected, expected in [
                ('velocity_water_3d', 'velocity_water_2d'),
                ('velocity_ground_3d', 'velocity_ground_2d'),
                ('velocity_water_2d', 'velocity_water_2d'),
                ('velocity_ground_2d', 'velocity_ground_2d'),
                ('open_loop', 'open_loop'), ('survey_speed_ground', 'survey_speed_ground')]:
            with self.subTest(mode=selected):
                missions.clear()
                status.publish(InnerLoopStatus(velocity_mode=selected))
                pump()
                self.assertTrue(call(start, Trigger.Request()))
                self.assertEqual(requests[-1].velocity_mode, expected)
                self.assertEqual(requests[-1].vertical_mode, '')
                self.assertEqual(requests[-1].attitude_mode, '')
                pump()
                self.assertIn(6, missions)
                self.assertTrue(call(stop, Trigger.Request()))
                pump()
        pump(2.1)
        count = len(requests)
        self.assertFalse(call(start, Trigger.Request()))  # Stale status.
        self.assertEqual(len(requests), count)

    def test_depth_remains_active_during_path_following(self):
        node = rclpy.create_node('probe', namespace='pf_depth')
        self.addCleanup(node.destroy_node)
        statuses, forces, references = [], [], []
        node.create_subscription(InnerLoopStatus, 'status', statuses.append, 10)
        node.create_subscription(Float32, 'thrust_z', forces.append, 10)
        node.create_subscription(Vector3, 'velocity_ref', references.append, 10)
        nav = node.create_publisher(NavigationState, 'nav_state', 1)
        depth = node.create_publisher(Float32, 'depth_ref', 1)
        path = node.create_publisher(PathData, 'path_data', 1)
        start = node.create_client(Trigger, 'start_pf')
        self.assertTrue(start.wait_for_service(timeout_sec=10))

        def pump(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                nav.publish(NavigationState())
                depth.publish(Float32(data=2.))
                path.publish(PathData(pd=[10., 0., 0.], d_pd=[1., 0., 0.],
                                      derivative_norm=1., gamma_max=1000., vd=.3, vehicle_speed=.3))
                rclpy.spin_once(node, timeout_sec=.01)
                time.sleep(.01)

        pump(.6)
        self.assertEqual(statuses[-1].velocity_mode, 'velocity_water_3d')
        future = start.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=4)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success)
        pump(.8)
        self.assertEqual(statuses[-1].velocity_mode, 'velocity_water_2d')
        self.assertEqual(statuses[-1].vertical_mode, 'depth')
        self.assertEqual(statuses[-1].source[2], 'depth')
        self.assertTrue(statuses[-1].active[2])
        self.assertAlmostEqual(forces[-1].data, 4.)
        self.assertTrue(references)

        # CPF correction affects surge, then expires if its publisher disappears.
        correction = node.create_publisher(Float32, 'vc', 1)
        pump(.2)  # Discover the new publisher.
        correction.publish(Float32(data=.2))
        pump(.2)
        self.assertAlmostEqual(references[-1].x, .5, places=5)
        pump(1.1)
        self.assertAlmostEqual(references[-1].x, .3, places=5)
        correction.publish(Float32(data=float('nan')))
        pump(.2)
        self.assertAlmostEqual(references[-1].x, .3, places=5)
