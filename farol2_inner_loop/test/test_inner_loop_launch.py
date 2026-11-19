"""Exercise the real node with mblack parameters and synthetic navigation."""
import math
import time
import unittest

from farol2_inner_loop.msg import PidDebug
from farol2_inner_loop.srv import ChangeParams
from farol2_interfaces.msg import NavigationState
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Float32


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        DeclareLaunchArgument('node_executable'),
        DeclareLaunchArgument('mblack_config'),
        Node(
            package='farol2_inner_loop',
            executable=LaunchConfiguration('node_executable'),
            name='inner_loop',
            namespace='inner_loop_regression',
            parameters=[LaunchConfiguration('mblack_config'), {
                'ref_timeout': 0.4,
                'surge.debug': True,
                'yaw.debug': True,
            }],
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestInnerLoop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_mblack_feedback_tuning_and_timeout(self):
        node = rclpy.create_node('inner_loop_probe', namespace='inner_loop_regression')
        self.addCleanup(node.destroy_node)
        nav_pub = node.create_publisher(NavigationState, 'nav_state', 1)
        ref_pub = node.create_publisher(Float32, 'surge_ref', 1)
        yaw_pub = node.create_publisher(Float32, 'yaw_ref', 1)
        debug = []
        yaw_debug = []
        thrust = []
        node.create_subscription(PidDebug, 'debug_surge', debug.append, 10)
        node.create_subscription(PidDebug, 'debug_yaw', yaw_debug.append, 10)
        node.create_subscription(Float32, 'thrust_x', thrust.append, 10)
        client = node.create_client(ChangeParams, 'change_params')
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        deadline = time.monotonic() + 10
        while nav_pub.get_subscription_count() == 0 or ref_pub.get_subscription_count() == 0:
            self.assertLess(time.monotonic(), deadline)
            rclpy.spin_once(node, timeout_sec=.05)

        nav = NavigationState()
        # Match the simulator/nav contract: ground velocity is present,
        # through-water velocity remains its default zero.
        nav.velocity_over_ground.x = .8

        def pump(duration=.5, references=True):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                nav_pub.publish(nav)
                if references:
                    ref_pub.publish(Float32(data=.8))
                    yaw_pub.publish(Float32(data=1.0))
                rclpy.spin_once(node, timeout_sec=.02)
                time.sleep(.01)

        pump(references=False)
        self.assertEqual(thrust, [])
        pump()
        self.assertTrue(debug)
        self.assertAlmostEqual(debug[-1].state, .8, places=6)
        self.assertAlmostEqual(debug[-1].error, 0, places=6)
        self.assertAlmostEqual(debug[-1].tau, thrust[-1].data, places=5)
        nav.velocity_over_ground.x = 0.0
        pump()
        self.assertGreater(thrust[-1].data, 0)
        nav.velocity_over_ground.x = 1.6
        pump()
        self.assertLess(thrust[-1].data, 0)

        def change(**fields):
            request = ChangeParams.Request(**fields)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            self.assertTrue(future.done())
            return future.result()

        self.assertTrue(change(controller='surge', kp=3., tau_min=-5., tau_max=5.).success)
        nav.velocity_over_ground.x = 0.0
        pump()
        self.assertAlmostEqual(thrust[-1].data, 2.4, places=4)
        self.assertAlmostEqual(yaw_debug[-1].tau, 22 * math.pi / 180, places=5)
        self.assertFalse(change(controller='sway', kp=1.).success)
        self.assertFalse(change(controller='surge', kp=1., tau_min=6., tau_max=5.).success)
        pump()
        self.assertAlmostEqual(thrust[-1].data, 2.4, places=4)

        # Expiry stops output and clears the accumulated delta command.
        pump(.7, references=False)
        count = len(thrust)
        pump(.3, references=False)
        self.assertEqual(len(thrust), count)
        nav.velocity_over_ground.x = .8
        pump()
        self.assertAlmostEqual(thrust[-1].data, 0.0, places=5)
