import math
import time
import unittest

from farol2_interfaces.msg import NavigationState
from farol2_planning.msg import PathData
from farol2_planning.srv import SetConstSpeed, SetMode, SpawnLine
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing.actions
import launch_testing.asserts
import rclpy


def generate_test_description():
    return LaunchDescription([
        DeclareLaunchArgument('node_executable'),
        Node(executable=LaunchConfiguration('node_executable'), namespace='path_test',
             parameters=[{'frame_id': 'utm', 'node_frequency': 20.}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPathNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('probe', namespace='path_test')
        cls.paths = []
        cls.node.create_subscription(PathData, 'path_data', cls.paths.append, 10)
        cls.navigation = cls.node.create_publisher(NavigationState, 'vehicle_state', 1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def call(self, service, name, **fields):
        client = self.node.create_client(service, name)
        self.assertTrue(client.wait_for_service(10), name)
        future = client.call_async(service.Request(**fields))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
        self.assertTrue(future.done() and future.result().success, name)

    def drive(self, northing, altimeter, seconds=.6):
        """Report a position for a while and return the path data of the second half."""
        message = NavigationState()
        message.utm_position.northing = northing
        message.utm_position.easting = 10.
        message.altimeter = altimeter
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            if time.monotonic() - start < seconds / 2:
                self.paths.clear()
            self.navigation.publish(message)
            rclpy.spin_once(self.node, timeout_sec=.02)
        return list(self.paths)

    def test_closest_point_without_an_altimeter(self):
        # A vehicle without an altimeter reports NaN. It used to reach the search for the path
        # section, which then never ended and crashed the node.
        self.call(SpawnLine, 'line_path', start_point=[0., 0., 0.], end_point=[100., 0., 0.],
                  ref_point=[0., 0., 0.])
        self.call(SetConstSpeed, 'speed_const_vehicle_speed', speed=.3, default_speed=0.)
        self.drive(25., math.nan)
        self.call(SetMode, 'set_mode', closest_point_mode=True)
        for altimeter in (math.nan, 5.):
            paths = self.drive(25., altimeter)
            self.assertGreater(len(paths), 3)
            self.assertAlmostEqual(paths[-1].gamma, .25, places=3)
            self.assertAlmostEqual(paths[-1].vehicle_speed, .3, places=3)
        # Without a position there is no closest point: nothing is published, and it recovers.
        self.assertEqual(self.drive(math.nan, math.nan), [])
        self.assertAlmostEqual(self.drive(50., math.nan)[-1].gamma, .5, places=3)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
