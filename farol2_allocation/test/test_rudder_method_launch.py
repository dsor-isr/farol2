"""Both rudder methods can be selected at startup and through ROS parameters."""

import math
import time
import unittest

from farol2_interfaces.msg import ControlSurfaceAngle, NavigationState

from geometry_msgs.msg import TransformStamped

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import launch_testing
import launch_testing.actions

import pytest

import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

from std_msgs.msg import Float32, Int8

from tf2_ros import StaticTransformBroadcaster


@pytest.mark.launch_test
def generate_test_description():
    """Start calibrated fixed/flow nodes and one legacy uncalibrated node."""
    actions = [DeclareLaunchArgument('node_executable'), DeclareLaunchArgument('config_template')]
    for namespace in ('rudder_fixed', 'rudder_flow', 'rudder_uncalibrated'):
        params = {
            'allocation.thrusters.base_frame': namespace + '_base',
            'allocation.thrusters.frames': [namespace + '_port', namespace + '_starboard'],
            'rpm_conversion.mode': 1,
            'allocation.model.K_L': 0.0 if namespace == 'rudder_uncalibrated' else 2.0,
            'allocation.model.K_D0': 0.1, 'allocation.model.K_D1': 0.8,
        }
        if namespace == 'rudder_flow':
            params['allocation.rudder.method'] = 'flow_model'
        actions.append(Node(
            package='farol2_allocation', executable=LaunchConfiguration('node_executable'),
            namespace=namespace, name='actuator_allocation',
            parameters=[LaunchConfiguration('config_template'), params]))
    actions.append(launch_testing.actions.ReadyToTest())
    return LaunchDescription(actions)


class TestRudderMethod(unittest.TestCase):
    """Check selection through the real parameter service and actuator output."""

    def test_startup_selection_live_switch_and_rejected_updates(self):
        """Exercise both methods, calibration validation, and mission inhibition."""
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('rudder_method_probe')
        self.addCleanup(node.destroy_node)
        commands = {'rudder_fixed': [], 'rudder_flow': []}
        broadcaster = StaticTransformBroadcaster(node)
        transforms = []
        publishers = {}
        for namespace in commands:
            node.create_subscription(
                ControlSurfaceAngle, '/' + namespace + '/control_surface_angle',
                lambda msg, key=namespace: commands[key].append(msg), 10)
            publishers[namespace] = (
                node.create_publisher(NavigationState, '/' + namespace + '/nav_state', 1),
                node.create_publisher(Float32, '/' + namespace + '/torque_z', 1),
                node.create_publisher(Int8, '/' + namespace + '/mission_status', 1))
            for frame, y in (('port', -0.3), ('starboard', 0.3)):
                transform = TransformStamped()
                transform.header.stamp = node.get_clock().now().to_msg()
                transform.header.frame_id = namespace + '_base'
                transform.child_frame_id = namespace + '_' + frame
                transform.transform.translation.y = y
                transform.transform.rotation.w = 1.0
                transforms.append(transform)
        broadcaster.sendTransform(transforms)

        state = NavigationState()
        state.velocity_through_water.x = 1.0
        mission = 1

        def publish():
            for nav_pub, torque_pub, mission_pub in publishers.values():
                nav_pub.publish(state)
                torque_pub.publish(Float32(data=1.0))
                mission_pub.publish(Int8(data=mission))

        timer = node.create_timer(0.03, publish)

        def expect_angle(namespace, angle):
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
                if commands[namespace] and math.isclose(
                        commands[namespace][-1].angle[0], angle, abs_tol=1e-6):
                    return
            self.fail(f'{namespace} did not reach rudder angle {angle}')

        fixed_angle = math.degrees(1.0 / 7.0)
        expect_angle('rudder_fixed', fixed_angle)
        expect_angle('rudder_flow', math.degrees(0.125))

        def set_method(namespace, value):
            client = AsyncParameterClient(node, '/' + namespace + '/actuator_allocation')
            self.assertTrue(client.wait_for_services(timeout_sec=5.0))
            future = client.set_parameters_atomically([
                Parameter('allocation.rudder.method', value=value)])
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            self.assertTrue(future.done())
            result = future.result().result
            return result

        self.assertTrue(set_method('rudder_fixed', 'flow_model').successful)
        commands['rudder_fixed'].clear()
        expect_angle('rudder_fixed', math.degrees(0.125))
        state.velocity_through_water.x = 2.0
        expect_angle('rudder_fixed', math.degrees(0.03125))
        expect_angle('rudder_flow', math.degrees(0.03125))

        self.assertFalse(set_method('rudder_fixed', 'unknown').successful)
        self.assertFalse(set_method('rudder_fixed', 1).successful)
        self.assertFalse(set_method('rudder_uncalibrated', 'flow_model').successful)
        commands['rudder_fixed'].clear()
        expect_angle('rudder_fixed', math.degrees(0.03125))

        self.assertTrue(set_method('rudder_fixed', 'fixed_gain').successful)
        commands['rudder_fixed'].clear()
        expect_angle('rudder_fixed', fixed_angle)
        state.velocity_through_water.x = 0.0
        expect_angle('rudder_flow', 0.0)
        state.velocity_through_water.x = float('nan')
        commands['rudder_fixed'].clear()
        commands['rudder_flow'].clear()
        expect_angle('rudder_fixed', fixed_angle)
        expect_angle('rudder_flow', 0.0)
        mission = 0
        expect_angle('rudder_fixed', 0.0)
        timer.cancel()
