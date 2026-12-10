"""Three CPF participants exchange gamma through DDS; /clock drives every timeout."""
import math
import time
import unittest

from farol2_cpf.msg import CpfGamma
from farol2_cpf.srv import ChangeTopology

from farol2_planning.msg import PathData

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import launch_testing
import launch_testing.actions

import pytest

from rcl_interfaces.srv import GetParameters, SetParameters, SetParametersAtomically

import rclpy
from rclpy.parameter import Parameter

from rosgraph_msgs.msg import Clock

from std_msgs.msg import Float32, Int8

from std_srvs.srv import Trigger


VEHICLES = ['mred0', 'myellow1', 'mblack2']


@pytest.mark.launch_test
def generate_test_description():
    """Launch three CPF participants on a shared test fleet topic."""
    nodes = []
    for vehicle_id, vehicle in enumerate(VEHICLES):
        nodes.append(Node(
            package='farol2_cpf', executable=LaunchConfiguration('node_executable'),
            namespace=f'{vehicle}/cooperative', name='cpf',
            parameters=[{
                'vehicle_id': vehicle_id, 'use_sim_time': True, 'node_frequency': 20.,
                'gains.event_triggered.k_epsilon': .3,
                'gains.event_triggered.c0': .0001, 'gains.event_triggered.c1': 0.,
                'local_timeout': .3, 'peer_timeout': .8, 'max_broadcast_interval': .2,
            }], remappings=[
                ('network_gamma', '/cpf/test/gamma'),
                ('path_data', f'/{vehicle}/path_following/path_data'),
                ('vc', f'/{vehicle}/path_following/vc'),
                ('mission_status', f'/{vehicle}/mission_status'),
            ]))
    return LaunchDescription([
        DeclareLaunchArgument('node_executable'), *nodes,
        launch_testing.actions.ReadyToTest(),
    ])


class TestFleet(unittest.TestCase):
    """Exercise the complete DDS coordination and recovery workflow."""

    def test_three_vehicle_coordination_and_recovery(self):
        """Coordinate three progress states and recover from stale data and clock rewind."""
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('cpf_test')
        self.addCleanup(node.destroy_node)
        clock = node.create_publisher(Clock, '/clock', 10)
        paths = [node.create_publisher(PathData, f'/{v}/path_following/path_data', 1)
                 for v in VEHICLES]
        missions = [node.create_publisher(Int8, f'/{v}/mission_status', 1) for v in VEHICLES]
        corrections = [[0.] for _ in VEHICLES]
        for i, vehicle in enumerate(VEHICLES):
            node.create_subscription(Float32, f'/{vehicle}/path_following/vc',
                                     lambda msg, i=i: corrections[i].append(msg.data), 10)
        broadcasts = []
        node.create_subscription(CpfGamma, '/cpf/test/gamma', broadcasts.append, 100)
        starts = [node.create_client(Trigger, f'/{v}/cooperative/start') for v in VEHICLES]
        stops = [node.create_client(Trigger, f'/{v}/cooperative/stop') for v in VEHICLES]
        topology = node.create_client(ChangeTopology, '/mred0/cooperative/change_topology')
        parameter_node = '/mred0/cooperative/cpf'
        set_parameters = node.create_client(SetParameters, parameter_node + '/set_parameters')
        set_atomically = node.create_client(
            SetParametersAtomically, parameter_node + '/set_parameters_atomically')
        get_parameters = node.create_client(GetParameters, parameter_node + '/get_parameters')
        for client in [*starts, *stops, topology, set_parameters, set_atomically, get_parameters]:
            self.assertTrue(client.wait_for_service(timeout_sec=15))

        def spin(duration=.04):
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.005)

        def call(client, request):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=4)
            self.assertTrue(future.done())
            return future.result()

        gamma = [0., .2, .4]
        sim_time = 1.

        def step(present=(0, 1, 2), integrate=False):
            nonlocal sim_time
            sim_time += .05
            stamp = Clock()
            stamp.clock.sec = int(sim_time)
            stamp.clock.nanosec = int((sim_time - int(sim_time)) * 1e9)
            clock.publish(stamp)
            for i in present:
                paths[i].publish(PathData(gamma=gamma[i], vd=.1))
            spin()
            if integrate:
                for i in present:
                    gamma[i] += .05 * (.1 + corrections[i][-1])

        spin(.4)  # Discovery, including test publishers/subscribers.
        for _ in range(5):
            step()
        self.assertFalse(any(msg.active for msg in broadcasts))  # Starts disabled.
        for client in starts[:2]:
            self.assertTrue(call(client, Trigger.Request()).success)
            self.assertTrue(call(client, Trigger.Request()).success)  # Idempotent.
        for _ in range(8):
            step()
        self.assertTrue(call(starts[2], Trigger.Request()).success)  # Late participant.
        for _ in range(10):
            step()
        self.assertGreater(corrections[0][-1], 0.)
        self.assertLess(corrections[2][-1], 0.)
        self.assertEqual({m.vehicle_id for m in broadcasts if m.active}, {0, 1, 2})
        self.assertTrue(all(math.isfinite(values[-1]) for values in corrections))

        gain_names = ['gains.event_triggered.' + name
                      for name in ('k_epsilon', 'c0', 'c1', 'alpha')]

        def gains():
            return [value.double_value for value in call(
                get_parameters, GetParameters.Request(names=gain_names)).values]

        def atomic(values):
            return call(set_atomically, SetParametersAtomically.Request(parameters=[
                Parameter(name, value=value).to_parameter_msg() for name, value in values
            ])).result

        # The same single-parameter service used by `ros2 param set`, during coordination.
        before = corrections[0][-1]
        result = call(set_parameters, SetParameters.Request(parameters=[
            Parameter(gain_names[0], value=.6).to_parameter_msg()]))
        self.assertTrue(result.results[0].successful)
        self.assertEqual(gains()[0], .6)
        for _ in range(3):
            step()
        self.assertGreater(corrections[0][-1], 1.6 * before)
        self.assertTrue(atomic([(gain_names[0], 0.)]).successful)
        for _ in range(3):
            step()
        self.assertEqual(corrections[0][-1], 0.)
        configured = [.3, .0002, .0001, .5]
        self.assertTrue(atomic(list(zip(gain_names, configured))).successful)
        self.assertEqual(gains(), configured)
        for _ in range(3):
            step()
        self.assertGreater(corrections[0][-1], 0.)  # No Start call needed after retuning.

        # A bad value anywhere must reject the entire batch, leaving ROS and controller aligned.
        for name in gain_names:
            for value in (-1., float('nan'), float('inf'), -float('inf')):
                result = atomic([(gain_names[0], .9), (name, value)])
                self.assertFalse(result.successful)
                self.assertEqual(gains(), configured)
        for forbidden in [('node_frequency', 30.), (gain_names[0], 1),
                          ('adjacency_matrix', [0, 1, 1, 0])]:
            result = atomic([(gain_names[0], .9), forbidden])
            self.assertFalse(result.successful)
            self.assertEqual(gains(), configured)
        for _ in range(3):
            step()
        self.assertLess(corrections[0][-1], 1.5 * before)  # Rejected .9 gain never applied.

        # Topology and gains can also be updated together without breaking the existing service.
        disconnected = [0] * 9
        self.assertTrue(atomic([
            (gain_names[0], .6), ('adjacency_matrix', disconnected)]).successful)
        for _ in range(3):
            step()
        self.assertEqual(corrections[0][-1], 0.)
        self.assertTrue(atomic([(gain_names[0], .3)]).successful)

        bad = call(topology, ChangeTopology.Request(adjacency_matrix=[0, 1, 1, 0]))
        self.assertFalse(bad.success)
        self.assertTrue(call(topology, ChangeTopology.Request(
            adjacency_matrix=disconnected)).success)
        for _ in range(3):
            step()
        self.assertEqual(corrections[0][-1], 0.)
        self.assertTrue(call(topology, ChangeTopology.Request(
            adjacency_matrix=[0, 1, 1, 1, 0, 1, 1, 1, 0])).success)

        for _ in range(240):
            step(integrate=True)
        self.assertLess(max(gamma) - min(gamma), .01)

        self.assertTrue(call(stops[1], Trigger.Request()).success)
        spin()
        self.assertEqual(corrections[1][-1], 0.)
        self.assertFalse([m for m in broadcasts if m.vehicle_id == 1][-1].active)
        # Local-data loss withdraws a participant and clears its correction.
        for _ in range(12):
            step(present=(0, 1))
        self.assertEqual(corrections[2][-1], 0.)
        self.assertFalse([m for m in broadcasts if m.vehicle_id == 2][-1].active)
        for _ in range(8):
            step()
        self.assertTrue([m for m in broadcasts if m.vehicle_id == 2][-1].active)
        # Mission exit stops CPF as well as an explicit Stop.
        missions[0].publish(Int8(data=0))
        spin(.1)
        self.assertEqual(corrections[0][-1], 0.)
        self.assertFalse([m for m in broadcasts if m.vehicle_id == 0][-1].active)
        self.assertTrue(call(starts[0], Trigger.Request()).success)
        # Rewinding simulation time must reset predictor state, without requiring a restart.
        sim_time = .1
        for _ in range(12):
            step()
        self.assertTrue(any(m.active and m.vehicle_id == 0 and m.header.stamp.sec < 1
                            for m in broadcasts))
