"""Three CPF participants form fleets and exchange gamma through DDS; /clock drives every timeout."""
import math
import time
import unittest

from farol2_cpf.msg import CpfFleet, CpfGamma
from farol2_cpf.srv import SetFleet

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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from rosgraph_msgs.msg import Clock

from std_msgs.msg import Float32, Int8

from std_srvs.srv import Trigger


VEHICLES = ['mred0', 'myellow1', 'mblack2']


@pytest.mark.launch_test
def generate_test_description():
    """Launch three CPF participants, /<vehicle>/cpf, in no fleet."""
    nodes = []
    for vehicle in VEHICLES:
        nodes.append(Node(
            package='farol2_cpf', executable=LaunchConfiguration('node_executable'),
            namespace=vehicle, name='cpf',
            parameters=[{
                'use_sim_time': True, 'node_frequency': 20.,
                'gains.event_triggered.k_epsilon': .3,
                'gains.event_triggered.c0': .0001, 'gains.event_triggered.c1': 0.,
                'local_timeout': .3, 'peer_timeout': .8, 'max_broadcast_interval': .2,
            }]))
    return LaunchDescription([
        DeclareLaunchArgument('node_executable'), *nodes,
        launch_testing.actions.ReadyToTest(),
    ])


class TestFleet(unittest.TestCase):
    """Exercise the complete DDS coordination and recovery workflow."""

    def test_three_vehicle_coordination_and_recovery(self):
        """Form a fleet, coordinate, recover from stale data and clock rewind, change fleet."""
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
        pair_broadcasts = []
        node.create_subscription(CpfGamma, '/cpf/pair/gamma', pair_broadcasts.append, 100)
        fleets = {}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for vehicle in VEHICLES:
            node.create_subscription(CpfFleet, f'/{vehicle}/cpf/fleet',
                                     lambda msg, v=vehicle: fleets.update({v: msg}), latched)
        starts = [node.create_client(Trigger, f'/{v}/cpf/Start') for v in VEHICLES]
        stops = [node.create_client(Trigger, f'/{v}/cpf/Stop') for v in VEHICLES]
        set_fleets = [node.create_client(SetFleet, f'/{v}/cpf/SetFleet') for v in VEHICLES]
        parameter_node = '/mred0/cpf'
        set_parameters = node.create_client(SetParameters, parameter_node + '/set_parameters')
        set_atomically = node.create_client(
            SetParametersAtomically, parameter_node + '/set_parameters_atomically')
        get_parameters = node.create_client(GetParameters, parameter_node + '/get_parameters')
        for client in [*starts, *stops, *set_fleets, set_parameters, set_atomically,
                       get_parameters]:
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

        def fleet(i, name='test', members=VEHICLES, matrix=()):
            return call(set_fleets[i], SetFleet.Request(
                fleet=name, members=list(members), adjacency_matrix=list(matrix)))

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
        # Every vehicle starts in no fleet, where CPF cannot start.
        self.assertEqual({v: m.fleet for v, m in fleets.items()}, {v: '' for v in VEHICLES})
        self.assertFalse(call(starts[0], Trigger.Request()).success)
        # A fleet needs a valid name, unique members including the vehicle, and a matching matrix.
        for name, members, matrix in [('2bad', VEHICLES, ()), ('bad-name', VEHICLES, ()),
                                      ('test', VEHICLES[1:], ()), ('test', VEHICLES[:1], ()),
                                      ('test', ['mred0', 'mred0', 'myellow1'], ()),
                                      ('test', VEHICLES, [0, 1, 1, 0])]:
            self.assertFalse(fleet(0, name, members, matrix).success)
        responses = [fleet(i) for i in range(3)]
        self.assertTrue(all(r.success for r in responses))
        self.assertIn('member 1 of 3', responses[0].message)
        spin(.4)  # The new fleet topic is discovered.
        self.assertEqual(fleets['myellow1'].fleet, 'test')
        self.assertEqual(list(fleets['myellow1'].members), VEHICLES)
        self.assertEqual(list(fleets['myellow1'].adjacency_matrix), [0, 1, 1, 1, 0, 1, 1, 1, 0])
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
        self.assertEqual({m.vehicle for m in broadcasts if m.active}, set(VEHICLES))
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

        # A new topology for the same fleet and members applies while CPF runs.
        disconnected = [0] * 9
        self.assertTrue(fleet(0, matrix=disconnected).success)
        for _ in range(3):
            step()
        self.assertEqual(corrections[0][-1], 0.)
        self.assertFalse(fleet(0, matrix=[0, 1, 1, 0]).success)
        # Other members, another fleet, or leaving are refused while CPF runs.
        for name, members in [('test', VEHICLES[:2]), ('other', VEHICLES), ('', ())]:
            refused = fleet(0, name, members)
            self.assertFalse(refused.success)
            self.assertIn('running', refused.message)
        self.assertEqual(fleets['mred0'].fleet, 'test')
        self.assertTrue(fleet(0, matrix=[0, 1, 1, 1, 0, 1, 1, 1, 0]).success)

        for _ in range(240):
            step(integrate=True)
        self.assertLess(max(gamma) - min(gamma), .01)

        self.assertTrue(call(stops[1], Trigger.Request()).success)
        spin()
        self.assertEqual(corrections[1][-1], 0.)
        self.assertFalse([m for m in broadcasts if m.vehicle == 'myellow1'][-1].active)
        # Local-data loss withdraws a participant and clears its correction.
        for _ in range(12):
            step(present=(0, 1))
        self.assertEqual(corrections[2][-1], 0.)
        self.assertFalse([m for m in broadcasts if m.vehicle == 'mblack2'][-1].active)
        for _ in range(8):
            step()
        self.assertTrue([m for m in broadcasts if m.vehicle == 'mblack2'][-1].active)
        # Mission exit stops CPF as well as an explicit Stop.
        missions[0].publish(Int8(data=0))
        spin(.1)
        self.assertEqual(corrections[0][-1], 0.)
        self.assertFalse([m for m in broadcasts if m.vehicle == 'mred0'][-1].active)
        self.assertTrue(call(starts[0], Trigger.Request()).success)
        # Rewinding simulation time must reset predictor state, without requiring a restart.
        sim_time = .1
        for _ in range(12):
            step()
        self.assertTrue(any(m.active and m.vehicle == 'mred0' and m.header.stamp.sec < 1
                            for m in broadcasts))

        # Stopped, the fleet can change: mblack2 leaves, the other two form fleet pair,
        # which moves them to /cpf/pair/gamma.
        for client in stops:
            self.assertTrue(call(client, Trigger.Request()).success)
        self.assertIn('left fleet test', fleet(2, '').message)
        self.assertTrue(all(fleet(i, 'pair', VEHICLES[:2]).success for i in (0, 1)))
        spin(.4)
        self.assertEqual(fleets['mblack2'].fleet, '')
        self.assertEqual(list(fleets['mred0'].members), VEHICLES[:2])
        self.assertFalse(call(starts[2], Trigger.Request()).success)  # In no fleet now.
        before = len(broadcasts)
        for client in starts[:2]:
            self.assertTrue(call(client, Trigger.Request()).success)
        for _ in range(20):
            step()
        self.assertEqual({m.vehicle for m in pair_broadcasts if m.active}, set(VEHICLES[:2]))
        self.assertFalse([m for m in broadcasts[before:] if m.active])
        self.assertTrue(all(math.isfinite(values[-1]) for values in corrections))
