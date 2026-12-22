"""Exercise held references, real inner-loop ownership, and deferred mode replies."""
import math
from pathlib import Path
import time
import unittest

from farol2_inner_loop.msg import InnerLoopStatus
from farol2_inner_loop.srv import SetModes
from farol2_interfaces.msg import NavigationState
from farol2_planning.msg import VerticalManagerStatus
from farol2_planning.srv import DiveToAltitude, DiveToDepth
from geometry_msgs.msg import Vector3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    nodes = [DeclareLaunchArgument('node_executable')]
    for namespace in ('vertical_real', 'vertical_asv', 'vertical_mock'):
        nodes.append(Node(
            package='farol2_planning', executable=LaunchConfiguration('node_executable'),
            namespace=namespace, parameters=[{
                'service_timeout': .6, 'status_timeout': .6, 'nav_timeout': .3,
                'target_tolerance': .1,
            }], remappings=[('inner_loop_set_modes', 'set_modes'),
                            ('inner_loop_status', 'inner_status')]))
    params = {
        'ref_timeout': .3, 'nav_timeout': .3,
        'vehicle.linear_axes': ['surge', 'sway', 'heave'],
        'vehicle.angular_axes': ['yaw'],
        'available_modes.vertical': ['idle', 'depth', 'altitude'],
        'startup_modes.velocity': 'velocity_water_2d',
    }
    for channel in ('surge', 'depth', 'altitude'):
        params.update({channel + '.kp': 2., channel + '.ki': 0., channel + '.kd': 0.,
                       channel + '.use_ref_lpf': False,
                       channel + '.delta_implementation': False})
    nodes.extend([
        Node(package='farol2_inner_loop', executable='inner_loop_node',
             namespace='vertical_real', parameters=[params],
             remappings=[('status', 'inner_status')]),
        Node(package='farol2_inner_loop', executable='inner_loop_node',
             namespace='vertical_asv', remappings=[('status', 'inner_status')]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(__file__).resolve().parents[1] / 'launch/farol2_planning.launch.py')),
            launch_arguments={'vehicle_name': 'myellow', 'vehicle_id': '79'}.items()),
        Node(package='farol2_inner_loop', executable='inner_loop_node',
             namespace='myellow79', parameters=[params], remappings=[
                 ('depth_ref', 'inner_loop/ref/depth'),
                 ('altitude_ref', 'inner_loop/ref/altitude'),
                 ('nav_state', 'nav/filter/state'),
                 ('status', 'inner_loop/status'), ('set_modes', 'inner_loop/set_modes')]),
        launch_testing.actions.ReadyToTest(),
    ])
    return LaunchDescription(nodes)


class TestVerticalManager(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def probe(self, namespace):
        node = rclpy.create_node('probe', namespace=namespace)
        self.addCleanup(node.destroy_node)
        self.node = node
        self.statuses, self.inner, self.depths, self.altitudes, self.forces = [], [], [], [], []
        node.create_subscription(VerticalManagerStatus, 'vertical_status', self.statuses.append,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(InnerLoopStatus, 'inner_status', self.inner.append, 10)
        node.create_subscription(Float32, 'depth_ref', self.depths.append, 10)
        node.create_subscription(Float32, 'altitude_ref', self.altitudes.append, 10)
        node.create_subscription(Float32, 'thrust_z', self.forces.append, 10)
        self.clients = {
            'depth': node.create_client(DiveToDepth, 'dive_to_depth'),
            'altitude': node.create_client(DiveToAltitude, 'dive_to_altitude'),
            'surface': node.create_client(Trigger, 'surface'),
            'modes': node.create_client(SetModes, 'set_modes'),
        }
        for key in ('depth', 'altitude', 'surface'):
            self.assertTrue(self.clients[key].wait_for_service(timeout_sec=10))

    def pump(self, seconds=.25):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.01)

    def send(self, key, **fields):
        client = self.clients[key]
        return client.call_async(client.srv_type.Request(**fields))

    def result(self, future, timeout=3):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), 'Service response did not arrive')
        return future.result()

    def call(self, key, **fields):
        return self.result(self.send(key, **fields))

    def test_real_controller_lifecycle(self):
        self.probe('vertical_real')
        nav_pub = self.node.create_publisher(NavigationState, 'nav_state', 1)
        velocity = self.node.create_publisher(Vector3, 'velocity_ref', 1)
        nav = NavigationState(depth=1., altimeter=5.)
        # Depth control must work without a vertical velocity measurement.
        nav.velocity_over_ground.z = float('nan')
        command = Vector3(x=.3, z=0.)
        nav_timer = self.node.create_timer(.03, lambda: nav_pub.publish(nav))
        self.node.create_timer(.03, lambda: velocity.publish(command))
        self.pump(.4)
        self.assertEqual(self.statuses[-1].state, 'idle')
        self.assertFalse(self.depths)
        self.assertFalse(self.altitudes)
        for target in (-1., float('nan'), float('inf')):
            self.assertFalse(self.call('depth', depth=target).success)
        for target in (-1., 0., float('nan'), float('inf')):
            self.assertFalse(self.call('altitude', altitude=target).success)

        self.assertTrue(self.call('depth', depth=3.).success)
        self.pump(.8)  # Longer than the inner-loop reference timeout.
        self.assertEqual(self.inner[-1].vertical_mode, 'depth')
        self.assertEqual(self.inner[-1].velocity_mode, 'velocity_water_2d')
        self.assertEqual(self.inner[-1].attitude_reference_mode, 'attitude')
        self.assertTrue(self.inner[-1].active[0])  # Horizontal references remain effective.
        self.assertTrue(self.inner[-1].active[2])
        self.assertAlmostEqual(self.forces[-1].data, 4.)
        self.assertGreater(len(self.depths), 5)
        self.assertEqual(self.statuses[-1].state, 'tracking')
        nav.depth = 3.05
        self.pump()
        self.assertTrue(self.statuses[-1].reached)
        self.assertTrue(self.statuses[-1].reference_active)
        nav.depth = float('nan')
        self.pump()
        self.assertEqual(self.statuses[-1].state, 'waiting')
        self.assertFalse(self.statuses[-1].reached)
        self.assertTrue(math.isnan(self.statuses[-1].measurement))
        nav.depth = 3.

        self.assertTrue(self.call('altitude', altitude=2.).success)
        self.pump()
        count = len(self.depths)
        self.pump(.4)
        self.assertEqual(len(self.depths), count)
        self.assertEqual(self.inner[-1].vertical_mode, 'altitude')
        self.assertAlmostEqual(self.forces[-1].data, 6.)
        self.assertAlmostEqual(self.altitudes[-1].data, 2.)

        self.assertTrue(self.call('surface').success)
        self.pump()
        self.assertAlmostEqual(self.depths[-1].data, 0.)
        self.assertAlmostEqual(self.forces[-1].data, -6.)
        self.assertEqual(self.inner[-1].velocity_mode, 'velocity_water_2d')
        # Stale navigation cannot report arrival; the inner loop inhibits thrust.
        nav_timer.cancel()
        self.pump(.5)
        self.assertEqual(self.statuses[-1].state, 'waiting')
        self.assertFalse(self.statuses[-1].reached)
        self.assertFalse(self.inner[-1].active[2])
        nav_timer.reset()

        # Near the surface, release control and keep completion latched.
        nav.depth = .05
        self.pump(.4)
        self.assertEqual(self.statuses[-1].state, 'reached')
        self.assertTrue(self.statuses[-1].reached)
        self.assertFalse(self.statuses[-1].reference_active)
        self.assertEqual(self.inner[-1].vertical_mode, 'idle')
        self.assertFalse(self.inner[-1].active[2])
        count = len(self.depths)
        nav.depth = 1.
        self.pump(.4)
        self.assertEqual(len(self.depths), count)
        self.assertEqual(self.statuses[-1].state, 'reached')
        nav.depth = .05
        self.pump()
        self.assertTrue(self.call('surface').success)
        self.pump()
        self.assertEqual(len(self.depths), count)  # No zero-depth pulse when already surfaced.

        # A manual nonzero heave command takes ownership; no automatic re-enable.
        self.assertTrue(self.call('modes', velocity_mode='velocity_water_3d').success)
        self.pump()
        self.assertTrue(self.call('depth', depth=2.).success)
        self.pump()
        command.z = .5
        self.pump(.4)
        self.assertEqual(self.inner[-1].vertical_mode, 'idle')
        self.assertEqual(self.statuses[-1].state, 'failed')
        self.assertIn('overridden', self.statuses[-1].message)
        self.assertFalse(self.statuses[-1].reference_active)
        count = len(self.depths)
        rejected = self.call('depth', depth=2.)
        self.assertFalse(rejected.success)
        self.assertIn('heave', rejected.message)
        command.z = 0.
        self.pump(.4)
        self.assertEqual(len(self.depths), count)
        self.assertEqual(self.inner[-1].vertical_mode, 'idle')

    def test_vehicle_without_vertical_control_rejects(self):
        self.probe('vertical_asv')
        self.pump(.4)
        for key, fields in [('depth', {'depth': 2.}), ('altitude', {'altitude': 2.}),
                            ('surface', {})]:
            response = self.call(key, **fields)
            self.assertFalse(response.success)
            self.assertIn('unavailable', response.message)
        self.assertFalse(self.depths)
        self.assertFalse(self.altitudes)

    def test_planning_launch_vehicle_wiring(self):
        self.node = rclpy.create_node('launch_probe', namespace='myellow79')
        self.addCleanup(self.node.destroy_node)
        nav_pub = self.node.create_publisher(NavigationState, 'nav/filter/state', 1)
        nav = NavigationState(depth=1.)
        self.node.create_timer(.03, lambda: nav_pub.publish(nav))
        statuses, references = [], []
        self.node.create_subscription(VerticalManagerStatus, 'planning/vertical_status',
                                      statuses.append, 10)
        self.node.create_subscription(Float32, 'inner_loop/ref/depth', references.append, 10)
        client = self.node.create_client(DiveToDepth, 'planning/dive_to_depth')
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        self.pump(.4)
        self.assertTrue(self.result(client.call_async(DiveToDepth.Request(depth=3.))).success)
        self.pump(.5)
        self.assertTrue(statuses[-1].reference_active)
        self.assertEqual(statuses[-1].state, 'tracking')
        self.assertAlmostEqual(references[-1].data, 3.)
        surface = self.node.create_client(Trigger, 'planning/surface')
        self.assertTrue(self.result(surface.call_async(Trigger.Request())).success)
        nav.depth = .05
        self.pump(.4)
        self.assertFalse(statuses[-1].reference_active)
        self.assertTrue(statuses[-1].reached)

    def test_deferred_replies_and_failures(self):
        self.probe('vertical_mock')
        self.assertFalse(self.call('depth', depth=2.).success)  # No status.
        status_pub = self.node.create_publisher(InnerLoopStatus, 'inner_status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        status = InnerLoopStatus(vertical_mode='idle')
        status.active[2] = True
        status.source[2] = 'depth'
        status_timer = self.node.create_timer(.03, lambda: status_pub.publish(status))
        nav_pub = self.node.create_publisher(NavigationState, 'nav_state', 1)
        nav = NavigationState(depth=2.)
        self.node.create_timer(.03, lambda: nav_pub.publish(nav))
        self.pump()
        self.assertFalse(self.call('depth', depth=2.).success)  # No service.
        requests, delayed = [], []
        delay, accept = False, True

        async def select(request, response):
            requests.append(request)
            if delay:
                gate = Future()
                delayed.append(gate)
                await gate
            response.success = accept
            response.message = 'accepted' if accept else 'unavailable mode'
            if accept:
                status.vertical_mode = request.vertical_mode
                status.source[2] = request.vertical_mode
            return response

        self.node.create_service(SetModes, 'set_modes', select,
                                 callback_group=ReentrantCallbackGroup())
        self.assertTrue(self.clients['modes'].wait_for_service(timeout_sec=5))
        self.assertTrue(self.call('depth', depth=2.).success)
        self.pump()
        self.assertEqual(requests[-1].velocity_mode, '')
        self.assertEqual(requests[-1].attitude_mode, '')

        # The old target keeps streaming while a new mode is being selected.
        delay = True
        count = len(self.depths)
        change = self.send('altitude', altitude=4.)
        self.pump(.25)
        self.assertFalse(change.done())
        self.assertGreater(len(self.depths), count)
        self.assertFalse(self.altitudes)
        self.assertFalse(self.call('depth', depth=9.).success)  # Busy.
        accept = False
        delayed.pop(0).set_result(None)
        self.assertFalse(self.result(change).success)
        self.pump()
        self.assertTrue(self.statuses[-1].reference_active)
        self.assertEqual(self.statuses[-1].mode, 'depth')
        self.assertAlmostEqual(self.depths[-1].data, 2.)

        # Surface completion preempts an in-flight selection; late replies cannot revive it.
        accept = True
        change = self.send('altitude', altitude=4.)
        self.pump(.1)
        nav.depth = .05
        self.pump(.1)
        surface = self.send('surface')
        self.pump(.1)
        self.assertFalse(self.result(change).success)
        count = len(self.depths)
        self.pump(.1)
        self.assertEqual(len(self.depths), count)
        self.assertEqual(len(delayed), 2)
        delayed.pop(0).set_result(None)
        self.pump(.1)
        delayed.pop(0).set_result(None)
        self.assertTrue(self.result(surface).success)
        self.pump()
        self.assertFalse(self.statuses[-1].reference_active)
        self.assertFalse(self.altitudes)
        self.assertTrue(self.statuses[-1].reached)

        # A timed-out remote call has an uncertain outcome; withdraw references.
        change = self.send('depth', depth=7.)
        response = self.result(change)
        self.assertFalse(response.success)
        self.assertIn('timed out', response.message)
        self.pump()
        self.assertEqual(self.statuses[-1].state, 'failed')
        delayed.pop(0).set_result(None)
        self.pump()
        self.assertFalse(self.statuses[-1].reference_active)

        delay = False
        nav.depth = 2.
        self.assertTrue(self.call('depth', depth=2.).success)
        self.pump()
        status_timer.cancel()
        self.pump(.8)
        self.assertEqual(self.statuses[-1].state, 'failed')
        self.assertIn('status timed out', self.statuses[-1].message)
        self.assertFalse(self.statuses[-1].reference_active)
        count = len(self.depths)
        self.assertFalse(self.call('surface').success)
        status_timer.reset()
        self.pump()
        self.assertEqual(len(self.depths), count)

        # Withdraw the stream even if the final idle request times out.
        self.assertTrue(self.call('depth', depth=2.).success)
        self.pump()
        nav.depth = .05
        self.pump()
        delay = True
        self.assertFalse(self.call('surface').success)
        self.pump()
        self.assertFalse(self.statuses[-1].reference_active)
        self.assertEqual(self.statuses[-1].state, 'failed')
        delayed.pop(0).set_result(None)
        self.pump()
        self.assertFalse(self.statuses[-1].reference_active)
