"""Direct inner-loop RPM and force allocation share one actuator command topic."""
import time
import unittest

from farol2_inner_loop.msg import InnerLoopStatus
from farol2_inner_loop.srv import SetModes
from farol2_interfaces.msg import ControlSurfaceAngle, NavigationState, ThrusterRPM
from geometry_msgs.msg import TransformStamped, Vector3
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
from tf2_ros import StaticTransformBroadcaster


@pytest.mark.launch_test
def generate_test_description():
    nodes = [DeclareLaunchArgument('node_executable')]
    for namespace in ('rpm_force', 'rpm_direct', 'rpm_rudder'):
        params = {
            'node_frequency': 10.,
            'allocation.type': 'thrust_rudder' if namespace == 'rpm_rudder' else 'thrust',
            'allocation.thrusters.base_frame': namespace + '_base',
            'allocation.thrusters.frames': [namespace + '_port', namespace + '_starboard'],
            'rpm_conversion.coef_fwd': [0.00000177778, 0., 0.],
            'rpm_conversion.coef_bwd': [-0.00000177778, 0., 0.],
            'rpm_conversion.max_rpm': 5000., 'rpm_conversion.min_rpm': -5000.,
        }
        if namespace == 'rpm_rudder':
            params.update({
                'rpm_conversion.mode': 1, 'rpm_conversion.rho': 1025.,
                'rpm_conversion.K_T_BP': .06, 'rpm_conversion.prop_pitch': .38,
                'rpm_conversion.D': .43,
                'allocation.rudder.limits.min': -36., 'allocation.rudder.limits.max': 36.,
                'allocation.rudder.cm_distance': 4.,
                'allocation.model.K_s': 1., 'allocation.model.K_L': 0.,
                'allocation.model.K_D0': 0., 'allocation.model.K_D1': 0.,
            })
        nodes.append(Node(
            package='farol2_allocation', executable=LaunchConfiguration('node_executable'),
            namespace=namespace, parameters=[params],
            remappings=[('inner_loop_status', 'status')]))
        if namespace != 'rpm_force':
            nodes.append(Node(
                package='farol2_inner_loop', executable='inner_loop_node',
                namespace=namespace, parameters=[{
                    'node_frequency': 10., 'ref_timeout': .3,
                    'vehicle.linear_axes': ['surge'], 'vehicle.angular_axes': ['yaw'],
                    'available_modes.velocity': ['open_loop', 'velocity_water_2d'],
                    'startup_modes.velocity': 'open_loop',
                    'open_loop.max_rpm': [2200., 2200.],
                    'open_loop.require_mission_active': True,
                    'surge.kp': 2., 'surge.ki': 0., 'surge.kd': 0.,
                    'surge.delta_implementation': False, 'surge.use_ref_lpf': False,
                    'yaw.kp': 2., 'yaw.ki': 0., 'yaw.kd': 0.,
                    'yaw.delta_implementation': False, 'yaw.use_ref_lpf': False,
                }]))
    nodes.append(launch_testing.actions.ReadyToTest())
    return LaunchDescription(nodes)


class TestRpmOwnership(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def probe(self, namespace):
        self.node = rclpy.create_node('probe', namespace=namespace)
        self.addCleanup(self.node.destroy_node)
        broadcaster = StaticTransformBroadcaster(self.node)
        transforms = []
        for frame, y in [('port', -.3), ('starboard', .3)]:
            msg = TransformStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = namespace + '_base'
            msg.child_frame_id = namespace + '_' + frame
            msg.transform.translation.y = y
            msg.transform.rotation.w = 1.
            transforms.append(msg)
        broadcaster.sendTransform(transforms)
        self.broadcaster = broadcaster
        self.commands = []
        self.node.create_subscription(ThrusterRPM, 'rpm_command', self.commands.append, 10)

    def pump(self, seconds=.4):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def test_force_expiry_mode_handoff_and_missing_open_loop_heartbeat(self):
        self.probe('rpm_force')
        force = self.node.create_publisher(Float32, 'thrust_x', 1)
        force_timer = self.node.create_timer(.03, lambda: force.publish(Float32(data=10.)))
        deadline = time.monotonic() + 10
        while not self.commands or not any(abs(rpm) > 1 for rpm in self.commands[-1].rpm):
            self.assertLess(time.monotonic(), deadline)
            self.pump(.1)
        force_timer.cancel()
        self.pump(.5)
        self.assertEqual(list(self.commands[-1].rpm), [0., 0.])

        # Reuse the existing controller status; no extra RPM input topic.
        status = InnerLoopStatus(velocity_mode='open_loop')
        status_pub = self.node.create_publisher(InnerLoopStatus, 'status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        status_timer = self.node.create_timer(.03, lambda: status_pub.publish(status))
        force_timer.reset()
        self.pump()
        count = len(self.commands)
        self.pump()
        self.assertEqual(len(self.commands), count)  # Allocator is silent during open-loop.
        status_timer.cancel()
        self.pump(.5)
        self.assertEqual(list(self.commands[-1].rpm), [0., 0.])
        self.pump()
        self.assertEqual(list(self.commands[-1].rpm), [0., 0.])  # No force takeover on loss.

        # Feedback mode must wait for fresh forces instead of reusing open-loop-era data.
        force_timer.cancel()
        status.velocity_mode = 'velocity_water_2d'
        status_timer.reset()
        self.pump()
        self.assertEqual(list(self.commands[-1].rpm), [0., 0.])
        force_timer.reset()
        self.pump()
        self.assertTrue(any(abs(rpm) > 1 for rpm in self.commands[-1].rpm))

    def exercise_direct_rpm(self, namespace, rudder=False):
        self.probe(namespace)
        nav_pub = self.node.create_publisher(NavigationState, 'nav_state', 1)
        velocity = self.node.create_publisher(Vector3, 'velocity_ref', 1)
        attitude = self.node.create_publisher(Vector3, 'attitude_ref', 1)
        mission = self.node.create_publisher(Int8, 'mission_status', 1)
        mission_value = 1
        send_velocity = True
        nav = NavigationState()
        nav.velocity_through_water.x = .5
        statuses, rudders = [], []
        self.node.create_subscription(InnerLoopStatus, 'status', statuses.append, 10)
        self.node.create_subscription(ControlSurfaceAngle, 'control_surface_angle',
                                      rudders.append, 10)

        def publish():
            nav_pub.publish(nav)
            mission.publish(Int8(data=mission_value))
            attitude.publish(Vector3(x=float('nan'), y=float('nan'), z=10.))
            if send_velocity:
                velocity.publish(Vector3(x=.3))

        self.node.create_timer(.03, publish)
        client = self.node.create_client(SetModes, 'set_modes')
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        self.pump(1.2)  # TF setup and initial ownership discovery.
        self.commands.clear()
        self.pump(.6)
        self.assertGreaterEqual(len(self.commands), 4)
        self.assertTrue(all(list(msg.rpm) == [660., 660.] for msg in self.commands))
        self.assertTrue(statuses[-1].active[5])  # Yaw control stays active.
        if rudder:
            self.assertTrue(rudders)
            self.assertGreater(abs(rudders[-1].angle[0]), 0.)
        # Mission gating and reference expiry are handled by the inner loop itself.
        mission_value = 0
        self.pump()
        self.commands.clear()
        self.pump()
        self.assertTrue(self.commands)
        self.assertTrue(all(list(msg.rpm) == [0., 0.] for msg in self.commands))
        if rudder:
            self.assertEqual(list(rudders[-1].angle), [0.])
        mission_value = 1
        send_velocity = False
        self.pump(.6)
        self.assertEqual(list(self.commands[-1].rpm), [0., 0.])
        self.assertEqual(statuses[-1].rpm_reason, 'reference_timeout')

        def mode(value):
            future = client.call_async(SetModes.Request(velocity_mode=value))
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=3)
            self.assertTrue(future.done())
            self.assertTrue(future.result().success)

        mode('velocity_water_2d')
        self.pump()
        send_velocity = True
        self.pump()
        self.assertEqual(statuses[-1].velocity_mode, 'velocity_water_2d')
        self.assertTrue(statuses[-1].active[0])
        self.assertTrue(self.commands[-1].rpm)
        self.assertNotEqual(list(self.commands[-1].rpm), [660., 660.])
        self.assertTrue(any(abs(rpm) > 1 for rpm in self.commands[-1].rpm))
        mode('open_loop')
        self.pump()
        self.commands.clear()
        self.pump()
        self.assertTrue(self.commands)
        self.assertTrue(all(list(msg.rpm) == [660., 660.] for msg in self.commands))

    def test_direct_rpm_with_thruster_allocation(self):
        self.exercise_direct_rpm('rpm_direct')

    def test_pre_check_references_own_both_actuators(self):
        self.probe('rpm_rudder')
        mission = self.node.create_publisher(Int8, 'mission_status', 1)
        rpm = self.node.create_publisher(ThrusterRPM, 'pre_check/rpm', 1)
        angle = self.node.create_publisher(ControlSurfaceAngle, 'pre_check/control_surface_angle', 1)
        velocity = self.node.create_publisher(Vector3, 'velocity_ref', 1)
        torque = self.node.create_publisher(Float32, 'torque_z', 1)
        statuses, rudders = [], []
        self.node.create_subscription(InnerLoopStatus, 'status', statuses.append, 10)
        self.node.create_subscription(ControlSurfaceAngle, 'control_surface_angle',
                                      rudders.append, 10)
        status, rpm_ref, angle_ref = 0, [400., -200.], 12.

        def publish():
            mission.publish(Int8(data=status))
            # A controller that is still running must not get through during a pre-check.
            velocity.publish(Vector3(x=.3))
            torque.publish(Float32(data=5.))
            if rpm_ref is not None:
                rpm.publish(ThrusterRPM(rpm=rpm_ref))
            if angle_ref is not None:
                angle.publish(ControlSurfaceAngle(angle=[angle_ref]))

        self.node.create_timer(.05, publish)

        def settle():
            self.pump(1.)
            self.commands.clear()
            rudders.clear()
            self.pump()

        def sent():
            return {tuple(msg.rpm) for msg in self.commands}, {tuple(msg.angle) for msg in rudders}

        self.pump(1.)
        settle()
        self.assertEqual(sent(), ({(0., 0.)}, {(0.,)}))  # Idle ignores the references.
        status = 9
        settle()
        self.assertEqual(sent(), ({(400., -200.)}, {(12.,)}))
        self.assertEqual(statuses[-1].rpm_reason, 'pre_check')
        rpm_ref, angle_ref = [9000., -9000.], 90.
        settle()
        commands, angles = sent()
        self.assertEqual(commands, {(5000., -5000.)})
        self.assertAlmostEqual(angles.pop()[0], 36.)
        for invalid in ([400.], [float('nan'), 0.]):
            rpm_ref, angle_ref = invalid, float('nan')
            settle()
            self.assertEqual(sent(), ({(0., 0.)}, set()))
        # When a reference stops, that propeller command drops to zero and the rudder is let go.
        rpm_ref, angle_ref = [400., 400.], 12.
        settle()
        rpm_ref = None
        settle()
        self.assertEqual(sent(), ({(0., 0.)}, {(12.,)}))
        rpm_ref, angle_ref = [400., 400.], None
        settle()
        self.assertEqual(sent(), ({(400., 400.)}, set()))
        status = 1  # A mission takes both actuators back, whatever still arrives.
        settle()
        self.assertEqual({tuple(msg.rpm) for msg in self.commands}, {(660., 660.)})
        self.assertTrue(rudders)

    def test_direct_rpm_with_rudder_heading_control(self):
        self.exercise_direct_rpm('rpm_rudder', rudder=True)
