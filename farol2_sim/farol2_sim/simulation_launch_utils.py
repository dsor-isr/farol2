"""Shared launch utilities for world and vehicle simulation launchers.

Validate the requested DDS domain and set ROS_DOMAIN_ID for launched processes.
Read the worlds (farol2_sim/worlds/<name>.yaml) and turn the world, current and
start-pose launch arguments into vehicle_sim parameters.
Before starting a vehicle, require exactly one publisher of fresh, advancing
/clock messages. Before starting a world, reject a domain that already has a
/clock publisher, even if that clock is frozen.

Checks use a temporary ROS node with its own context and executor in the selected
domain, and clean those resources up afterward. Discovery and readiness deadlines
use monotonic wall time so a missing or paused simulation clock cannot stall launch
indefinitely. This module neither publishes /clock nor runs vehicle physics.
"""

import atexit
from contextlib import contextmanager
import math
import os
from pathlib import Path
import tempfile
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
import yaml


DEFAULT_WORLD = 'lisbon.belem'


def worlds_directory():
    """The installed worlds: farol2_sim/worlds/<name>.yaml."""
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('farol2_sim')) / 'worlds'


def world_names(directory=None):
    directory = Path(directory or worlds_directory())
    return sorted(path.stem for path in directory.glob('*.yaml'))


def load_world(name, directory=None):
    """The parameters a world gives every vehicle_sim: its geographic origin.

    A world is farol2_sim/worlds/<name>.yaml, named like the Isaac Sim world it
    mirrors (lisbon.expo for dsor.worlds.lisbon.expo).
    """
    directory = Path(directory or worlds_directory())
    path = directory / f'{name}.yaml'
    if not name or not path.is_file():
        raise RuntimeError(
            f"farol2_sim has no world {name!r}; worlds: {', '.join(world_names(directory)) or 'none'}")
    data = yaml.safe_load(path.read_text()) or {}
    if not isinstance(data, dict) or set(data) - {'origin'}:
        raise RuntimeError(f'{path}: a world has only an origin')
    origin = data.get('origin')
    if not (isinstance(origin, list) and len(origin) in (2, 3) and all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in origin)):
        raise RuntimeError(f'{path}: origin must be [latitude, longitude] or [latitude, longitude, altitude]')
    latitude, longitude, altitude = [float(v) for v in origin] + [0.0] * (3 - len(origin))
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        raise RuntimeError(f'{path}: origin latitude must be in -90..90 and longitude in -180..180')
    return {'origin': {'latitude': latitude, 'longitude': longitude, 'altitude': altitude}}


def current_parameters(speed, angle):
    """The current launch arguments: speed in m/s, flowing toward angle
    degrees clockwise from north."""
    values = {}
    for name, text in (('speed', speed), ('angle', angle)):
        try:
            values[name] = float(text)
        except ValueError:
            values[name] = math.nan
        if not math.isfinite(values[name]):
            raise RuntimeError(f'current_{name} must be a number, got {text!r}')
    if values['speed'] < 0:
        raise RuntimeError(f'current_speed must not be negative, got {speed!r}')
    return values


def initial_state_overrides(position, yaw):
    """The initial_state values set by the initial_position and initial_yaw
    launch arguments.

    position is "[north, east, down]" in metres and yaw is degrees clockwise
    from north; with a yaw the vehicle starts level. Empty strings keep the
    vehicle configuration's values. Returns a dictionary, empty when neither
    is set.
    """
    values = {}
    if position.strip():
        text = position.strip()
        if text.startswith('[') and text.endswith(']'):
            text = text[1:-1]
        try:
            ned = [float(part) for part in text.split(',')]
        except ValueError:
            ned = []
        if len(ned) != 3 or not all(math.isfinite(value) for value in ned):
            raise RuntimeError(
                f'initial_position must be [north, east, down] in metres, got {position!r}')
        values['position'] = ned
    if yaw.strip():
        try:
            degrees = float(yaw)
        except ValueError:
            degrees = math.nan
        if not math.isfinite(degrees):
            raise RuntimeError(f'initial_yaw must be degrees clockwise from north, got {yaw!r}')
        values['orientation'] = [0.0, 0.0, math.radians(degrees)]
    return values


def node_parameter_file(node_name, parameters):
    """Write PARAMETERS for node NODE_NAME, in any namespace, to a temporary
    parameter file and return its path.

    A parameter dictionary given to a launch Node applies to every node
    (/**), and ROS lets the node-specific blocks of the vehicle files win over
    that whatever the order. A file with the same node-specific block, loaded
    after them, overrides them. The file is removed when launch exits.
    """
    handle, path = tempfile.mkstemp(prefix=f'farol2-{node_name}-', suffix='.yaml')
    with os.fdopen(handle, 'w') as file:
        yaml.safe_dump({'/**': {node_name: {'ros__parameters': parameters}}}, file)
    atexit.register(_remove_quietly, path)
    return path


def _remove_quietly(path):
    try:
        os.remove(path)
    except OSError:
        pass


def domain_id(value):
    """Validate the DDS domain range supported by this Linux simulation."""
    try:
        domain = int(value)
    except (TypeError, ValueError) as error:
        raise RuntimeError('ros_domain_id must be an integer in 0..232') from error
    if not 0 <= domain <= 232:
        raise RuntimeError('ros_domain_id must be an integer in 0..232')
    return domain


def configure_domain(context):
    # Set the environment inherited by nodes in this launch process. Probes
    # explicitly initialize a private rclpy context in the selected domain.
    from launch.actions import SetEnvironmentVariable
    from launch.substitutions import LaunchConfiguration

    domain = domain_id(LaunchConfiguration('ros_domain_id').perform(context))
    return [SetEnvironmentVariable('ROS_DOMAIN_ID', str(domain))]


@contextmanager
def _probe(domain):
    context = Context()
    node = None
    executor = None
    try:
        rclpy.init(args=[], context=context, domain_id=domain)
        node = rclpy.create_node(
            '_simulation_clock_probe', context=context,
            use_global_arguments=False, enable_rosout=False,
            start_parameter_services=False)
        # rclpy.spin_once(node) otherwise creates the global executor using the
        # uninitialized default context, rather than this node's private context.
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        yield node, executor
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            context.shutdown()


def wait_for_clock(domain, timeout=5.0):
    """Require one publisher and fresh, advancing /clock messages.

    All deadlines use monotonic wall time, so an absent or frozen simulation
    clock cannot deadlock launch. Volatile/best-effort subscription accepts both
    reliable and best-effort sources without accepting only a retained sample.
    """
    domain = domain_id(domain)
    timeout = float(timeout)
    if not math.isfinite(timeout) or timeout <= 0.0:
        raise RuntimeError('clock_timeout must be finite and positive (wall seconds)')
    first_stamp = None
    advancing = False

    def receive(message):
        nonlocal first_stamp, advancing
        stamp = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        if first_stamp is None or stamp < first_stamp:
            first_stamp = stamp
        elif stamp > first_stamp:
            advancing = True

    with _probe(domain) as (node, executor):
        node.create_subscription(Clock, '/clock', receive, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
            count = node.count_publishers('/clock')
            if count > 1:
                raise RuntimeError(
                    f'ROS_DOMAIN_ID={domain} has {count} /clock publishers. '
                    'Use exactly one world per domain.')
            if advancing and count == 1:
                return
    raise RuntimeError(
        f'No advancing /clock received within {timeout:g} wall seconds in '
        f'ROS_DOMAIN_ID={domain}. Start the world first: '
        f'ros2 launch farol2_bringup start_world.launch.py ros_domain_id:={domain}')


def ensure_clock_unowned(domain, discovery_time=0.5):
    """Reject an already occupied world domain, including a frozen clock."""
    domain = domain_id(domain)
    with _probe(domain) as (node, executor):
        deadline = time.monotonic() + discovery_time
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
            if node.count_publishers('/clock'):
                raise RuntimeError(
                    f'ROS_DOMAIN_ID={domain} already has a /clock publisher. '
                    'Join that world or choose a different ros_domain_id.')
