"""Execute the navigator result adapter without ROS, including confidence failure."""
import ast
from concurrent.futures import Future
from collections import deque
import math
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from shopping_zone_manager.goal_tracker import GoalTracker, State
from shopping_zone_manager.localization_health import amcl_healthy, MapOdomJumpMonitor, scan_map_agreement
from shopping_zone_manager.zones import Zone, arrived


def navigator(sample, require=True):
    path = Path(__file__).resolve().parents[1]/'ros2_ws/src/shopping_zone_manager/shopping_zone_manager/node.py'
    cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef))
    cls.bases = []

    class Time:
        @staticmethod
        def from_msg(stamp):
            return NS(nanoseconds=stamp)

    env = dict(math=math, Time=Time, arrived=arrived, amcl_healthy=amcl_healthy,
               scan_map_agreement=scan_map_agreement,
               TransformException=LookupError)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), env)
    node = env['ZoneNavigator'].__new__(env['ZoneNavigator'])
    node.tracker = GoalTracker()
    node.tracker.request(Zone('goal', (), 1., 2., 0., 'map'))
    node.tracker.response(1, True)
    node.handles, node.result_futures = {1: object()}, {1: object()}
    node.amcl_sample, node.require_amcl = sample, require
    node.jump_monitor = MapOdomJumpMonitor()
    node.min_scan_agreement = .5
    node.map_msg = None
    node.scans = deque(maxlen=5)
    node.scan_agreement = lambda: .8
    node.amcl_xy_std, node.amcl_yaw_std, node.amcl_max_age = .15, .35, 5.
    node.arrival_xy_tolerance, node.arrival_yaw_tolerance, node.arrival_max_age = .25, .35, .5
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    node.pose_buffer = NS(lookup_transform=lambda *args: NS(
        header=NS(stamp=9_900_000_000), transform=NS(
            translation=NS(x=1., y=2.), rotation=NS(x=0., y=0., z=0., w=1.))))
    node.get_logger = lambda: NS(warning=lambda msg: None)
    node.apply = lambda effects: None
    return node


@pytest.mark.parametrize('agreement,jumped,expected', [
    (.8, False, State.SUCCEEDED), (.5, False, State.SUCCEEDED),
    (.49, False, State.ABORTED), (None, False, State.ABORTED),
    (.8, True, State.ABORTED),
])
def test_scan_and_jump_guards_gate_confident_amcl(agreement, jumped, expected):
    cov = [0.]*36
    cov[0] = cov[7] = cov[35] = .001
    node = navigator((9., cov))
    node.scan_agreement = lambda: agreement
    node.jump_monitor.jumped = jumped
    future = Future()
    future.set_result(NS(status=4))
    node.result(1, future)
    assert node.tracker.state == expected
    assert not node.tracker.busy


def test_stale_generation_cannot_sample_or_reset_current_goal():
    node = navigator(None)
    node.jump_monitor.jumped = True
    node.scan_agreement = lambda: pytest.fail('stale result sampled current goal')
    future = Future()
    future.set_result(NS(status=4))
    node.result(0, future)
    assert node.tracker.state == State.ACTIVE
    assert node.jump_monitor.jumped


@pytest.mark.parametrize('stamp,frame,expected', [
    (9_900_000_000, 'laser', .75), (9_000_000_000, 'laser', None),
    (10_100_000_000, 'laser', None), (0, 'laser', None),
    (9_900_000_000, '', None),
])
def test_scan_uses_acquisition_tf_and_rejects_stale_or_future_data(stamp, frame, expected):
    node = navigator(None)
    node.map_msg = NS(header=NS(frame_id='map'), data=[0], info=NS(
        width=1, height=1, resolution=.1, origin=NS(
            position=NS(x=0., y=0.), orientation=NS(x=0., y=0., z=0., w=1.))))
    node.on_scan(NS(header=NS(stamp=stamp, frame_id=frame), ranges=[1.]*20,
                    angle_min=0., angle_increment=.1, range_min=.05, range_max=10.))
    calls = []
    method = type(node).scan_agreement
    method.__globals__['scan_map_agreement'] = lambda *a, **kw: .75
    node.pose_buffer.lookup_transform = lambda target, source, time: (
        calls.append((target, source, time.nanoseconds)) or NS(transform=NS(
            translation=NS(x=0., y=0.), rotation=NS(x=0., y=0., z=0., w=1.))))
    assert method(node) == expected
    assert calls == ([('map', 'laser', stamp)] if expected is not None else [])


@pytest.mark.parametrize('stamp', [9_000_000_000, 10_100_000_000])
def test_stale_or_future_map_odom_refuses_success(stamp):
    node = navigator((9., [.001]*36))
    node.pose_buffer.lookup_transform = lambda *a: NS(header=NS(stamp=stamp))
    assert not node.sample_map_odom()


@pytest.mark.parametrize('laser_x,expected', [(1., State.SUCCEEDED), (1.6, State.ABORTED)])
def test_actual_scan_projection_gates_confident_but_wrong_arrival(laser_x, expected):
    cov = [0.]*36
    cov[0] = cov[7] = cov[35] = .001
    node = navigator((9., cov))
    grid = [0]*2500
    for y in range(50):
        grid[y*50+20] = 100
    node.map_msg = NS(header=NS(frame_id='map'), data=grid, info=NS(
        width=50, height=50, resolution=.1, origin=NS(
            position=NS(x=0., y=0.), orientation=NS(x=0., y=0., z=0., w=1.))))
    angles = [-.3+i*.02 for i in range(31)]
    node.on_scan(NS(header=NS(stamp=9_900_000_000, frame_id='laser'),
                       ranges=[1./math.cos(a) for a in angles], angle_min=-.3,
                       angle_increment=.02, range_min=.05, range_max=12.))
    node.scan_agreement = lambda: type(node).scan_agreement(node)
    node.pose_buffer.lookup_transform = lambda target, source, time: NS(
        header=NS(stamp=9_900_000_000), transform=NS(translation=NS(
            x=laser_x if source == 'laser' else 1., y=2.),
            rotation=NS(x=0., y=0., z=0., w=1.)))
    future = Future()
    future.set_result(NS(status=4))
    node.result(1, future)
    assert node.tracker.state == expected


def test_goal_send_establishes_baseline_without_carrying_pre_goal_jump():
    from unittest.mock import Mock
    node = navigator(None)
    method = type(node).apply
    method.__globals__['NavigateToPose'] = NS(Goal=lambda: NS(pose=NS(
        header=NS(), pose=NS(position=NS(), orientation=NS()))))
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000, to_msg=lambda: 'stamp'))
    node.jump_monitor.update(0., 0., 0.)
    observed = []
    node.client = NS(send_goal_async=lambda *a, **kw: (observed.append(node.jump_monitor.jumped) or Mock()))
    node.send_count, node.response_futures = 0, {}
    effect = NS(kind='send', generation=1, zone=node.tracker.zone)
    method(node, [effect])
    assert observed == [False]
    assert node.jump_monitor.last == (1., 2., 0.)
    assert node.send_count == 1 and 1 in node.response_futures


@pytest.mark.parametrize('older,newer,missing,expected,queried', [
    (9_800_000_000, 9_900_000_000, {9_900_000_000}, .8, [9_900_000_000, 9_800_000_000]),
    (9_000_000_000, 9_900_000_000, {9_900_000_000}, None, [9_900_000_000]),
    (9_800_000_000, 10_100_000_000, set(), .8, [9_800_000_000]),
    (9_800_000_000, 9_900_000_000, set(), .2, [9_900_000_000]),
    (9_800_000_000, 9_900_000_000, {9_900_000_000, 9_800_000_000}, None,
     [9_900_000_000, 9_800_000_000]),
])
def test_scan_history_only_falls_back_for_unavailable_tf(older, newer, missing, expected, queried):
    node = navigator(None)
    node.map_msg = NS(header=NS(frame_id='map'), data=[0], info=NS(
        width=1, height=1, resolution=.1, origin=NS(position=NS(x=0., y=0.),
                                                   orientation=NS(x=0., y=0., z=0., w=1.))))
    for stamp in (older, newer):
        node.on_scan(NS(header=NS(stamp=stamp, frame_id='laser'), ranges=[1.]*20,
                        angle_min=0., angle_increment=.1, range_min=.05, range_max=10.))
    calls = []

    def lookup(target, source, stamp):
        calls.append(stamp.nanoseconds)
        if stamp.nanoseconds in missing:
            raise LookupError('TF is one odometry tick behind the scan')
        return NS(transform=NS(translation=NS(x=stamp.nanoseconds/1e9, y=0.),
                                rotation=NS(x=0., y=0., z=0., w=1.)))

    node.pose_buffer.lookup_transform = lookup
    method = type(node).scan_agreement
    method.__globals__['scan_map_agreement'] = lambda *a, **kw: .2 if a[5][0] > 9.85 else .8
    assert method(node) == expected
    assert calls == queried  # A valid low score must never fall back to an older high score.


def test_scan_history_remains_bounded():
    node = navigator(None)
    for stamp in range(100):
        node.on_scan(NS(header=NS(stamp=stamp)))
    assert [m.header.stamp for m in node.scans] == list(range(95, 100))


def test_jump_monitor_uses_discrete_correction_instead_of_interpolated_tf():
    node = navigator(None)
    node.jump_monitor.update(0., 0., 0.)
    queries = []

    def lookup(target, source, stamp):
        latest = not hasattr(stamp, 'nanoseconds')
        queries.append(latest)
        return NS(header=NS(stamp=11_000_000_000 if latest else 10_000_000_000),
                  transform=NS(translation=NS(x=1. if latest else .1, y=0.),
                               rotation=NS(x=0., y=0., z=0., w=1.)))

    node.pose_buffer.lookup_transform = lookup
    assert node.sample_map_odom()
    assert queries == [False, True]
    assert node.jump_monitor.jumped and node.jump_monitor.last == (1., 0., 0.)


@pytest.mark.parametrize('variance,stamp,required,expected', [
    (.008, 9., True, State.SUCCEEDED),
    (.02761, 9., True, State.ABORTED),
    (1.65, 9., True, State.ABORTED),
    (.008, 4., True, State.ABORTED),
    (.008, 11., True, State.ABORTED),
    (None, 9., True, State.ABORTED),
    (None, 9., False, State.SUCCEEDED),
    (.02761, 9., False, State.ABORTED),
])
def test_confidence_gates_actual_success_callback(variance, stamp, required, expected):
    cov = [0.]*36
    cov[0], cov[7], cov[35] = .001, variance, .003
    node = navigator(None if variance is None else (stamp, cov), required)
    future = Future()
    future.set_result(NS(status=4))
    node.result(1, future)
    assert node.tracker.state == expected
    assert not node.tracker.busy
    assert node.handles == node.result_futures == {}


def test_guide_requires_amcl_only_for_amcl_localization():
    from test_mode_launch import load, resolve
    actions = load('shopping_robot_bringup/launch/guide.launch.py')['generate_launch_description']()
    node = next(a for a in actions if a.kind == 'Node' and a.executable == 'zone_navigator')
    expression = node.parameters[0]['require_amcl'].args[0]
    for mode in ('mapping', 'localization', 'map_server'):
        assert resolve(expression, {'slam_mode': mode}) == (mode == 'map_server')


def test_guide_forwards_explicit_actor_yield_flag():
    from test_mode_launch import load, resolve
    actions = load('shopping_robot_bringup/launch/guide.launch.py')['generate_launch_description']()
    declaration = next(a for a in actions if a.kind == 'DeclareLaunchArgument' and a.args[0] == 'pedestrian_yield')
    assert declaration.default_value == 'true'
    sim = next(a for a in actions if a.kind == 'IncludeLaunchDescription' and a.args[0].endswith('/sim.launch.py'))
    argument = dict(sim.launch_arguments)['pedestrian_yield']
    for value in ('true', 'false'):
        assert resolve(argument, {'pedestrian_yield': value}) == value
