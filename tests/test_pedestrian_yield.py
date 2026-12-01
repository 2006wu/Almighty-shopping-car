"""Actor yielding does not modify robot commands or use planned poses as truth."""
import math

import pytest

from shopping_robot_sim.pedestrian_yield import YieldingTrajectory
from shopping_robot_sim.scenarios import load_scenario
from shopping_robot_sim.trajectory import tracking_velocity
from shopping_uwb_follow.person_path import path_position
from test_scenarios import CONFIG


PERSON = dict(speed=.3, radius=.25, start_delay=0, waypoints=[[0., 0.], [4., 0.]])


@pytest.mark.parametrize('robot', [None, (0., 3., 0.), (2., 3., 0.), (1., math.nan, 0.)])
def test_missing_stale_future_or_invalid_robot_stops_actor(robot):
    actor = YieldingTrajectory()
    assert actor.velocity(PERSON, 1., (0., 0.), 0., robot) == (0., 0.)
    assert actor.blocked


def test_yield_before_contact_and_resume_without_schedule_catchup():
    actor = YieldingTrajectory()
    # Current separation is outside the margin, but the swept trajectory enters it.
    assert actor.velocity(PERSON, 1., (.3, 0.), 0., (1., 1.2, 0.)) == (0., 0.)
    for t in (1.5, 2., 2.5, 3.):
        assert actor.velocity(PERSON, t, (.3, 0.), 0., (t, 1.2, 0.)) == (0., 0.)
    assert actor.elapsed == 1.
    command = actor.velocity(PERSON, 3.1, (.3, 0.), 0., (3.1, 3., 3.))
    assert command == pytest.approx((.3, 0.))
    assert actor.elapsed == pytest.approx(1.1)
    assert not actor.blocked


def test_patient_actor_retraces_bounded_path_then_resumes_when_robot_leaves():
    actor = YieldingTrajectory()
    x = 1.5
    minimum = float('inf')
    positions = []
    for i in range(1200):
        t = 5.+i*.02
        vx, vy = actor.velocity(PERSON, t, (x, 0.), 0., (t, 2.4, 0.))
        x += vx*.02
        positions.append(x)
        minimum = min(minimum, 2.4-x-PERSON['radius']-.30)
        assert abs(vx) <= PERSON['speed'] and vy == 0.
    assert min(positions) < 1.0  # It actually backed up, not just timed out.
    assert min(positions) >= .3-.02  # No more than 1.2 m per encounter.
    assert minimum > .20
    # A cleared path permits forward progress without jumping the schedule.
    for i in range(100):
        t = 29.+i*.02
        vx, _ = actor.velocity(PERSON, t, (x, 0.), 0., (t, 5., 5.))
        x += vx*.02
    assert x > min(positions)+.4


def test_missing_truth_during_retreat_stops_and_clock_reset_clears_retreat():
    actor = YieldingTrajectory()
    actor.elapsed, actor.last = 5., 10.
    actor.retreat_until, actor.retreated = 2., True
    assert actor.velocity(PERSON, 10.1, (1.5, 0.), 0., None) == (0., 0.)
    assert actor.elapsed == 5.
    actor.velocity(PERSON, 1., (.3, 0.), 0., (1., 5., 5.))
    assert actor.retreat_until is None and not actor.retreated


def test_retreat_checks_reverse_sweep_and_does_not_advance_when_blocked():
    actor = YieldingTrajectory()
    actor.elapsed, actor.last, actor.blocked = 5., 10., True
    actor.retreat_until = 2.
    # Robot moved behind the actor: current separation is clear, reverse sweep is not.
    assert actor.velocity(PERSON, 10.1, (1.5, 0.), 0., (10.1, .55, 0.)) == (0., 0.)
    assert actor.elapsed == 5.


def test_aggressive_flag_clears_an_active_retreat():
    actor = YieldingTrajectory()
    actor.elapsed, actor.last = 5., 10.
    actor.retreat_until, actor.retreated = 2., True
    command = actor.velocity(PERSON, 10.1, (1.5, 0.), .7, None, enabled=False)
    assert command == tracking_velocity(PERSON, 10.1, (1.5, 0.), .7)
    assert actor.retreat_until is None and not actor.retreated


def test_hysteresis_and_body_frame_sweep():
    actor = YieldingTrajectory()
    actor.velocity(PERSON, 1., (0., 0.), math.pi/2, (1., .8, 0.))
    assert actor.blocked
    actor.velocity(PERSON, 1.1, (0., 0.), math.pi/2, (1.1, .9, 0.))
    assert actor.blocked
    assert actor.velocity(PERSON, 1.2, (0., 0.), math.pi/2, (1.2, 2., 0.)) == pytest.approx((0., -.3))


def test_aggressive_flag_exactly_restores_old_tracking():
    actor = YieldingTrajectory()
    for t in (1., 2., 30., 5.):
        assert actor.velocity(PERSON, t, (0., 0.), .7, None, enabled=False) == tracking_velocity(PERSON, t, (0., 0.), .7)


def test_frozen_robot_on_t71_contact_approach_is_never_pushed_by_actor():
    person = dict(PERSON, waypoints=[[0., 4.8], [0., 1.2]], start_delay=3.)
    actor = YieldingTrajectory()
    y = 2.7
    minimum = float('inf')
    for i in range(300):
        t = 106.+i*.02
        _, vy = actor.velocity(person, t, (0., y), 0., (t, 0., 1.6046))
        y += vy*.02
        minimum = min(minimum, y-1.6046-.30-.25)
    assert actor.blocked
    assert minimum > .20


def test_crossing_exits_encounter_segment_and_dwell_is_valid():
    person = load_scenario(CONFIG, 'aisle_crossing')['pedestrians'][0]
    assert max(y for x, y in person['waypoints']) == 5.8
    assert person['pauses'] == [0, 0, 8, 8]


def test_crossing_retreat_reaches_north_dwell_from_aisle_mouth():
    person = load_scenario(CONFIG, 'aisle_crossing')['pedestrians'][0]
    actor = YieldingTrajectory()
    actor.elapsed = 48.59
    actor.last = 50.
    x, y = path_position(person, actor.elapsed, person['start_delay'])
    assert (x, y) == pytest.approx((-.45, 3.023), abs=.01)
    for i in range(1200):
        t = 50.+i*.02
        vx, vy = actor.velocity(person, t, (x, y), 0., (t, 0., 2.21))
        assert math.hypot(vx, vy) <= person['speed']+1e-12
        x, y = x+vx*.02, y+vy*.02
        assert math.hypot(x, y-2.21) > .8
    assert (x, y) == pytest.approx((-.45, 5.8), abs=.025)
