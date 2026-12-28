"""Run from the project folder with: python -m pytest"""
import numpy as np
import pytest

from physics_engine.avoidance import (
    compute_avoidance_maneuver, compute_recovery_maneuver, d_safe, propagate_to_time
)
from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat, predict_closest_approach
from physics_engine.main import create_test_system
from physics_engine.objects import StateVector, Satellite, Debris
from physics_engine.physics import propagate, rk4_step

SPEED = 7.585  # km/s, about circular at this height
MEETING_POINT = np.array([6928.0, 0.0, 0.0])


def fly_back(r, v, seconds):
    """Where was an object this many seconds before it had state r, v?"""
    state = StateVector(r, -np.array(v))
    for _ in range(200):
        rk4_step(state, seconds/200)
    return StateVector(state.r, -state.v)


def crossing(angle, seconds, miss_km):
    """A satellite and a piece of debris that pass miss_km apart after the given time."""
    a = np.radians(angle)
    sat = fly_back(MEETING_POINT, [0, SPEED, 0], seconds)
    deb = fly_back(MEETING_POINT + [miss_km, 0, 0], [0, SPEED*np.cos(a), SPEED*np.sin(a)], seconds)
    return {1: Satellite(1, sat)}, {2: Debris(2, deb)}


def plan(satellites, debris):
    threats = group_warnings_by_sat(detect_f_collisions(satellites, debris))[1]
    return compute_avoidance_maneuver(satellites[1], debris, threats)


# in the last two the objects are still thousands of km apart
@pytest.mark.parametrize("angle, seconds", [
    (5, 120), (5, 120.5), (90, 12), (90, 12.5), (180, 8.37), (90, 1800.5), (180, 2500.25)
])
def test_collision_is_caught_at_any_moment(angle, seconds):
    warnings = detect_f_collisions(*crossing(angle, seconds, miss_km=0.05))
    assert len(warnings) == 1
    _, _, min_d, tca = warnings[0]
    assert min_d == pytest.approx(0.05, abs=0.001)
    assert tca == pytest.approx(seconds, abs=0.01)


@pytest.mark.parametrize("angle, seconds", [(5, 120.5), (90, 12), (180, 8.37), (90, 1800.5)])
def test_safe_pass_gives_no_warning(angle, seconds):
    assert detect_f_collisions(*crossing(angle, seconds, miss_km=0.2)) == []


def test_demo_raises_the_alarm():
    warnings = detect_f_collisions(*create_test_system())
    assert len(warnings) == 1
    assert warnings[0][2] < 0.005
    assert warnings[0][3] == pytest.approx(66.55, abs=0.05)


@pytest.mark.parametrize("seconds", [0, 60, 800, 3000])
def test_satellite_on_course_needs_no_recovery_burn(seconds):
    sat = create_test_system()[0][1]
    for _ in range(seconds//5):
        propagate(sat, 5)
    assert np.linalg.norm(compute_recovery_maneuver(sat)) == 0


def test_planning_moves_nothing_and_recovery_is_small():
    satellites, debris = create_test_system()
    sat = satellites[1]
    parts = [sat.state, sat.nominal, debris[101].state]
    before = [x.copy() for part in parts for x in (part.r, part.v)]

    dodge, _, recovery, _, _ = plan(satellites, debris)

    after = [x for part in parts for x in (part.r, part.v)]
    assert all(np.array_equal(a, b) for a, b in zip(before, after))
    assert 0 < np.linalg.norm(recovery) < np.linalg.norm(dodge)


@pytest.mark.parametrize("encounter", [
    create_test_system(), crossing(90, 60.5, 0.01), crossing(90, 1800.5, 0.01), crossing(180, 2500.25, 0.01)
])
def test_dodge_gets_clear(encounter):
    satellites, debris = encounter
    sat = satellites[1]
    dodge, start, _, _, promised = plan(satellites, debris)

    # make the burn for real, then see how close they get
    sat.apply_delta_v(dodge, start)
    miss, _ = predict_closest_approach(sat, list(debris.values())[0])
    assert miss >= d_safe
    assert miss == pytest.approx(promised)
    assert detect_f_collisions(satellites, debris) == []


def test_early_warning_makes_the_dodge_cheaper():
    late = plan(*crossing(90, 60.5, 0.01))[0]
    early = plan(*crossing(90, 1800.5, 0.01))[0]
    assert np.linalg.norm(early) < np.linalg.norm(late)/2


def test_dodge_helps_even_when_it_is_too_late():
    miss = plan(*crossing(90, 5.3, 0.01))[4]
    assert 0.05 < miss < d_safe


def test_no_recovery_into_another_collision():
    satellites, debris = crossing(90, 1500, 0.01)
    sat = satellites[1]
    dodge, start, recovery, when, _ = plan(satellites, debris)

    # fly the whole plan, and far down that path put a second piece that will be hit
    scout = Satellite(1, StateVector(sat.state.r, sat.state.v))
    scout.apply_delta_v(dodge, start)
    propagate_to_time(scout, when)
    scout.apply_delta_v(recovery, when)
    propagate_to_time(scout, 3000)
    r, v = scout.state.r, scout.state.v
    sideways = np.cross(r, v)/np.linalg.norm(r)
    piece = Debris(3, StateVector(r, -sideways))
    propagate_to_time(piece, when//10*10 + 3000)
    debris[3] = Debris(3, StateVector(piece.state.r, -piece.state.v))

    new_dodge, _, recovery, when, _ = plan(satellites, debris)
    assert np.allclose(new_dodge, dodge)
    assert recovery is None and when is None
