"""Run from the project folder with: python -m pytest"""
import numpy as np
import pytest

from physics_engine.avoidance import compute_avoidance_maneuver, compute_recovery_maneuver
from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat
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


# the .5 and .37 cases are the ones that used to be missed
@pytest.mark.parametrize("angle, seconds", [(5, 120), (5, 120.5), (90, 12), (90, 12.5), (180, 8.37)])
def test_collision_is_caught_at_any_moment(angle, seconds):
    warnings = detect_f_collisions(*crossing(angle, seconds, miss_km=0.05))
    assert len(warnings) == 1
    _, _, min_d, tca = warnings[0]
    assert min_d == pytest.approx(0.05, abs=0.001)
    assert tca == pytest.approx(seconds, abs=0.01)


@pytest.mark.parametrize("angle, seconds", [(5, 120.5), (90, 12), (180, 8.37)])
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


def test_recovery_after_a_dodge():
    satellites, debris = create_test_system()
    sat = satellites[1]
    before = [sat.state.r, sat.state.v, sat.nominal.r, sat.nominal.v]
    before = [x.copy() for x in before]

    threats = group_warnings_by_sat(detect_f_collisions(satellites, debris))[1]
    dodge, _, recovery, _ = compute_avoidance_maneuver(sat, satellites, debris, threats)

    # planning must not move anything
    after = [sat.state.r, sat.state.v, sat.nominal.r, sat.nominal.v]
    assert all(np.array_equal(a, b) for a, b in zip(before, after))
    # a small correction against the dodge, not the full 15 m/s
    assert 0 < np.linalg.norm(recovery) < np.linalg.norm(dodge)
