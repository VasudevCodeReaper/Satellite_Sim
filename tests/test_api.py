"""The API needs fastapi. Without it these tests are skipped."""
import json
import mimetypes

import numpy as np
import pytest

pytest.importorskip("fastapi")

from fastapi.encoders import jsonable_encoder

from physics_engine.api import SimulationInput, avoid, decompose_delta_v, replay
from physics_engine.avoidance import propagate_to_time
from physics_engine.objects import StateVector
from test_collision_and_recovery import crossing

NAMES = ["Radial (R)", "Along-track (T)", "Normal (N)"]


# an orbit over the poles, at four places along the way
@pytest.mark.parametrize("angle", [0, 60, 90, 200])
def test_names_turn_with_the_satellite(angle):
    a = np.radians(angle)
    up = np.array([np.cos(a), 0, np.sin(a)])
    ahead = np.array([-np.sin(a), 0, np.cos(a)])
    state = StateVector(7000*up, 7.5*ahead)

    for name, direction in zip(NAMES, [up, ahead, np.cross(up, ahead)]):
        assert decompose_delta_v(0.001*direction, state)["dominant_direction"] == name
        assert decompose_delta_v(-0.001*direction, state)["dominant_direction"] == name


def test_avoid_names_every_burn_where_it_happens():
    satellites, debris = crossing(90, 1800.5, 0.01)
    sat, deb = satellites[1], debris[2]
    plan = avoid(SimulationInput(
        satellites=[{"id": 1, "r": list(sat.state.r), "v": list(sat.state.v)}],
        debris=[{"id": 2, "r": list(deb.state.r), "v": list(deb.state.v)}]
    ))
    burns = [plan["avoidance_maneuver"], *plan["recovery_maneuvers"]]
    assert len(burns) == 3

    # fly the plan for real, and look which way each burn points at that moment
    now = 0
    for burn in burns:
        when, delta_v = burn["execution_time_sec"], np.array(burn["delta_v"]["vector"])
        propagate_to_time(sat, when - now)
        now = when
        r, v = sat.state.r, sat.state.v
        parts = [abs(delta_v @ axis)/np.linalg.norm(axis) for axis in (r, v, np.cross(r, v))]
        assert burn["delta_v"]["dominant_direction"] == NAMES[np.argmax(parts)]
        sat.apply_delta_v(delta_v, when)


def test_replay_can_be_sent_to_the_page():
    run = replay(angle=45, warning=10, height=700)
    names = [event["what"] for event in run["events"]]
    assert names[0] == "alarm" and names[-1] == "home"
    assert json.loads(json.dumps(jsonable_encoder(run)))["debris"]["101"]

    #browsers only run a .js file if the server says that it is one
    assert mimetypes.guess_type("app.js")[0] == "text/javascript"
