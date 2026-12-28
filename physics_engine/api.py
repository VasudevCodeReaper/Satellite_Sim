from fastapi import FastAPI, HTTPException, Query
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
from pathlib import Path
from typing import List
import mimetypes
import numpy as np
import threading
import time

from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat
from physics_engine.avoidance import compute_avoidance_maneuver, get_rtn_frame, propagate_to_time
from physics_engine.objects import StateVector, SpaceObject, Satellite, Debris

from physics_engine.main import create_test_system
from physics_engine.physics import propagate
from physics_engine.replay import make_encounter, record


app = FastAPI(
    title="Space Collision Avoidance API",
    description="Detects collisions and computes avoidance maneuvers",
    version="1.1"
)



satellites, debris = create_test_system()

simulation_time = 0.0
dt = 5.0



def simulation_loop():

    global simulation_time

    while True:

        simulation_time += dt

        for sat in satellites.values():

            propagate(
                sat,
                dt
            )


        for deb in debris.values():

            propagate(
                deb,
                dt
            )

        time.sleep(0.05)


threading.Thread(
    target=simulation_loop,
    daemon=True
).start()



class ObjectInput(BaseModel):

    id: int
    r: List[float]
    v: List[float]


class SimulationInput(BaseModel):

    satellites: List[ObjectInput]
    debris: List[ObjectInput]



def build_objects(data: SimulationInput):

    satellites = {}
    debris = {}

    for s in data.satellites:

        satellites[s.id] = Satellite(
            s.id,
            StateVector(s.r, s.v)
        )

    for d in data.debris:

        debris[d.id] = Debris(
            d.id,
            StateVector(d.r, d.v)
        )

    return satellites, debris


def classify_direction(direction, state):

    labels = [
        "Radial (R)",
        "Along-track (T)",
        "Normal (N)"
    ]

    #these are the satellite's own directions, they turn as it flies around the earth
    frame = get_rtn_frame(state.r, state.v)

    idx = int(np.argmax([abs(np.dot(direction, axis)) for axis in frame]))

    return labels[idx]


def decompose_delta_v(delta_v, state):

    dv = np.array(delta_v, dtype=float)

    mag = np.linalg.norm(dv)

    if mag < 1e-8:

        return {
            "vector": dv.tolist(),
            "magnitude_km_s": 0.0,
            "magnitude_m_s": 0.0,
            "direction_unit": [0.0, 0.0, 0.0],
            "dominant_direction": "None"
        }

    direction = dv / mag

    return {

        "vector": dv.tolist(),

        "magnitude_km_s": float(mag),

        "magnitude_m_s": float(mag * 1000),

        "direction_unit": direction.tolist(),

        "dominant_direction":
            classify_direction(direction, state)
    }


def describe_burns(sat, burns):

    #which way a burn points depends on where the satellite is at that moment,
    #so we fly a copy of it through all the burns
    flown = SpaceObject(sat.id, StateVector(sat.state.r, sat.state.v))
    now = 0
    described = []

    for t, burn in burns:

        propagate_to_time(flown, t - now)
        now = t

        described.append({

            "delta_v":
                decompose_delta_v(burn, flown.state),

            "execution_time_sec":
                float(t)
        })

        flown.state.v = flown.state.v + burn

    return described



@app.get("/")
def root():

    return {
        "message": "API is running"
    }


@app.get("/state")
def get_state():

    return {

        "simulation_time": simulation_time,

        "satellites": [

            {
                "id": sat.id,

                "r": sat.state.r.tolist(),

                "v": sat.state.v.tolist()
            }

            for sat in satellites.values()
        ],

        "debris": [

            {
                "id": deb.id,

                "r": deb.state.r.tolist(),

                "v": deb.state.v.tolist()
            }

            for deb in debris.values()
        ]
    }



@app.post("/detect")
def detect(data: SimulationInput):

    satellites, debris = build_objects(data)

    try:

        warnings = detect_f_collisions(
            satellites,
            debris
        )

    except Exception as e:

        return {
            "error": str(e)
        }

    cleaned = [

        {
            "sat_id": int(s),
            "deb_id": int(d),
            "min_distance_km": float(m),
            "time_to_closest_approach_sec": float(t)
        }

        for (s, d, m, t) in warnings
    ]

    return {
        "warnings": cleaned
    }



@app.post("/avoid")
def avoid(data: SimulationInput):

    satellites, debris = build_objects(data)

    try:

        warnings = detect_f_collisions(
            satellites,
            debris
        )

    except Exception as e:

        return {
            "error": str(e)
        }

    if not warnings:

        return {
            "message": "No threats detected"
        }

    sat_id = warnings[0][0]

    sat = satellites[sat_id]

    try:

        delta_v, t_m, recovery, miss = \
            compute_avoidance_maneuver(
                sat,
                debris,
                group_warnings_by_sat(warnings)[sat_id]
            )

    except Exception as e:

        return {
            "error": str(e)
        }

    dodge, *way_back = describe_burns(
        sat,
        [(t_m, delta_v)] + recovery
    )

    return {

        "satellite_id": int(sat_id),

        "avoidance_maneuver": {

            **dodge,

            "closest_approach_after_km":
                float(miss)
        },

        "recovery_maneuvers": way_back
    }


@app.get("/replay")
def replay(
    angle: float = Query(60, ge=5, le=175, description="angle between the two orbits (degrees)"),
    warning: float = Query(20, ge=0.15, le=58, description="how long before the crash we notice it (minutes)"),
    height: float = Query(600, ge=300, le=2000, description="height of the crash (km)")
):
    """Sets up a collision course, dodges it and flies home. This is what the visualizer shows."""

    try:

        return record(*make_encounter(angle, 60*warning, height))

    except ValueError as error:

        raise HTTPException(status_code=422, detail=str(error))


#the visualizer. windows does not always know what a .js file is, and then browsers refuse to run it
mimetypes.add_type("text/javascript", ".js")

app.mount("/view", StaticFiles(directory=Path(__file__).parent.parent/"docs", html=True), name="view")
