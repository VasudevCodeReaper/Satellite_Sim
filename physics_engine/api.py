from fastapi import FastAPI
from pydantic import BaseModel
from typing import List
import numpy as np
import threading
import time

from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat
from physics_engine.avoidance import compute_avoidance_maneuver
from physics_engine.objects import StateVector, Satellite, Debris

from physics_engine.main import create_test_system
from physics_engine.physics import propagate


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


def classify_direction(direction):

    labels = [
        "Radial (R)",
        "Along-track (T)",
        "Normal (N)"
    ]

    idx = int(np.argmax(np.abs(direction)))

    return labels[idx]


def decompose_delta_v(delta_v):

    if delta_v is None:
        return None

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
            classify_direction(direction)
    }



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

    return {

        "satellite_id": int(sat_id),

        "avoidance_maneuver": {

            "delta_v":
                decompose_delta_v(delta_v),

            "execution_time_sec":
                float(t_m)
                if t_m is not None else None,

            "closest_approach_after_km":
                float(miss)
                if miss is not None else None
        },

        "recovery_maneuvers": [

            {
                "delta_v":
                    decompose_delta_v(burn),

                "execution_time_sec":
                    float(t)
            }

            for t, burn in recovery
        ]
    }