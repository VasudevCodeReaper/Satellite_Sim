"""
Measures how well the engine works. These are the numbers in the readme.

It sets up random collision courses, lets the engine plan the way out, and flies every plan
with a second simulator that shares no code with the engine.

python tests/measure.py          200 collision courses, about a minute
python tests/measure.py 1000     more of them
"""
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent))

from physics_engine.avoidance import compute_avoidance_maneuver
from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat
from physics_engine.objects import Debris, Satellite, StateVector

MU, J2, RE = 398600.4418, 1.08263e-3, 6378.137


# ---------- the second simulator: whole tables of positions and speeds at once ----------

def pull(r):
    d = np.linalg.norm(r, axis=1, keepdims=True)
    flat = 5*(r[:, 2:]/d)**2
    return -MU*r/d**3 + 1.5*J2*MU*RE**2*r/d**5*np.hstack([flat - 1, flat - 1, flat - 3])


def step(r, v, h):
    a = pull(r)
    b = pull(r + h/2*v)
    c = pull(r + h/2*v + h*h/4*a)
    d = pull(r + h*v + h*h/2*b)
    return r + h*v + h*h/6*(a + b + c), v + h/6*(a + 2*b + 2*c + d)


def nearest(r, v, h):
    #over one second everything moves almost straight, so the closest moment can be solved
    t = np.clip(-np.sum(r*v, axis=1)/np.sum(v*v, axis=1), 0, h)
    return np.linalg.norm(r + t[:, None]*v, axis=1)


def courses(count, furthest, seed):
    """
    satellites between 500 and 1200 km and debris from any direction, that pass each other at
    most furthest (km) apart in 1 to 58 minutes. we start where they meet and fly them back
    """
    rng = np.random.default_rng(seed)

    def across(a):
        b = np.cross(a, rng.normal(size=(count, 3)))
        return b/np.linalg.norm(b, axis=1, keepdims=True)

    up = rng.normal(size=(count, 3))
    up /= np.linalg.norm(up, axis=1, keepdims=True)
    r = up*(RE + rng.uniform(500, 1200, (count, 1)))
    ahead = across(up)
    angle = np.radians(rng.uniform(2, 178, (count, 1)))
    speed = np.sqrt(MU/np.linalg.norm(r, axis=1, keepdims=True))
    v = speed*ahead
    v_deb = speed*rng.uniform(1.004, 1.012, (count, 1))*(ahead*np.cos(angle) + np.cross(up, ahead)*np.sin(angle))
    miss, warning = rng.uniform(0, furthest, count), rng.uniform(60, 3500, count)
    r_deb = r + miss[:, None]*across(v_deb - v)

    back = [(r, -v), (r_deb, -v_deb)]
    for _ in range(4000):
        back = [step(*state, warning[:, None]/4000) for state in back]
    return [(place, -speed) for place, speed in back], miss


# ---------- the engine ----------

def build(states):
    (r, v), (r_deb, v_deb) = states
    return Satellite(1, StateVector(r, v)), {2: Debris(2, StateVector(r_deb, v_deb))}


def plan(states):
    sat, debris = build(states)
    warnings = detect_f_collisions({1: sat}, debris)
    if not warnings:
        return None
    start = time.perf_counter()
    dodge, _, recovery, _ = compute_avoidance_maneuver(sat, debris, group_warnings_by_sat(warnings)[1])
    return [(0, dodge)] + recovery, time.perf_counter() - start


def alarm(states):
    sat, debris = build(states)
    return bool(detect_f_collisions({1: sat}, debris))


def rows(table):
    return [[(r[i], v[i]) for r, v in table] for i in range(len(table[0][0]))]


def main(count):
    collisions, _ = courses(count, 0.1, seed=1)
    passes, miss = courses(count, 5, seed=2)
    safe = [states for states, km in zip(rows(passes), miss) if km > 0.125]
    with Pool() as pool:
        plans = pool.map(plan, rows(collisions), chunksize=2)
        false_alarms = sum(pool.map(alarm, safe, chunksize=4))

    spotted = [i for i, found in enumerate(plans) if found]
    burns, seconds = [plans[i][0] for i in spotted], np.array([plans[i][1] for i in spotted])
    print(f"collisions spotted       {len(spotted)} of {count}")
    print(f"false alarms             {false_alarms} in {len(safe)} safe passes")

    #now fly all plans: with their burns, and once without them to see the planned orbit
    (r, v), (r_deb, v_deb) = [(place[spotted], speed[spotted].copy()) for place, speed in collisions]
    r_plan, v_plan = r, v.copy()
    home = np.array([flight[-1][0] for flight in burns])
    closest, furthest, off = np.full(len(burns), np.inf), np.zeros(len(burns)), np.full(len(burns), np.nan)
    for now in range(int(max(home.max(), 3600)) + 1):
        for i, flight in enumerate(burns):
            for when, burn in flight:
                if when == now:
                    v[i] += burn
        away = np.linalg.norm(r - r_plan, axis=1)
        furthest = np.maximum(furthest, np.where(now <= home, away, 0))
        off = np.where(now == home, away, off)
        closest = np.minimum(closest, nearest(r_deb - r, v_deb - v, 1))
        (r, v), (r_deb, v_deb), (r_plan, v_plan) = step(r, v, 1), step(r_deb, v_deb, 1), step(r_plan, v_plan, 1)

    back = np.array([len(flight) > 1 for flight in burns])
    dodge = np.array([1000*np.linalg.norm(flight[0][1]) for flight in burns])
    total = np.array([sum(1000*np.linalg.norm(burn) for _, burn in flight) for flight in burns])
    fuel = 550*(1 - np.exp(-total/(300*9.80665)))
    print(f"stayed 240 m clear       {np.sum(closest >= 0.24)} of {len(burns)}, the nearest pass was {1000*closest.min():.0f} m")
    print(f"dodge                    {np.median(dodge):.2f} m/s in the middle, {dodge.max():.1f} m/s at most")
    print(f"flew home                {back.sum()} of {len(burns)}, at most {1e5*off[back].max():.1f} cm off")
    print(f"away from planned orbit  {np.median(furthest):.1f} km in the middle, {furthest.max():.0f} km at most")
    print(f"trip                     {np.median(home[back])/60:.0f} minutes in the middle, {home[back].max()/60:.0f} at most")
    print(f"fuel                     {np.median(fuel):.2f} kg in the middle, {fuel.max():.1f} kg at most")
    print(f"planning                 {np.median(seconds):.1f} s in the middle, {seconds.max():.1f} s at most")


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 200)
