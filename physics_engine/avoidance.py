from copy import deepcopy
from physics_engine.collisions import detect_f_collisions, predict_closest_approach, d_crit
import numpy as np
from physics_engine.objects import StateVector, SpaceObject
from physics_engine.physics import propagate, rk4_step

#a dodge has to get clear with some room to spare
d_safe = 2*d_crit

#sec the thruster needs between two burns
cooldown = 600

#every burn is checked this far ahead (sec): the hour the alarm can see, plus the
#cooldown, so the thruster is ready again before the next alarm can come
look_ahead = 3600 + cooldown

#burn sizes to try in km/s, the thruster can not give more than 15 m/s at once
burn_sizes = [0.0001,0.0002,0.0005,0.001,0.002,0.003,0.005,0.007,0.01,0.014]

#we will propagate to that time

def propagate_to_time(obj,t,dt = 10):
    steps = int(t//dt)
    for _ in range(steps):
        propagate(obj,dt)

#the same for all debris at once, on copies, so the real objects never move
def debris_at_time(debris,t,dt = 10):
    debs = list(debris.values())
    table = StateVector([deb.state.r for deb in debs],[deb.state.v for deb in debs])
    for _ in range(int(t//dt)):
        rk4_step(table,dt)
    return {deb.id: SpaceObject(deb.id,StateVector(r,v)) for deb,r,v in zip(debs,table.r,table.v)}

# to generate per dir
def get_rtn_frame(r,v):
    r_hat = r/np.linalg.norm(r)
    t_hat = v/np.linalg.norm(v)
    n= np.cross(r_hat,t_hat)
    if(np.linalg.norm(n)<1e-8):
        n_hat = np.array([0.0,0.0,1.0])
    else: 
        n_hat=n/np.linalg.norm(n)
    return r_hat,t_hat,n_hat

def compute_recovery_maneuver(sat):
    delta_r = sat.state.r - sat.nominal.r
    delta_v = sat.state.v - sat.nominal.v

    k_r = 0.0001
    k_v = 0.1

    recovery_dv = -k_r*delta_r - k_v*delta_v

    max_dv = 0.015
    dv_mag = np.linalg.norm(recovery_dv)
    if dv_mag>max_dv:
        recovery_dv = recovery_dv/dv_mag*max_dv
    
    return recovery_dv

def find_smallest_safe_burn(sat,debris):
    r_hat,t_hat,n_hat = get_rtn_frame(sat.state.r,sat.state.v)
    directions = [
        t_hat,-t_hat, #best
        r_hat,-r_hat, #in between
        n_hat,-n_hat  #worst
    ]
    burns = [size*direction for size in burn_sizes for direction in directions]

    #every burn gets its own trial satellite, so one look ahead tests them all, right
    #through the moment of the crash and against all debris
    trials = {
        i: SpaceObject(i,StateVector(sat.state.r,sat.state.v + burn))
        for i,burn in enumerate(burns)
    }
    too_close = {}
    for i,_,min_d,_ in detect_f_collisions(trials,debris,limit = d_safe,horizon = look_ahead):
        too_close[i] = min(min_d,too_close.get(i,min_d))

    for i,burn in enumerate(burns):
        if i not in too_close:
            return burn

    #too late to get fully clear, so we get as far away as we can
    return burns[max(too_close,key = too_close.get)]

def compute_avoidance_maneuver(sat, debris, threats):
    """
    plans a burn to make right now, and a second one to go back to the nominal orbit
    returns burn, its time, recovery burn, its time, closest pass (km) after the burn
    the recovery is None if going back would lead into another collision
    """
    if not threats:
        return None,None,None,None,None

    delta_v = find_smallest_safe_burn(sat,debris)

    #we will fly the plan on a copy, so the real satellite never moves
    plan = deepcopy(sat)
    plan.state.v = plan.state.v + delta_v
    miss = min(
        predict_closest_approach(plan,debris[threat[0]],steps = look_ahead)[0]
        for threat in threats
    )

    #going back has to wait until the danger has passed and the thruster is ready again
    last_tca = max(threat[2] for threat in threats)
    recovery_time = max(last_tca + 500,cooldown + 200)

    propagate_to_time(plan,recovery_time)
    recovery_dv = compute_recovery_maneuver(plan)

    #going back must be safe too
    plan.state.v = plan.state.v + recovery_dv
    later = debris_at_time(debris,recovery_time)
    if detect_f_collisions({plan.id: plan},later,horizon = look_ahead):
        recovery_dv,recovery_time = None,None

    return delta_v,0.0,recovery_dv,recovery_time,miss
