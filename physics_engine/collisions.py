import numpy as np
from scipy.spatial import cKDTree
from physics_engine.physics import rk4_step
from physics_engine.objects import StateVector, SpaceObject
d_crit = 0.12

def closest_in_step(rel_r,rel_v,dt):
    """
    closest distance within one step, and when it happens
    at up to 15 km/s two objects can meet and separate between two steps, so we
    look inside the step. over one step the relative motion is almost a straight line
    """
    tau = -np.dot(rel_r,rel_v)/(np.dot(rel_v,rel_v) + 1e-12)
    tau = min(max(tau,0.0),dt)
    return np.linalg.norm(rel_r + tau*rel_v), tau

def predict_closest_approach(sat,deb,dt = 1,steps = 3600):
    min_dist = float("inf")
    time_of_min = 0

    #we will look ahead on copies, so the real objects never move
    sat_state = StateVector(sat.state.r,sat.state.v)
    deb_state = StateVector(deb.state.r,deb.state.v)

    for step in range(steps):
        d,tau = closest_in_step(deb_state.r - sat_state.r,deb_state.v - sat_state.v,dt)

        if d<min_dist:
            min_dist = d
            time_of_min = step*dt + tau
        rk4_step(sat_state,dt)
        rk4_step(deb_state,dt)

    return min_dist, time_of_min 


def detect_f_collisions(satellites,debris,limit = d_crit,horizon = 3600,dt = 10):
    """
    finds every satellite and debris that will pass closer than limit (km) within
    the next horizon seconds, no matter how far apart they are right now
    """
    sats = list(satellites.values())
    debs = list(debris.values())
    if not sats or not debs:
        return []

    #all objects fly together in one table, satellites first, because one step
    #for thousands of objects takes hardly longer than one step for a few
    n = len(sats)
    table = StateVector([obj.state.r for obj in sats+debs],[obj.state.v for obj in sats+debs])
    closest = {}

    for step in range(int(horizon//dt)):
        r,v = table.r,table.v

        #only objects that can reach each other before the next step matter
        speed = np.linalg.norm(v,axis = 1)
        reach = (speed[:n].max() + speed[n:].max())*dt + limit
        kd_tree = cKDTree(r[n:])

        for i,near_idx in enumerate(kd_tree.query_ball_point(r[:n],r = reach)):
            for j in near_idx:
                #a quick look first, in a 10 sec step it is right to about 5 m
                d,_ = closest_in_step(r[n+j] - r[i],v[n+j] - v[i],dt)
                if d>limit+0.1:
                    continue

                #it gets close, so now we look at this step second by second
                min_d,t = predict_closest_approach(
                    SpaceObject(None,StateVector(r[i],v[i])),
                    SpaceObject(None,StateVector(r[n+j],v[n+j])),
                    dt = 1,steps = int(dt)
                )
                if min_d<limit and ((i,j) not in closest or min_d<closest[i,j][0]):
                    closest[i,j] = (min_d,step*dt + t)

        rk4_step(table,dt)

    return [(sats[i].id,debs[j].id,min_d,tca) for (i,j),(min_d,tca) in closest.items()]

def group_warnings_by_sat(warnings):
    grouped = {}
    for sat_id,deb_id,min_d,tca in warnings:
        if sat_id not in grouped:
            grouped[sat_id] = []
        grouped[sat_id].append((deb_id,min_d,tca))
    
    #we will sort by risk
    for sat_id in grouped:
        grouped[sat_id].sort(key = lambda x:(x[1],x[2]))
                            # min_d first than tca

    return grouped    