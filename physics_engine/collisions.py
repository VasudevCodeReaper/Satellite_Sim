import numpy as np
from scipy.spatial import cKDTree
from physics_engine.physics import rk4_step
from physics_engine.objects import StateVector
d_crit = 0.12
def predict_closest_approach(sat,deb,dt = 1,steps = 3600):
    min_dist = float("inf")
    time_of_min = 0

    #we will look ahead on copies, so the real objects never move
    sat_state = StateVector(sat.state.r,sat.state.v)
    deb_state = StateVector(deb.state.r,deb.state.v)

    for step in range(steps):
        rel_r = deb_state.r - sat_state.r
        rel_v = deb_state.v - sat_state.v

        #at up to 15 km/s two objects can meet and separate between two steps,
        #so we find the closest point inside the step, not only at its start.
        #over one step the relative motion is almost a straight line
        tau = -np.dot(rel_r,rel_v)/(np.dot(rel_v,rel_v) + 1e-12)
        tau = min(max(tau,0.0),dt)
        d = np.linalg.norm(rel_r + tau*rel_v)

        if d<min_dist:
            min_dist = d
            time_of_min = step*dt + tau
        rk4_step(sat_state,dt)
        rk4_step(deb_state,dt)

    return min_dist, time_of_min 


def detect_f_collisions(satellites,debris):
    positions = []
    deb_list = list(debris.values())

    for deb in debris.values():
        positions.append(deb.state.r)

    kd_tree = cKDTree(positions)
    warnings = []
    for sat in satellites.values():
        near_idx = kd_tree.query_ball_point(sat.state.r,r = 150)
        for i in near_idx:
            deb = deb_list[i]
            rel_r = deb.state.r - sat.state.r
            rel_v = deb.state.v - sat.state.v

            d_now = np.linalg.norm(rel_r)
            if d_now>200:
                continue
            v_norm = np.linalg.norm(rel_v)

            #if the relative velocity is so small that collision has little to no prob
            if v_norm<1e-6:
                continue
            
            t = -np.dot(rel_r,rel_v)/(np.linalg.norm(rel_v)**2 + 1e-8)

            if t<0 or t>7200:
                continue
            min_d,tca = predict_closest_approach(sat,deb)

            if min_d<d_crit:
                warnings.append((sat.id,deb.id,min_d,tca))
    return warnings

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