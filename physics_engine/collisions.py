import numpy as np
from scipy.spatial import cKDTree
from physics_engine.physics import propagate
d_crit = 0.12
def predict_closest_approach(sat,deb,dt = 1,steps = 3600):
    min_dist = float("inf")
    time_of_min = 0

    sat_state = sat.state.r.copy(), sat.state.v.copy()
    deb_state = deb.state.r.copy(), deb.state.v.copy()

    for step in range(steps):
        d = np.linalg.norm(sat.state.r - deb.state.r)

        if d<min_dist:
            min_dist = d
            time_of_min = step*dt
        propagate(sat,dt)
        propagate(deb,dt)

    sat.state.r, sat.state.v = sat_state
    deb.state.r, deb.state.v = deb_state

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