from physics_engine.collisions import group_warnings_by_sat, detect_f_collisions
import numpy as np
from physics_engine.physics import propagate

#state recovery and storage

def backup(obj):
    saved = [obj.state.r.copy(), obj.state.v.copy()]
    if hasattr(obj,"nominal"):
        saved += [obj.nominal.r.copy(), obj.nominal.v.copy()]
    return saved

def restore(obj,backup):
    obj.state.r, obj.state.v = backup[:2]
    if hasattr(obj,"nominal"):
        obj.nominal.r, obj.nominal.v = backup[2:]

#we will propagate to that time

def propagate_to_time(obj,t,dt = 10):
    steps = int(t//dt)
    for _ in range(steps):
        propagate(obj,dt)

#helper to apply temp thrust
def apply_temp_delta_v(obj, delta_v):
    #a new array on purpose: += would also change the backup we restore from
    obj.state.v = obj.state.v + delta_v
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

def compute_avoidance_maneuver(sat, satellites, debris,threats):

    if not threats:
        return None,None,None,None

    primary = threats[0]
    tca = primary[2]
    #we will take a buffer time here for eg = 300
    buffer = 300
    t_m = max(tca-buffer,0)

    #we will backup state
    sat_backups_initial = {s.id: backup(s) for s in satellites.values()}
    deb_backups_initial = {d.id: backup(d) for d in debris.values()}
    
    # we will propagate all objects
    for s in satellites.values():
        propagate_to_time(s,t_m)
    for d in debris.values():
        propagate_to_time(d,t_m)
    
    #we will generate a direaction
    r_hat,t_hat,n_hat = get_rtn_frame(sat.state.r,sat.state.v)
    directions = [
        t_hat,-t_hat, #best
        r_hat,-r_hat, #in between
        n_hat         #worst
    ]
    best_solution = None
    best_dv_mag = float("inf")
    #now core heart of the loop that's epsilon
    eps_list = [0.001,0.003,0.005,0.01]

    sim_time = min(86400,tca+2000)
    steps = int(sim_time//10)

    for direction in directions:
        for eps in eps_list:
            direction = direction/np.linalg.norm(direction)
            delta_v = eps*direction
            # backup everything before going forward
            sat_backups = {s.id: backup(s) for s in satellites.values()}
            deb_backups = {d.id: backup(d) for d in debris.values()}

            #apply temp delta_v
            apply_temp_delta_v(sat, delta_v)

            #simulate forward
            for _ in range(steps):
                for s in satellites.values():
                    propagate(s,10)
            
                for d in debris.values():
                    propagate(d,10)

            warnings = detect_f_collisions({sat.id:sat},debris)

            #we will check the safety of the maneuver

            safe = len(warnings) == 0
            #restore full system
            for s in satellites.values():
                restore(s,sat_backups[s.id])
            for d in debris.values():
                restore(d,deb_backups[d.id])

            dv_mag = np.linalg.norm(delta_v)

            if safe:
                if dv_mag<best_dv_mag:
                    best_dv_mag = dv_mag
                    best_solution = (delta_v.copy(),t_m)       
        
    
    for s in satellites.values():
        restore(s, sat_backups_initial[s.id])

    for d in debris.values():
        restore(d, deb_backups_initial[d.id])
    
    if best_solution:
        delta_v,t_m = best_solution

        #estimate recovery time
        cooldown = 600
        recovery_time = t_m+cooldown+200

        #propagate temp to recovery time, with the avoidance burn included,
        #because that burn is what we have to recover from
        propagate_to_time(sat,t_m)
        apply_temp_delta_v(sat,delta_v)
        propagate_to_time(sat,recovery_time-t_m)
        recovery_dv = compute_recovery_maneuver(sat)

        #restore again
        for sat_obj in satellites.values():
            restore(sat_obj,sat_backups_initial[sat_obj.id])

        return delta_v,t_m,recovery_dv,recovery_time
    
    return None,None,None,None