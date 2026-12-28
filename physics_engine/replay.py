"""
Flies a whole encounter and writes down where everything was, so the visualizer in docs/ can show it.

python -m physics_engine.replay     records the runs that the page shows, into docs/runs.json
"""
import json
from pathlib import Path
import numpy as np

from physics_engine.avoidance import compute_avoidance_maneuver, cooldown, get_rtn_frame, propagate_to_time
from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat, predict_closest_approach
from physics_engine.main import create_test_system
from physics_engine.objects import StateVector, SpaceObject, Satellite, Debris
from physics_engine.physics import MU, RE, rk4_step

#we write down one state every 30 sec. with position and speed together, the page can draw
#the curve in between to within a few cm
every = 30

#how long we watch before the alarm, and once the satellite is home (sec)
lead = 600
extra = 900

#other debris is only written down if it comes this close to the satellite (km)
nearby = 150


def turn(v,axis,degrees):
    a = np.radians(degrees)
    return v*np.cos(a) + np.cross(axis,v)*np.sin(a) + axis*np.dot(axis,v)*(1 - np.cos(a))

def rewind(state,seconds):
    #where was it this long ago? flying backwards is just flying with the speed turned around
    past = StateVector(state.r,-state.v)
    steps = max(1,int(np.ceil(seconds/10)))
    for _ in range(steps):
        rk4_step(past,seconds/steps)
    return StateVector(past.r,-past.v)

def make_encounter(angle,warning,height = 550,miss = 0.01,lat = 12.0,heading = 40.0):
    """
    a satellite and a piece of debris on two orbits that cross at this angle (degrees), and
    that would pass miss (km) apart after warning (sec). lat and heading say where they meet,
    and which way the satellite is flying there (degrees north of east)
    """
    lat = np.radians(lat)
    up = np.array([np.cos(lat),0,np.sin(lat)])
    east = np.array([0.0,1.0,0.0])
    r = (RE + height)*up
    v = np.sqrt(MU/np.linalg.norm(r))*turn(east,up,heading)

    #a bit faster than the satellite, or they would meet again every half lap
    v_deb = 1.006*turn(v,up,angle)
    side = np.cross(v_deb - v,up)
    r_deb = r + miss*side/np.linalg.norm(side)

    #we start at the crash and fly both back in time
    start = rewind(StateVector([r,r_deb],[v,v_deb]),warning)
    return Satellite(1,StateVector(start.r[0],start.v[0])),{101: Debris(101,StateVector(start.r[1],start.v[1]))}

def make_crowd(pieces,lowest = 450,highest = 900):
    """
    debris on circular orbits, spread evenly. there is no chance in it: the page follows the
    same rule, so we do not have to send it thousands of positions
    """
    i = np.arange(1,pieces + 1)
    a,b,c,d = [(0.5 + i*step)%1 for step in (0.8566748838545029,0.733891856627126,0.6287067210378087,0.5385972572236101)]
    radius = RE + lowest + (highest - lowest)*a
    tilt,node,phase = np.arccos(1 - 2*b),2*np.pi*c,2*np.pi*d

    zero = np.zeros(pieces)
    u = np.array([np.cos(node),np.sin(node),zero])
    w = np.array([-np.sin(node)*np.cos(tilt),np.cos(node)*np.cos(tilt),np.sin(tilt)])
    r = radius*(u*np.cos(phase) + w*np.sin(phase))
    v = np.sqrt(MU/radius)*(w*np.cos(phase) - u*np.sin(phase))
    return {1000 + k: Debris(1000 + k,StateVector(r[:,k],v[:,k])) for k in range(pieces)}

def numbers(r,v,digits = 6):
    #1 mm for the satellite and 0.1 m for debris is plenty, and keeps the file small
    return [round(float(x),digits) for x in r] + [round(float(x),digits + 3) for x in v]

def record(sat,debris):
    """
    finds the danger, plans the dodge and the way home, and flies all of it for real
    returns a dict that is ready for json. sat really moves, debris does not
    """
    warnings = detect_f_collisions({sat.id: sat},debris)
    if not warnings:
        raise ValueError("nothing comes close to this satellite, so there is nothing to show")
    threats = group_warnings_by_sat(warnings)[sat.id]
    dodge,_,recovery,_ = compute_avoidance_maneuver(sat,debris,threats)
    burns = [(0,dodge)] + recovery
    end = burns[-1][0] + extra if recovery else int(max(t for _,_,t in threats)//10*10) + 6*extra

    events = [
        {"time": 0,"what": "alarm","debris": deb_id,"km": round(float(min_d),4),"in": round(float(tca),2)}
        for deb_id,min_d,tca in sorted(threats,key = lambda threat: threat[2])
    ]
    ids = list(debris)
    table = StateVector([debris[i].state.r for i in ids],[debris[i].state.v for i in ids])
    times,rows,table_rows,fuel = [],{"satellite": [],"planned": []},[],[]
    closest = {i: np.inf for i in ids}

    def write_down(now,flown,planned,pieces):
        times.append(now)
        rows["satellite"].append(numbers(flown.r,flown.v))
        rows["planned"].append(numbers(planned.r,planned.v))
        table_rows.append((pieces.r,pieces.v))
        fuel.append(round(sat.fuel,3))

    #the quiet minutes before the alarm
    for now in range(-lead,0,every):
        flown,pieces = rewind(sat.state,-now),rewind(table,-now)
        write_down(now,flown,flown,pieces)

    for now in range(0,end + 1,10):
        burning = [burn for t,burn in burns if t==now]
        if now%every==0 or burning or now==end:
            write_down(now,sat.state,sat.nominal,table)
        for burn in burning:
            sat.apply_delta_v(burn,now)
            r_hat,t_hat,n_hat = get_rtn_frame(sat.state.r,sat.state.v)
            events.append({
                "time": now,"what": "dodge" if now==0 else "burn","m_s": round(float(np.linalg.norm(burn))*1000,3),
                "rtn": [round(float(np.dot(burn,axis))*1000,4) for axis in (r_hat,t_hat,n_hat)]
            })
            #the speed jumps here, so this moment is written down twice: before and after
            write_down(now,sat.state,sat.nominal,table)
            if now==0:
                dodged = StateVector(sat.state.r,sat.state.v)
            if recovery and now==burns[-1][0]:
                events.append({"time": now,"what": "home","km": round(float(np.linalg.norm(sat.state.r - sat.nominal.r)),7)})

        #how close does everything get until the next step? over 10 sec it moves almost straight
        rel_r,rel_v = table.r - sat.state.r,table.v - sat.state.v
        tau = np.clip(-np.sum(rel_r*rel_v,axis = 1)/(np.sum(rel_v*rel_v,axis = 1) + 1e-12),0,10)
        for i,d in zip(ids,np.linalg.norm(rel_r + tau[:,None]*rel_v,axis = 1)):
            closest[i] = min(closest[i],d)

        propagate_to_time(sat,10)
        rk4_step(table,10)

    for deb_id,_,tca in threats:
        d,t = predict_closest_approach(SpaceObject(sat.id,dodged),debris[deb_id],steps = int(tca) + cooldown)
        events.append({"time": round(float(t),3),"what": "pass","debris": deb_id,"km": round(float(d),4)})
    events.sort(key = lambda event: event["time"])

    dangerous = {deb_id for deb_id,_,_ in threats}
    shown = sorted((i for i in ids if i in dangerous or closest[i]<nearby),key = closest.get)[:12]
    return {
        "time": times,"fuel": fuel,**rows,
        "debris": {i: [numbers(r[ids.index(i)],v[ids.index(i)],4) for r,v in table_rows] for i in shown},
        "events": events
    }


def demo():
    satellites,debris = create_test_system()
    return satellites[1],debris

#name, one line about it, how to set it up, and how many pieces of the crowd are in it
runs = [
    ("Catching up","The demo in main.py. The debris is 20 km ahead and a little slower.",demo,0),
    ("Crossing","Two orbits that cross at a right angle, half an hour from now.",lambda: make_encounter(90,1800),0),
    ("Head-on","Almost straight at each other, at 15 km/s.",lambda: make_encounter(168,2700,heading = 20),0),
    ("Last second","Only 9 seconds of warning.",lambda: make_encounter(100,9,heading = 55),0),
    ("In a crowd","5,000 pieces of debris at once. The engine checks them all.",lambda: make_encounter(75,1500,height = 640,heading = 62),5000),
]

if __name__ == "__main__":
    recorded = []
    for name,text,setup,crowd in runs:
        sat,debris = setup()
        run = record(sat,{**debris,**(make_crowd(crowd) if crowd else {})})
        recorded.append({"name": name,"text": text,"crowd": crowd,**run})
        print(name,"|",len(run["time"]),"states |",[(e["time"],e["what"],e.get("m_s",e.get("km"))) for e in run["events"]])
    target = Path(__file__).parent.parent/"docs"/"runs.json"
    target.parent.mkdir(exist_ok = True)
    target.write_text(json.dumps(recorded,separators = (",",":")) + "\n")
    print("wrote",target,target.stat().st_size//1024,"KB")
