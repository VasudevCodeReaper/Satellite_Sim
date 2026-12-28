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

#the longest way back we look at (sec), a bit more than one lap in low orbit.
#taking longer than that saves almost no fuel
longest_recovery = 6000

#the thruster can not give more than 15 m/s at once, we stay just below that (km/s)
max_burn = 0.0148

#burn sizes to try for a dodge (km/s)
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

def find_recovery_trips(sat,dt = 10):
    """
    for every possible arrival time, finds the two burns that bring the satellite back to its
    nominal orbit: one now to head back, and one on arrival to settle in. with a single burn
    it could only cross the nominal orbit, and would leave it again on the other side
    """
    #we fly the nominal orbit, the satellite, and three copies of it that get a tiny push
    #along x, y and z. the copies show how far a burn moves the point of arrival
    push = 1e-6
    table = StateVector(
        [sat.nominal.r] + 4*[sat.state.r],
        [sat.nominal.v,sat.state.v] + [sat.state.v + push*axis for axis in np.eye(3)]
    )
    trips = []

    for t in range(dt,longest_recovery + dt,dt):
        rk4_step(table,dt)
        if t<cooldown:
            continue

        moves_r = (table.r[2:] - table.r[1]).T/push
        moves_v = (table.v[2:] - table.v[1]).T/push
        first = np.linalg.solve(moves_r,table.r[0] - table.r[1])
        second = table.v[0] - (table.v[1] + moves_v@first)

        sizes = [np.linalg.norm(first),np.linalg.norm(second)]
        trips.append({
            "time": t,"first": first,"moves_r": moves_r,
            "fuel": sum(sizes),"biggest": max(sizes)
        })
    return trips

def aim_recovery(sat,trip,dt = 10):
    """
    flies a trip for real and corrects its first burn, until it arrives within 1 cm
    returns first burn, second burn, and the state of the nominal orbit on arrival,
    or None if the corrected burns turn out to be too much for the thruster
    """
    first = trip["first"]
    for _ in range(5):
        table = StateVector([sat.nominal.r,sat.state.r],[sat.nominal.v,sat.state.v + first])
        for _ in range(trip["time"]//dt):
            rk4_step(table,dt)
        miss = table.r[0] - table.r[1]
        if np.linalg.norm(miss)<1e-5:
            second = table.v[0] - table.v[1]
            if max(np.linalg.norm(first),np.linalg.norm(second))>max_burn:
                return None
            return first,second,StateVector(table.r[0],table.v[0])
        first = first + np.linalg.solve(trip["moves_r"],miss)
    return None

def recovery_is_safe(sat,first,home,t,debris):
    #the whole trip must be safe, and the nominal orbit after it too
    on_trip = SpaceObject(sat.id,StateVector(sat.state.r,sat.state.v + first))
    if detect_f_collisions({sat.id: on_trip},debris,horizon = t):
        return False
    at_home = SpaceObject(sat.id,home)
    return not detect_f_collisions({sat.id: at_home},debris_at_time(debris,t),horizon = look_ahead)

def compute_recovery_maneuvers(sat,debris,more_burns = 2):
    """
    plans the burns that bring the satellite back to its nominal orbit
    returns a list of (sec from now, burn), empty if there is no safe way back
    """
    trips = find_recovery_trips(sat)

    #we keep the cheapest trip of every 10 minutes, in case the best one is not safe
    best = {}
    for trip in trips:
        part = trip["time"]//600
        if trip["biggest"]<=max_burn and (part not in best or trip["fuel"]<best[part]["fuel"]):
            best[part] = trip

    blocked = False
    for trip in sorted(best.values(),key = lambda trip: trip["fuel"]):
        aimed = aim_recovery(sat,trip)
        if aimed is None:
            continue
        first,second,home = aimed
        if recovery_is_safe(sat,first,home,trip["time"],debris):
            return [(0,first),(trip["time"],second)]
        blocked = True

    if blocked or more_burns==0:
        return []

    #too far off for two burns, so the thruster gives all it has now, and as soon as it is
    #ready again we plan the rest from there
    first = min(trips,key = lambda trip: trip["biggest"])["first"]
    first = first*min(1,max_burn/np.linalg.norm(first))
    later = deepcopy(sat)
    later.state.v = later.state.v + first
    if detect_f_collisions({sat.id: later},debris,horizon = cooldown):
        return []
    propagate_to_time(later,cooldown)
    rest = compute_recovery_maneuvers(later,debris_at_time(debris,cooldown),more_burns - 1)
    return [(0,first)] + [(cooldown + t,burn) for t,burn in rest] if rest else []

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
    plans a burn to make right now, and the burns that bring the satellite back to its
    nominal orbit afterwards
    returns burn, its time, list of (time, burn) for the way back, closest pass (km) after
    the first burn. the list is empty if there is no safe way back
    """
    if not threats:
        return None,None,[],None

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
    wait = max(last_tca + 500,cooldown + 200)
    wait = int(np.ceil(wait/10)*10) #we fly in steps of 10 sec

    propagate_to_time(plan,wait)
    recovery = compute_recovery_maneuvers(plan,debris_at_time(debris,wait))

    return delta_v,0.0,[(wait + t,burn) for t,burn in recovery],miss
