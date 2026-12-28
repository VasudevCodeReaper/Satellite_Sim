import numpy as np

#mu is Earth's std gravitational parameter,
MU = 398600.4418
# Constants
J2 = 1.08263e-3
RE = 6378.137  # km


def j2_acceleration(r):
    """
    r: position vector (km), or a table with one position per row
    returns J2 perturbation acceleration (km/s^2)
    """
    r = np.array(r, dtype=float)
    x, y, z = r.T
    r_norm = np.linalg.norm(r,axis = -1)

    factor = (3/2) * J2 * MU * (RE**2) / (r_norm**5)

    zx_ratio = (z**2) / (r_norm**2)

    ax = factor * x * (5*zx_ratio - 1)
    ay = factor * y * (5*zx_ratio - 1)
    az = factor * z * (5*zx_ratio - 3)

    return np.array([ax, ay, az]).T

def gravity_acceleration(r):
    """
    r : position vector, or a table with one position per row
    returns acceleration (km/s^2)
    """
    norm_r = np.linalg.norm(r,axis = -1,keepdims = True)
    return -MU*r/(norm_r**3)

def total_acceleration(r):
    return j2_acceleration(r)+gravity_acceleration(r)

# we will set up rungde-kutta 4 integration approximation

def rk4_step(state,dt):
    """
    state is same as statevector
    dt is the timestamp in secondd
    """

    r = state.r
    v = state.v

    #k1
    a1 = total_acceleration(r)
    k1_r = v
    k1_v = a1

    #k2
    a2 = total_acceleration(r+0.5*dt*k1_r)
    k2_r = v+0.5*dt*k1_v
    k2_v = a2

    #k3
    a3 = total_acceleration(r+0.5*dt*k2_r)
    k3_r = v+0.5*dt*k2_v
    k3_v = a3

    #k4
    a4 = total_acceleration(r+dt*k3_r)
    k4_r = v+dt*k3_v
    k4_v = a4

    #updation
    rn = r+(dt/6)*(k1_r+2*k2_r+2*k3_r+k4_r)
    vn = v+(dt/6)*(k1_v+2*k2_v+2*k3_v+k4_v)

    state.r = rn
    state.v = vn

    return state

def propagate(obj, dt):
    """
    obj: sat or deb
    dt : timestamp
    """
    rk4_step(obj.state,dt)

    #a satellite also has a nominal orbit, and that moves on with time too
    if hasattr(obj,"nominal"):
        rk4_step(obj.nominal,dt)
