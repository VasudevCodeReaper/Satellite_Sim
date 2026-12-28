import numpy as np

class StateVector:
    def __init__(self,r,v):
        """we will define the coordinates with respect to coord"""
        self.r = np.array(r,dtype=float)
        self.v = np.array(v,dtype=float)

    # how will it be represented in terminal
    def __repr__(self):
        r = [round(x, 2) for x in self.r]
        v = [round(x, 4) for x in self.v]
        return f"Pos = {self.r}, Vel = {self.v}"


class SpaceObject:
    """
        we will define some universal properties for:
        sat
        debris
    """
    def __init__(self,obj_id,state):
        self.id = obj_id
        self.state = state


class Satellite(SpaceObject):
    def __init__(self,obj_id,state,fuel = 50.0,dry_mass = 500.0):
        super().__init__(obj_id,state)

        self.fuel = fuel
        self.dry_mass = dry_mass
        self.mass = fuel+dry_mass
        """
        for the cooldown condition we will take -inf as anchor
        initialize last burn time so first is always allowed
        """
        self.lbt = -np.inf

        #Nominal orbit state: where the satellite would be without any burns.
        #propagate() moves it along together with the real state
        self.nominal = StateVector(self.state.r,self.state.v)

        #planned burns that bring it back there, as (time, delta_v)
        self.recovery = []

    def apply_delta_v(self,delta_v,current_time,isp = 300.0,g0 = 9.80665):
        """
        instantaneous burn delta_V
        delta_v = numpy array (km/s)
        """
        delta_v = np.array(delta_v, dtype=float)
        dv_mag = np.linalg.norm(delta_v)*1000 #conversion to -> m/s

        # there is burn limit too of 15m/s
        if dv_mag > 15:
            raise ValueError("Delta - V exceeds the limit")
        
        #cooldown limit (600 sec)
        if current_time - self.lbt<600:
            raise ValueError("Thruster can't be pushed cooldown is on")
        
        #Tsiolkovsky rocket equation application

        delta_m = self.mass * (1-np.exp(-dv_mag / (isp*g0)))

        if delta_m > self.fuel:
            raise ValueError("Not enough fuel")
        
        # after checking the necessary conditions we apply thrust
        self.state.v += delta_v
        #updating mass after burn
        self.fuel -= delta_m
        self.mass -= delta_m

        self.lbt = current_time
    
    def __repr__(self):
        return f"Satellite(id = {self.id}, fuel = {self.fuel:.2f} kg)"
    
class Debris(SpaceObject):
    def __init__(self,obj_id,state):
        super().__init__(obj_id,state)

    def __repr__(self):
        return f"Debris(id = {self.id})"
    
