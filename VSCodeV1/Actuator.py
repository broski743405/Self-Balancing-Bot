import numpy as np

# Known Variables from intial start:
L2 = 2 #in Linkage 2 Length (rotation Joint)
L3 = 3 #in Linkage 3 Length
Z = 30 #deg Starting angle for linkage

class Linkage():
    def __init__(self, CrankLength, RodLength):
        self.crank = CrankLength
        self.rod = RodLength
    
    def LinkageLength(self, theta):

        # Reverse Law of Cosines
        L1 = (self.crank * np.cos(theta)) + np.sqrt((self.rod**2) - (self.rod**2 * (np.sin(theta))**2))
        A = 5 #deg starting crank angle relative to a flat surface
        Px = L1*np.cos(theta + A)
        Py = L1*np.sin(theta + A)
        return L1, Px, Py
    
    def L1_Vel(self, L2, L3, Z): #Change in Length
        # Law of Cosines
        dL1dt = (-L2 * np.sin(Z)) - (L2**2 * (np.sin(Z)**2) * (np.cos(Z)**2))/(np.sqrt((L3**2) - (L2**2 * (np.sin(Z))**2)))

        return dL1dt

    def L1_Accel(self, L2, L3, Z): #Change in Vel
        # Law of Cosines
        d2L1dt2 = (-L2 * np.sin(Z)) - (L2**2 * (np.sin(Z)**2) * (np.cos(Z)**2))/(np.sqrt((L3**2) - (L2**2 * (np.sin(Z))**2)))

        return d2L1dt2

