import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from mechanism import *

# Known Variables from intial start:
L2 = 2 #in Linkage 2 Length (rotation Joint)
L3 = 3 #in Linkage 3 Length
Z = 30 #deg Starting angle for linkage


def L1_Length(L2, L3, Z): #Position tracker
    # Law of Cosines
    L1 = (L2 * np.cos(Z)) + np.sqrt((L3**2) - (L2**2 * (np.sin(Z))**2))

    return L1

def L1_Vel(L2, L3, Z): #Change in Length
    # Law of Cosines
    dL1dt = (-L2 * np.sin(Z)) - (L2**2 * (np.sin(Z)**2) * (np.cos(Z)**2))/(np.sqrt((L3**2) - (L2**2 * (np.sin(Z))**2)))

    return dL1dt

def L1_Accel(L2, L3, Z): #Change in Vel
    # Law of Cosines
    d2L1dt2 = (-L2 * np.sin(Z)) - (np.sqrt((L3**2) - (L2**2 * (np.sin(Z))**2)))

    return d2L1dt2

class Stepper_Motor():
    def NumberofSteps():

        return 
    
    def reset(self):
        self.current_step = 0
        self.current_angle = 0
    

# Plot the angles, angular velocity, and angular acceleration of vector d
fig, ax = plt.subplots(nrows=3, ncols=1)
ax[0].plot(time, d.pos.thetas, color='maroon')
ax[1].plot(time, d.vel.omegas, color='maroon')
ax[2].plot(time, d.acc.alphas, color='maroon')

ax[0].set_ylabel(r'$\theta$')
ax[1].set_ylabel(r'$\omega$')
ax[2].set_ylabel(r'$\alpha$')

ax[2].set_xlabel(r'Time (s)')
ax[0].set_title(r'Analysis of $\vec{d}$')

for a in (ax[0], ax[1], ax[2]):
    a.minorticks_on()
    a.grid(which='both')

fig.set_size_inches(7, 7)
# fig.savefig('../images/analysis_d.png')