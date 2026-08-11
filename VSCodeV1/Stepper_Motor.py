import numpy as np
import pandas as pd

class Stepper():

    def __init__(self, steps_per_rev = 200, microstep = 16):
        # Key Categories for a stepper motor
        # Angle, Steps per Rev, 
        # Have the stepper motor function on microstep

        # 200 Steps per revolution
        # 1.8deg per step
        # Rated Current 0.8-1.5A per phase
        self.steps_per_rev = steps_per_rev
        self.microstep = microstep
        self.total_steps = steps_per_rev * microstep # 3200 total microsteps per revolution

        self.step_angle = (2*np.pi)/self.total_steps        # in RADIANS
        self.angle = 0                                      # Where the Motor IS
        self.target_angle = 0                               # Where the Motor WANTS TO BE
        self.max_speed = 2   # rad/s
    
    def set_target(self, angle):
        self.target_angle = angle                 

    def update_angle(self, dt):

        error = self.target_angle - self.angle              # Where it wants to be minus where it is
        # ^ How far am I?
        max_step = self.max_speed * dt                      # How far can we move in a certain time period
        # Change in Theta = omega * dt

        if abs(error) > max_step:
            self.angle = np.sign(error) * max_step          # If the error is more than the maximum amount of steps,
                                                            # move towards the target angle at max speed 
        else:
            self.angle = self.target_angle                  # If the error is less, than "move" to the current target if not already there?

    def get_angle(self):
        return self.angle