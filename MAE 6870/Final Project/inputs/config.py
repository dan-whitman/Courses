##### IMPORTS
import numpy as np
import argparse
from pathlib import Path

##### SELF-DEFINED IMPORTS

##### USER INPUTS
sim_iterations = 3000 # () number of simulation iterations
sim_time_step = 0.01 # (s) time step for single simulation frame

# velocity_limit = 1.0 # (m/s) threshold for agent velocity
velocity_limit = np.inf # (m/s) threshold for agent velocity

formation_gain = 10.0 # () gain for formation control
position_gain = 5.0 # () gain for position tracking control

control_gains = (0.2, 0.8) # () weights for formation control velocities / position control velocities (SUM TO 1.0)

flex_period = 5 # (s) period for top agent to flex formation
flex_range = 0.5 # (m) amplitude of formation flex

##### FORMATION INPUTS (2D)
position_control_indices_2d = (0, 5) # indices that implement position control

comms_2d_r = ( # tuple of all agent communications (RIGID)
    [1, 2, 3, 4],
    [0, 2, 5],
    [0, 1, 5],
    [0, 4, 5],
    [0, 3, 5],
    [1, 2, 3, 4]
)
comms_2d_n = ( # tuple of all agent communications (NONRIGID)
    [1, 2, 3, 4],
    [0, 5],
    [0, 5],
    [0, 5],
    [0, 5],
    [1, 2, 3, 4]
)

positions_2d = np.array([ # (m) array of all final desired global robot positions
    [0.0, 0.0],
    [-0.75, 1.0],
    [-0.25, 1.0],
    [0.25, 1.0],
    [0.75, 1.0],
    [0.0, 2.0]
])

initial_poses_2d = np.array([ # (m) initial robot poses
    [-0.5, -0.25],
    [-0.5, 0.25],
    [0.0, 0.25],
    [0.0, -0.25],
    [0.5, -0.25],
    [0.5, 0.25]
])

##### FORMATION INPUTS (3D)
position_control_indices_3d = None

comms_3d_r = None
comms_3d_n = None

positions_3d = None

initial_poses_3d = None

##### SCRIPT ARGUMENTS
argparser = argparse.ArgumentParser(description='Formation Control Project') # creating parser

argparser.add_argument('-d', '--dim', type=int, required=False, default=2, help='(2) for 2D formation, (3) for 3D formation') # formation dimension argument
argparser.add_argument('-r', '--rigid', type=str, required=False, default='r', help='\'r\' for rigid formation, \'n\' for non-rigid formation') # formation rigidity graph

args = None # 

##### SCRIPT DIRECTORIES
INP_DIR = Path('inputs') # inputs directory
UTI_DIR = Path('utils') # utils directory
VID_DIR = Path('vids') # video directory
FIG_DIR = Path('figs') # figure directory
DAT_DIR = Path('data') # data directory

LOC_DIR = None # local script execution directory
ALL_DIR = None # all directories

##### SIMULATION DATA
t_log = [] # empty time log
poses_log = [] # empty poses log
