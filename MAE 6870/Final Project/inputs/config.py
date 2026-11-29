##### IMPORTS
import numpy as np
from pathlib import Path

##### SELF-DEFINED IMPORTS

##### USER INPUTS
sim_iterations = 2000 # () number of simulation iterations
sim_time_step = 0.01 # (s) time step for single simulation frame

velocity_limit = 0.1 # (m/s) threshold for agent velocity

formation_gain = 1.0 # () gain for formation control
position_gain = 1.0 # () gain for position tracking control

##### FORMATION INPUTS
comms = ( # tuple of all agent communications
    [1, 3, 4, 5, 7],
    [0, 2, 3],
    [1, 3, 6],
    [0, 1, 2, 4],
    [0, 3, 5],
    [0, 4, 6, 7],
    [2, 5, 7],
    [0, 5, 6]
)

positions = np.array([ # array of all final desired global robot positions
    [0.0, 0.0],
    [0.4, 0.0],
    [2*0.4, 0.0],
    [0.4, 0.4],
    [0.0, 2*0.4],
    [-0.4, 0.4],
    [-2*0.4, 0.0],
    [-0.4, 0.0]
])

initial_poses = np.array([ # initial robot poses
    [-1.2, 0.3],
    [-0.3, 0.3],
    [0.3, 0.3],
    [1.2, 0.3],
    [-1.2, -0.3],
    [-0.3, -0.3],
    [0.3, -0.3],
    [1.2, -0.3]
])

##### SCRIPT ARGUMENTS

##### SCRIPT DIRECTORIES
INP_DIR = Path('inputs') # inputs directory
UTI_DIR = Path('utils') # utils directory
VID_DIR = Path('vids') # video directory
FIG_DIR = Path('figs') # figure directory
DAT_DIR = Path('data') # data directory

LOC_DIR = None # local script execution directory
ALL_DIR = None # all directories

##### SIMULATION DATA
t_log_name = 't_log.npy'
poses_log_name = 'poses_log.npy'

t_log = [] # empty time log
poses_log = [] # empty poses log
