##### IMPORTS
import numpy as np
import argparse
from pathlib import Path

##### SELF-DEFINED IMPORTS

##### USER INPUTS
sim_iterations = 3000 # () number of simulation iterations
sim_time_step = 0.01 # (s) time step for single simulation frame

velocity_limit = 2.0 # (m/s) threshold for agent velocity

formation_gain = 20.0 # () gain for formation control
position_gain = 10.0 # () gain for position tracking control

control_gains = (0.2, 0.8) # () weights for formation control velocities / position control velocities (SUM TO 1.0)

flex_period = 10.0 # (s) period for top agent to flex formation
flex_range = 1.0 # (m) amplitude of formation flex
flex_angle = np.pi / 2 # (rad) amplitude of rotational flex angle

##### FORMATION INPUTS (2D)
position_rotate_indices_2d = ( )
position_hold_indices_2d = ( ) # indices that implement position control

comms_2d_r = ( # tuple of all agent communications (GLOBALLY RIGID)
    [1, 2, 3, 4],
    [0, 2, 3],
    [0, 1, 3, 4],
    [0, 1, 2, 4],
    [0, 2, 3],
)
comms_2d_n = ( # tuple of all agent communications (MINIMALLY RIGID)
    [1, 2],
    [0, 2, 3],
    [0, 1, 3, 4],
    [1, 2, 4],
    [2, 3],
)

positions_2d = np.array([ # (m) array of all final desired global robot positions
    [-0.5, 0.0],
    [0.5, 0.0],
    [-0.5, 1.0],
    [0.5, 1.0],
    [0.0, 1.5]
])

initial_poses_2d = np.array([ # (m) initial positions of agents
    [0.0, 0.5],
    [0.0, -0.5],
    [-0.5, 0.0],
    [0.5, 0.0],
    [0.0, 0.0]
])

z_additions_2d = np.array([ # (m) additional z offsets for augmented rigidty rank showcase
    1.0,
    2.0,
    0.0,
    0.0,
    0.0,
])

##### FORMATION INPUTS (3D)
position_rotate_indices_3d = (1, 2, 3) # indices for agents to rotate
position_hold_indices_3d = (0, 4, 5, 6, 7) # indices that implement position control

comms_3d_r = ( # tuple of all agent communications (MINIMALLY RIGID)
    [1, 2, 3, 4, 5, 6],
    [0, 2, 3, 7],
    [0, 1, 3, 7],
    [0, 1, 2, 4, 7],
    [0, 3, 5, 6, 7],
    [0, 4, 6, 7],
    [0, 4, 5, 7],
    [1, 2, 3, 4, 5, 6]
)
comms_3d_n = ( # tuple of all agent communications (NONRIGID)
    [1, 2, 3, 4, 5, 6],
    [0, 2, 3, 7],
    [0, 1, 3, 7],
    [0, 1, 2, 7],
    [0, 5, 6, 7],
    [0, 4, 6, 7],
    [0, 4, 5, 7],
    [1, 2, 3, 4, 5, 6]
)

positions_3d = np.array([
    [0.0, 0.0, 0.0],
    [0.0, -0.75, 1.0],
    [0.25, -0.5, 1.0],
    [-0.25, -0.5, 1.0],
    [-0.25, 0.5, 1.0],
    [0.25, 0.5, 1.0],
    [0.0, 0.75, 1.0],
    [0.0, 0.0, 2.0]
])

initial_poses_3d_c = np.copy(positions_3d) # (m) direct copy to avoid transients
initial_poses_3d_c[2,:] = np.array([0.25, -0.75, 1.0]) # adjust starting location for agent 2
initial_poses_3d_c[3,:] = np.array([-0.25, -0.75, 1.0]) # adjust starting location for agent 2

initial_poses_3d_a = np.copy(initial_poses_3d_c) # copy for manipulation
initial_poses_3d_a[[2, 3]] = initial_poses_3d_a[[3, 2]] # swap two rows

z_additions_3d = np.array([ # (m) additional z offsets for augmented rigidty rank showcase
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0
])

##### SCRIPT ARGUMENTS
argparser = argparse.ArgumentParser(description='Formation Control Project') # creating parser

argparser.add_argument('-d', '--dim', type=int, required=False, default=2, help='(2) for 2D formation, (3) for 3D formation') # formation dimension argument
argparser.add_argument('-m', '--move', type=int, required=False, default=1, help='(1) for movement, (0) for no movement') # formation movement argument

args = None # 

##### SCRIPT DIRECTORIES
INP_DIR = Path('inputs') # inputs directory
UTI_DIR = Path('utils') # utils directory
VID_DIR = Path('vids') # video directory
FIG_DIR = Path('figs') # figure directory
DAT_DIR = Path('data') # data directory

LOC_DIR = None # local script execution directory
ALL_DIR = None # all directories
