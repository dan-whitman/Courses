##### IMPORTS
import numpy as np
from pathlib import Path

##### SELF-DEFINED IMPORTS

##### SIMULATION PARAMETERS
N = 24 # number of robots
T = 200 # number of trials to run
K = 300 # number of service intervals per trial

initial_demands = (6, 6, 4, 4) # initial task demand distribution
patch_coords = (
    np.array([0.0, 0.0]),
    np.array([1.0, 0.0]),
    np.array([1.0, 1.0]),
    np.array([0.0, 1.0])
)

M = len(patch_coords) # number of patches

rng = np.random.default_rng(42) # set rng machine
# sigmas = (0, 1, 4, 8, 16) # noise levels
sigmas = (0, )

S = len(sigmas) # number of noise levels

##### SCRIPT DIRECTORIES
FIG_DIR = Path('figs') # figure directory

LOC_DIR = None