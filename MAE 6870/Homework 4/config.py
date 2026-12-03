##### IMPORTS
import numpy as np
from pathlib import Path

##### SELF-DEFINED IMPORTS

##### SIMULATION PARAMETERS
N = 200 # number of trials to run
K = 300 # number of service intervals per trial

demands = (6, 6, 4, 4) # task demand distribution

##### SCRIPT DIRECTORIES
FIG_DIR = Path('figs') # figure directory