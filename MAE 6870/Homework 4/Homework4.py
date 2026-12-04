##### IMPORTS
import numpy as np
from pathlib import Path

##### SELF-DEFINED IMPORTS
import config
from utils.allocate import AllocateMarket

##### MAIN SCRIPT FUNCTION
if __name__ == '__main__':
    # resolving directories
    config.LOC_DIR = Path(__file__).resolve().parent # resolve current directory

    config.FIG_DIR = config.LOC_DIR / config.FIG_DIR # update figure directory
    config.FIG_DIR.mkdir(parents=True, exist_ok=True) # create directory if it doesn't exist

    # initializing the simulation
    depot_coords = config.rng.uniform(low=0.0, high=1.0, size=(config.N, 2)) # depot coordinates for all simulations (2D)

    F_market = np.zeros((config.S, config.T)) # initial F value for each trial and noise
    F_thresh = np.zeros((config.S, config.T))
    E_market = np.zeros((config.S, config.T)) # initial E value for each trial and noise
    E_thresh = np.zeros((config.S, config.T))
    B_market = np.zeros((config.S, config.T)) # initial B value for each trial and noise
    B_thresh = np.zeros((config.S, config.T))

    # running the simulation
    for sigma in config.sigmas: # for each noise level trial
        for _ in range(config.T): # for each trial
            # z = config.rng.normal(loc=0.0, scale=1.0, size=(config.N, config.M)) # find zij for all robots for trial
            z = np.zeros((config.N, config.M)) # start with all zij = 0

            # add market and stuff here, get assignments and collected, calculate metrics, add to stored arrays

            # add threshold stuff here (TO DO)



