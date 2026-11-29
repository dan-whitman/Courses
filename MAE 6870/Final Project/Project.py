##### IMPORTS
from pathlib import Path
import numpy as np

##### SELF-DEFINED IMPORTS
import inputs.config as config
from utils.graph import GraphRigidity
from utils.simulate import SimRun

##### SCRIPT INITIALIZATION FUNCTION (initializes directories and parses args)
def ScriptInit() -> None:
    print(f'\n=====INITIALIZING SCRIPT=====')

    # making directories
    config.LOC_DIR = Path(__file__).resolve().parent # resolve current directory

    # updating config paths (NEED TO UPDATE EVERY TIME MAKE NEW DIRECTORY)
    config.INP_DIR = config.LOC_DIR / config.INP_DIR # inputs directory
    config.UTI_DIR = config.LOC_DIR / config.UTI_DIR # utils directory
    config.VID_DIR = config.LOC_DIR / config.VID_DIR # video directory
    config.FIG_DIR = config.LOC_DIR / config.FIG_DIR # figure directory
    config.DAT_DIR = config.LOC_DIR / config.DAT_DIR # data directory

    config.ALL_DIR = ( # combined directory list (NEED TO UPDATE EVERY TIME MAKE NEW DIRECTORY)
        config.INP_DIR,
        config.UTI_DIR,
        config.VID_DIR,
        config.FIG_DIR,
        config.DAT_DIR,
    )

    # making directories
    for DIR in config.ALL_DIR: # for each directory
        DIR.mkdir(parents=True, exist_ok=True) # create if doesn't exist

##### MAIN SCRIPT (runs the simulation)
if __name__ == '__main__':
    ScriptInit() # initialize the script

    # finding communication graph properties
    R, rank = GraphRigidity(comms=config.comms, positions=config.positions) # graph rigidity and rank

    # simulate the system
    SimRun(comms=config.comms, positions=config.positions, initial_poses=config.initial_poses)

    # exporting data
    np.save(str(config.DAT_DIR / config.t_log_name), config.t_log) # time data
    np.save(str(config.DAT_DIR / config.poses_log_name), config.poses_log) # pose data

    # printing information
    print(f'\n=====PRINTING INFORMATION=====')
    print(f'\nRigidity shape = {np.shape(R)}, nodes (N) = {len(config.comms)}')
    print(f'Rigidity rank = {rank}, 2N-3 = {2 * len(config.comms) - 3}, 3N-6 = {3 * len(config.comms) - 6}')
    print()
    