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

    # parsing arguments
    config.args = config.argparser.parse_args()

    # enforcing arguments
    assert config.args.dim == 2 or config.args.dim == 3, 'Must use 2D or 3D formation! Fix script arguments to -d 2 or -d 3.'
    assert config.args.rigid == 'r' or config.args.rigid == 'n', 'Invalid rigidity argument! Fix script arguments to -r \'r\' or -r \'n\'.'

##### MAIN SCRIPT (runs the simulation)
if __name__ == '__main__':
    ScriptInit() # initialize the script

    # asserting simulation values
    if config.args.dim == 2: # use all 2D values
        if config.args.rigid == 'r': comms = config.comms_2d_r # use rigid communication
        else: comms = config.comms_2d_n # use nonrigid communication
        positions = config.positions_2d
        initial_poses = config.initial_poses_2d
        position_idx = config.position_control_indices_2d
    else: # use all 3D values
        if config.args.rigid == 'r': comms = config.comms_3d_r # use rigid communication
        else: comms = config.comms_3d_n # use nonrigid communication
        positions = config.positions_3d
        initial_poses = config.initial_poses_3d
        position_idx = config.position_control_indices_3d

    # finding communication graph properties
    R, rank = GraphRigidity(comms=comms, positions=positions) # graph rigidity and rank

    # simulate the system
    SimRun(comms=comms, positions=positions, initial_poses=initial_poses, position_idx=position_idx)

    # exporting data
    np.save(str(config.DAT_DIR / 't_log.npy'), config.t_log) # time data
    np.save(str(config.DAT_DIR / f'poses_{config.args.dim}d_{config.args.rigid}_log.npy'), config.poses_log) # pose data

    # printing information
    print(f'\n=====PRINTING INFORMATION=====')
    print(f'\nRigidity shape = {np.shape(R)}, nodes (N) = {len(comms)}')
    print(f'Rigidity rank = {rank}, 2N-3 = {2 * len(comms) - 3}, 3N-6 = {3 * len(comms) - 6}')
    print()
    