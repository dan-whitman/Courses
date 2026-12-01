##### IMPORTS
from pathlib import Path
import numpy as np

##### SELF-DEFINED IMPORTS
import inputs.config as config
from utils.graph import GraphRigidity, GraphAugRigidity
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
    assert config.args.move == 1 or config.args.move == 0, 'Must move or not move! Fix script arguments to -m 1 or -m 0.'
    assert np.sum(config.control_gains) == 1.0, 'Control gains invalid! Ensure they sum to 1.0.'

##### MAIN SCRIPT (runs the simulation)
if __name__ == '__main__':
    ScriptInit() # initialize the script

    # asserting simulation values
    if config.args.dim == 2: # use all 2D values
        comms_r = config.comms_2d_r # globally rigid communication
        comms_n = config.comms_2d_n # minimally communication
        positions = config.positions_2d
        initial_poses_r = config.initial_poses_2d
        initial_poses_n = config.initial_poses_2d
        rotate_idx = config.position_rotate_indices_2d
        hold_idx = config.position_hold_indices_2d
        augments = config.z_additions_2d
    else: # use all 3D values
        positions = config.positions_3d
        if config.args.move == 0: 
            comms_r = config.comms_3d_r # rigid communication
            comms_n = config.comms_3d_r # rigid communication
            initial_poses_r = config.initial_poses_3d_a # ambiguous
            initial_poses_n = config.initial_poses_3d_c # congruent
        else: 
            comms_r = config.comms_3d_r # rigid communication
            comms_n = config.comms_3d_n # nonrigid communication
            initial_poses_r = config.initial_poses_3d_c # congruent
            initial_poses_n = config.initial_poses_3d_c # congruent
        rotate_idx = config.position_rotate_indices_3d
        hold_idx = config.position_hold_indices_3d
        augments = config.z_additions_3d

    # finding communication graph properties
    R_r, rank_r = GraphRigidity(comms=comms_r, positions=positions) # graph rigidity and rank
    R_n, rank_n = GraphRigidity(comms=comms_n, positions=positions) # graph rigidity and rank
    Ra_r, ranka_r = GraphAugRigidity(comms=comms_r, positions=positions, augments=augments) # augmented rigidity and rank
    Ra_n, ranka_n = GraphAugRigidity(comms=comms_n, positions=positions, augments=augments) # augmented rigidity and rank

    # simulate the system
    t_log_r, poses_log_r = SimRun(comms=comms_r, positions=positions, initial_poses=initial_poses_r, rotate_idx=rotate_idx, hold_idx=hold_idx)
    t_log_n, poses_log_n = SimRun(comms=comms_n, positions=positions, initial_poses=initial_poses_n, rotate_idx=rotate_idx, hold_idx=hold_idx)

    # exporting data
    np.save(str(config.DAT_DIR / 't_log.npy'), t_log_r) # time data
    # np.save(str(config.DAT_DIR / 't_log.npy'), t_log_n) # time data
    np.save(str(config.DAT_DIR / f'poses_{config.args.dim}d_m{config.args.move}_r_log.npy'), poses_log_r) # pose data
    np.save(str(config.DAT_DIR / f'poses_{config.args.dim}d_m{config.args.move}_n_log.npy'), poses_log_n) # pose data

    # printing information
    print(f'\n=====PRINTING INFORMATION=====')

    print(f'Problem dimension (d) = {config.args.dim}')
    print(f'Nodes (N) = {len(comms_r)}')
    print(f'2N-3 = {2 * len(comms_r) - 3}, 3N-6 = {3 * len(comms_r) - 6}, 4N-10 = {4 * len(comms_r) - 10}')

    if config.args.dim == 3 and config.args.move == 1: print('\n=====Rigid formation:')
    elif config.args.dim == 3 and config.args.move == 0: print(f'\n=====Minimally rigid formation:')
    else: print(f'\n=====Globally rigid formation:')
    print(f'Rigidity shape = {np.shape(R_r)}, rank = {rank_r}')
    print(f'Augmented rigidity shape = {np.shape(Ra_r)}, rank = {ranka_r}')

    if config.args.dim == 3 and config.args.move == 1: print('\n=====Nonrigid formation:')
    elif config.args.dim == 3 and config.args.move == 0: print(f'\n=====Minimally rigid formation:')
    else: print(f'\n=====Minimally rigid formation:')
    print(f'Rigidity shape = {np.shape(R_n)}, rank = {rank_n}')
    print(f'Augmented rigidity shape = {np.shape(Ra_n)}, rank = {ranka_n}')

    print()
    