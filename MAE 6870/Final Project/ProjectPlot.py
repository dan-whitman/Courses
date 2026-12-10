##### IMPORTS
import numpy as np
import matplotlib.pyplot as plt

##### SELF-DEFINED IMPORTS
import inputs.config as config
from Project import ScriptInit
from utils.graph import GraphWeight
from utils.error import ErrorDistanceConstraint
from utils.visual import VisualTrajectory, VisualConstraintError, VisualFormation

##### MAIN SCRIPT (plots the simulation data)
if __name__ == '__main__':
    ScriptInit() # initialize the script with arguments

    if config.args.dim == 2: # use all 2D values
        comms_r = config.comms_2d_r # globally rigid communication
        comms_n = config.comms_2d_n # minimally communication
        positions = config.positions_2d
        mid_step = 50
    else: # use all 3D values
        positions = config.positions_3d
        if config.args.move == 0: 
            comms_r = config.comms_3d_r # rigid communication
            comms_n = config.comms_3d_r # rigid communication
        else: 
            comms_r = config.comms_3d_r # rigid communication
            comms_n = config.comms_3d_n # nonrigid communication
        mid_step = 1500


    # loading data
    t = np.load(str(config.DAT_DIR / 't_log.npy')) # stored time data
    poses_r = np.load(str(config.DAT_DIR / f'poses_{config.args.dim}d_m{config.args.move}_r_log.npy')) # stored pose data
    poses_n = np.load(str(config.DAT_DIR / f'poses_{config.args.dim}d_m{config.args.move}_n_log.npy')) # stored pose data

    # finding simulation parameters
    W_r = GraphWeight(comms=comms_r, positions=positions)
    W_n = GraphWeight(comms=comms_n, positions=positions)

    # calculating errors and metrics
    distance_constraint_error_r = np.array([]) # empty array
    distance_constraint_error_n = np.array([]) # empty array

    N, _, steps = np.shape(poses_r) # finding number of robots and simulation steps
    for step in range(steps): # for each simulation step
        distance_constraint_error_r = np.append(distance_constraint_error_r, ErrorDistanceConstraint(poses=poses_r[:,:,step], W=W_r)) # find distance constraint error
        distance_constraint_error_n = np.append(distance_constraint_error_n, ErrorDistanceConstraint(poses=poses_n[:,:,step], W=W_n)) # find distance constraint error

    # creating error plots
    fig_constraint_error = VisualConstraintError(time=t, errors=[distance_constraint_error_r, distance_constraint_error_n], rigid_arg='', idx=0)

    # creating metric plots

    # creating trajectory plots
    fig_xy_traj_r = VisualTrajectory(poses=poses_r, plane='xy', rigid_arg='r', idx=0)
    fig_xy_traj_n = VisualTrajectory(poses=poses_n, plane='xy', rigid_arg='n', idx=1)

    # creating formation plots
    fig_formation_start_r = VisualFormation(poses=poses_r, step=0, Ws=[W_r, W_n], rigid_arg='r', idx=0)
    fig_formation_mid_r = VisualFormation(poses=poses_r, step=mid_step, Ws=[W_r, W_n], rigid_arg='r', idx=0)
    fig_formation_end_r = VisualFormation(poses=poses_r, step=-1, Ws=[W_r, W_n], rigid_arg='r', idx=0)
    fig_formation_start_n = VisualFormation(poses=poses_n, step=0, Ws=[W_r, W_n], rigid_arg='n', idx=1)
    fig_formation_mid_n = VisualFormation(poses=poses_n, step=mid_step, Ws=[W_r, W_n], rigid_arg='n', idx=1)
    fig_formation_end_n = VisualFormation(poses=poses_n, step=-1, Ws=[W_r, W_n], rigid_arg='n', idx=1)
    fig_formation_des = VisualFormation(poses=positions, step=0, Ws=[W_r, W_n], rigid_arg='', idx=2)

    # saving figures
    fig_constraint_error.savefig(str(config.FIG_DIR / f'constraint_error_{config.args.dim}d_m{config.args.move}'), dpi=300, bbox_inches='tight')

    fig_xy_traj_r.savefig(str(config.FIG_DIR / f'xy_trajectory_{config.args.dim}d_m{config.args.move}_r'), dpi=300, bbox_inches='tight')
    fig_xy_traj_n.savefig(str(config.FIG_DIR / f'xy_trajectory_{config.args.dim}d_m{config.args.move}_n'), dpi=300, bbox_inches='tight')

    fig_formation_start_r.savefig(str(config.FIG_DIR / f'formation_start_{config.args.dim}d_m{config.args.move}_r'), dpi=300, bbox_inches='tight')
    fig_formation_mid_r.savefig(str(config.FIG_DIR / f'formation_mid_{config.args.dim}d_m{config.args.move}_r'), dpi=300, bbox_inches='tight')
    fig_formation_end_r.savefig(str(config.FIG_DIR / f'formation_end_{config.args.dim}d_m{config.args.move}_r'), dpi=300, bbox_inches='tight')
    fig_formation_start_n.savefig(str(config.FIG_DIR / f'formation_start_{config.args.dim}d_m{config.args.move}_n'), dpi=300, bbox_inches='tight')
    fig_formation_mid_n.savefig(str(config.FIG_DIR / f'formation_mid_{config.args.dim}d_m{config.args.move}_n'), dpi=300, bbox_inches='tight')
    fig_formation_end_n.savefig(str(config.FIG_DIR / f'formation_end_{config.args.dim}d_m{config.args.move}_n'), dpi=300, bbox_inches='tight')
    fig_formation_des.savefig(str(config.FIG_DIR / f'formation_des_{config.args.dim}d'), dpi=300, bbox_inches='tight')

    # showing results
    plt.show(block=False)
    plt.pause(interval=1.0)
    input('HOLDING')
    plt.close('all')