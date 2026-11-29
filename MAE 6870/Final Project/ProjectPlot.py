##### IMPORTS
import numpy as np
import matplotlib.pyplot as plt

##### SELF-DEFINED IMPORTS
import inputs.config as config
from Project import ScriptInit
from utils.graph import GraphWeight
from utils.error import ErrorDistanceConstraint
from utils.visual import VisualTrajectory, VisualConstraintError

##### MAIN SCRIPT (plots the simulation data)
if __name__ == '__main__':
    ScriptInit() # initialize the script with arguments

    # loading data
    t = np.load(str(config.DAT_DIR / config.t_log_name)) # stored time data
    poses = np.load(str(config.DAT_DIR / config.poses_log_name)) # stored pose data

    # finding simulation parameters
    W = GraphWeight(comms=config.comms, positions=config.positions) # distance constraint weight matrix

    # calculating errors and metrics
    distance_constraint_error = np.array([]) # empty array

    N, _, steps = np.shape(poses) # finding number of robots and simulation steps
    for step in range(steps): # for each simulation step
        distance_constraint_error = np.append(distance_constraint_error, ErrorDistanceConstraint(poses=poses[:,:,step], W=W)) # find distance constraint error

    # creating error plots
    fig_constraint_error = VisualConstraintError(time=t, error=distance_constraint_error, idx=0)

    # creating metric plots

    # creating trajectory plots
    fig_xy_traj = VisualTrajectory(poses=poses, plane='xy', idx=0)

    # saving figures
    fig_constraint_error.savefig(str(config.FIG_DIR / 'constraint-error'), dpi=300, bbox_inches='tight')

    fig_xy_traj.savefig(str(config.FIG_DIR / 'xy-trajectory'), dpi=300, bbox_inches='tight')

    # showing results
    plt.show()