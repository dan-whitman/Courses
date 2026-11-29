##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
import inputs.config as config
from utils.graph import GraphWeight
from utils.control import ControlSIVelocity, ControlSIPosition

##### SIMULATION RUN FUNCTION (runs the simulation for given communication network, desired positions, and initial poses)
def SimRun(comms: tuple, positions: np.ndarray, initial_poses: np.ndarray) -> None:
    print(f'\n=====RUNNING SIMULATION=====')

    # calculating simulation properties
    W = GraphWeight(comms=comms, positions=positions) # graph weight matrix

    # initial parameters and data logs
    t = 0 # initial time
    poses = initial_poses # initial poses

    config.t_log.append(t)
    config.poses_log.append(np.copy(poses))

    # running sim
    for _ in range(config.sim_iterations): # for each simulation step
        # determine control input for current step
        velocities = ControlSIVelocity(poses=poses, W=W) # initial distance-based formation control velocities

        velocities[0,:] = ControlSIPosition(idx=0, poses=poses, position=config.positions[0,:]) # position tracking for robot 0 (overwrites)

        # update parameters
        t += config.sim_time_step
        poses += velocities * config.sim_time_step

        # update logged data
        config.t_log.append(t)
        config.poses_log.append(np.copy(poses))

    # reshape all logged data and convert to arrays
    config.t_log = np.array(config.t_log) # (steps,) array
    config.poses_log = np.stack(config.poses_log, axis=2) # (N,dims,steps) array