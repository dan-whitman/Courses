##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
import inputs.config as config
from utils.graph import GraphWeight
from utils.control import ControlSITotal

##### SIMULATION DESIRED POSITION FUNCTIONS (returns desired positions for given time step)
def SimPositions(positions: np.ndarray, position_idx: tuple, step: int) -> np.ndarray:
    # print(f'\n=====FINDING DESIRED POSITIONS=====')

    # find desired positions
    desired_positions = [] # initially empty
    for idx in position_idx: # for each position control index
        if idx == 0: # if the base agent
            pos = np.copy(positions[idx, :]) # use desired position
        else: # if other agent (top)
            pos = np.copy(positions[idx, :])
            pos[-1] -= config.flex_range / 2 * (1 - np.cos(2 * np.pi / config.flex_period * step * config.sim_time_step))
        desired_positions.append(pos)

    # return final desired position array
    return np.array(desired_positions)

##### SIMULATION RUN FUNCTION (runs the simulation for given communication network, desired positions, and initial poses)
def SimRun(comms: tuple, positions: np.ndarray, initial_poses: np.ndarray, position_idx: tuple) -> None:
    print(f'\n=====RUNNING SIMULATION=====')

    # calculating simulation properties
    W = GraphWeight(comms=comms, positions=positions) # graph weight matrix

    # initial parameters and data logs
    t = 0 # initial time
    poses = initial_poses # initial poses

    config.t_log.append(t)
    config.poses_log.append(np.copy(poses))

    # running sim
    for step in range(config.sim_iterations): # for each simulation step
        # calculate new desired positions
        desired_positions = SimPositions(positions=positions, position_idx=position_idx, step=step)

        # determine control input for current step
        velocities = ControlSITotal(poses=poses, position_idx=position_idx, positions=desired_positions, W=W)

        # update parameters
        t += config.sim_time_step
        poses += velocities * config.sim_time_step

        # update logged data
        config.t_log.append(t)
        config.poses_log.append(np.copy(poses))

    # reshape all logged data and convert to arrays
    config.t_log = np.array(config.t_log) # (steps,) array
    config.poses_log = np.stack(config.poses_log, axis=2) # (N,dims,steps) array