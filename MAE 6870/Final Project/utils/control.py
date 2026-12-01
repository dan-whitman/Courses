##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
import inputs.config as config

##### SINGLE-INTEGRATOR VELOCITY SATURATION FUNCTION (saturates control inputs to threshold)
def ControlSISaturate(velocities: np.ndarray) -> np.ndarray:
    # print(f'\n=====SATURATING CONTROL VELOCITIES=====')

    # find robots that violate speed threshhold
    if velocities.ndim == 2: speeds = np.linalg.norm(velocities, axis=1) # speeds of each robot
    else: speeds = np.linalg.norm(velocities) # speed of singular robot
    saturate_idx = np.nonzero(np.array([(speeds > config.velocity_limit)]))[1] # index of all robots too fast

    # apply saturation
    if np.size(saturate_idx) > 0: # if there are saturation indices
        for idx in saturate_idx:
            if velocities.ndim == 2: velocities[idx,:] *= config.velocity_limit / speeds[idx] # reduce the speed so norm is within limit
            else: velocities[idx] *= config.velocity_limit / speeds

    # return new velocities
    return velocities

##### SINGLE-INTEGRATOR VELOCITY CONTROL FUNCTION (inputs current poses of all agents and weight matrix and returns velocity commands)
def ControlSIVelocity(poses: np.ndarray, W: np.ndarray) -> np.ndarray:
    # print(f'\n=====CALCULATING CONTROL VELOCITIES=====')

    # initializing velocities
    N, dims = np.shape(poses) # number of robots and problem dimensions
    velocities = np.zeros((N, dims)) # initially zero velocities

    # calculate control velocities
    for robot_idx in range(N): # for each robot
        for neighbor_idx in range(N): # for each other robot
            distance = np.linalg.norm(poses[robot_idx,:] - poses[neighbor_idx,:]) # find distance between robots

            velocities[robot_idx,:] += config.formation_gain * (W[robot_idx,neighbor_idx] != 0) * (distance ** 2 - W[robot_idx,neighbor_idx] ** 2) * (poses[neighbor_idx,:] - poses[robot_idx,:]) # update velocity command

    # return velocity control commands
    return velocities

##### SINGLE-INTEGRATOR POSITION TRACKING CONTROL FUNCTION (inputs desired agent index, poses, and desired position and return velocity command for it)
def ControlSIPosition(idx: int, poses: np.ndarray, position: np.ndarray) -> np.ndarray:
    # print(f'\n=====CALCULATING POSITION TRACKING CONTROL=====')

    # calculate control velocity
    velocity = -config.position_gain * (poses[idx,:] - position)

    # return velocity control commands
    return velocity

##### SINGLE-INTERATOR TOTAL VELOCITY CONTROL FUNCTION (returns final mixed velocity commands from poses and desired positions)
def ControlSITotal(poses: np.ndarray, rotate_idx: tuple, hold_idx: tuple, desired_positions: list, W: np.ndarray) -> np.ndarray:
    # print(f'\n=====CALCULATING TOTAL VELOCITY CONTROL=====')

    # initialize with formation control velocities
    velocities = ControlSIVelocity(poses=poses, W=W)

    # add position control velocities
    position_idx = [ele[0] for ele in desired_positions] # extract all indices
    for num, idx in enumerate(position_idx): # for each agent
        if idx in rotate_idx and config.args.move == 1:
            velocities[idx,:] = config.control_gains[0] * velocities[idx,:] + config.control_gains[1] * ControlSIPosition(idx=idx, poses=poses, position=desired_positions[num][1])
        
        if idx in hold_idx:
            velocities[idx,:] = config.control_gains[0] * velocities[idx,:] + config.control_gains[1] * ControlSIPosition(idx=idx, poses=poses, position=desired_positions[num][1])

    # apply velocity saturation (use config np.inf to remove)
    velocities = ControlSISaturate(velocities=velocities)

    # return final velocities
    return velocities