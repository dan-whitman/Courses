##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
import inputs.config as config
from utils.graph import GraphWeight
from utils.control import ControlSITotal

##### SIMULATION DESIRED POSITION FUNCTIONS (returns desired positions for given time step)
def SimPositions(positions: np.ndarray, rotate_idx: tuple, hold_idx: tuple, step: int) -> list[int, np.ndarray]:
    # print(f'\n=====FINDING DESIRED POSITIONS=====')

    # input validation
    assert set(rotate_idx).isdisjoint(hold_idx), 'Overlapping position control indices! Check config tuples.'

    # initialize positions array
    desired_positions = [] # initially empty

    # parse through indices indices
    for idx in rotate_idx + hold_idx: # for each position rotation index
        pos = np.copy(positions[idx,:])
        if idx in rotate_idx and config.args.move == 1: # if rotating agent
            ang = config.flex_angle / 2 * (1 - np.cos(2 * np.pi / config.flex_period * step * config.sim_time_step))
            pos[:2] = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]]) @ pos[:2] # rotate the banana about z axis hinge
        
        if idx in hold_idx: # if holding agent
            pass

        desired_positions.append([idx, pos])

    # return final array
    return desired_positions

##### SIMULATION RUN FUNCTION (runs the simulation for given communication network, desired positions, and initial poses, returns logs)
def SimRun(comms: tuple, positions: np.ndarray, initial_poses: np.ndarray, rotate_idx: tuple, hold_idx: tuple) -> tuple[np.ndarray, np.ndarray]:
    print(f'\n=====RUNNING SIMULATION=====')

    # calculating simulation properties
    W = GraphWeight(comms=comms, positions=positions) # graph weight matrix

    # initial parameters and data logs
    t = 0 # initial time
    poses = np.copy(initial_poses) # initial poses

    t_log = [t]
    poses_log = [np.copy(poses)]

    # running sim
    for step in range(config.sim_iterations): # for each simulation step
        # calculate new desired positions
        desired_positions = SimPositions(positions=positions, rotate_idx=rotate_idx, hold_idx=hold_idx, step=step)

        # determine control input for current step
        velocities = ControlSITotal(poses=poses, rotate_idx=rotate_idx, hold_idx=hold_idx, desired_positions=desired_positions, W=W)

        # update parameters
        t += config.sim_time_step
        poses += velocities * config.sim_time_step

        # update logged data
        t_log.append(t)
        poses_log.append(np.copy(poses))

    # reshape all logged data and convert to arrays
    t_log = np.array(t_log) # (steps,) array
    poses_log = np.stack(poses_log, axis=2) # (N,dims,steps) array

    # return data
    return t_log, poses_log