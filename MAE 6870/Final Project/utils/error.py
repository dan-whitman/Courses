##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS

##### ERROR DISTANCE CONSTRAINT FUNCTION (calculates distance error for formation from desired weights)
def ErrorDistanceConstraint(poses: np.ndarray, W: np.ndarray) -> float:
    # print(f'\n=====CALCULATING ERROR DISTANCE CONSTRAINT=====')

    # finding number of graph nodes and edges
    N, _ = np.shape(W)
    E = int(np.sum((W != 0) * 1) / 2)

    # calculating the error
    error = 0 # initially 0
    for robot_idx in range(N): # for each robot
        for neighbor_idx in range(robot_idx + 1, N): # for each neighbor
            if W[robot_idx,neighbor_idx] != 0: # if there is an edge
                distance = np.linalg.norm(poses[robot_idx,:] - poses[neighbor_idx,:]) # find distance between robots

                error += (distance - W[robot_idx,neighbor_idx]) ** 2 # add error to sum

    # return final error
    return np.sqrt(error / E)