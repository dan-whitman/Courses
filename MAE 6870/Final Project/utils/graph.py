##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS

##### GRAPH ADJACENCY FUNCTION (generates graph adjacency matrix for given communication list)
def GraphAdjacency(comms: tuple) -> np.ndarray:
    # print(f'\n=====CREATING ADJACENCY MATRIX=====')

    # initializing matrix
    N = len(comms) # number of robots
    A = np.zeros((N, N)) # zero array

    # construct adjacency
    for robot_idx, comm_list in enumerate(comms): # for every robot's communication list
        A[robot_idx, comm_list] = 1 # set all indices to 1 for each communication neighbor

    # return A
    return A

##### GRAPH WEIGHTS FUNCTION (generates graph distance weights for communication list and given positions)
def GraphWeight(comms: tuple, positions: np.ndarray) -> np.ndarray:
    print(f'\n=====CREATING WEIGHT MATRIX=====')

    # input validation
    assert len(comms) == np.shape(positions)[0], 'Communication list and positions do not have the same length!'

    # initializing matrix
    N, _ = np.shape(positions) # number of robots
    W = np.zeros((N, N)) # zero array

    # creating adjacency matrix
    A = GraphAdjacency(comms=comms)

    # create weight matrix
    for robot_idx in range(N): # for each robot
        for neighbor_idx in range(robot_idx + 1, N): # for each other robot beyond it
            if A[robot_idx,neighbor_idx] != 0: # if there is an edge
                distance = np.linalg.norm(positions[robot_idx,:] - positions[neighbor_idx,:]) # find distance between positions

                # update weight matrix elements (symmetrical)
                W[robot_idx,neighbor_idx] = distance
                W[neighbor_idx,robot_idx] = distance

    # return W
    return W

##### GRAPH RIGIDITY FUNCTION (inputs communication list and desired positions and returns rigidity matrix and rank)
def GraphRigidity(comms: tuple, positions: np.ndarray) -> tuple[np.ndarray, float]:
    print(f'\n=====CREATING RIGIDITY MATRIX=====')

    # input validation
    assert len(comms) == np.shape(positions)[0], 'Communication list and positions do not have the same length!'

    # finding number of robots and dimension of problem
    N, dim = np.shape(positions)

    # create adjacency matrix and find number of edges
    A = GraphAdjacency(comms=comms) # gives 1 where there is an edge between nodes
    # E = int(np.sum(A) / 2) # sum all 1s and divide by 2 for double counting

    # create rigidity matrix
    R = [] # empty array
    for robot_idx in range(N): # for each robot
        for neighbor_idx in range(robot_idx + 1, N): # for each other robot beyond it
            if A[robot_idx,neighbor_idx] != 0: # if there is an edge
                R_row = np.zeros(dim * N) # create row of all 0s

                diff = positions[robot_idx,:] - positions[neighbor_idx,:] # find distance between positions

                # update row elements
                R_row[dim * robot_idx:dim * robot_idx + dim] = diff
                R_row[dim * neighbor_idx:dim * neighbor_idx + dim] = -diff

                R.append(R_row) # append to final rigidity matrix

    R = np.array(R) # transform into an array
    rank = np.linalg.matrix_rank(R) # find rank

    # return results
    return R, rank

##### AUGMENTED RIGIDTY GRAPH FUNCTION (inputs communication list and desired augmented positions and returns rigidty matrix)
def GraphAugRigidity(comms: tuple, positions: np.ndarray, augments: np.ndarray) -> tuple[np.ndarray, float]:
    print(f'\n=====CREATING AUGMENTED RIGIDITY MATRIX=====')

    # augmenting the positions with higher dimensional offsets
    aug_positions = np.column_stack((positions, augments)) # add higher dimension to positions

    # computing augmented rigidity
    return GraphRigidity(comms=comms, positions=aug_positions)