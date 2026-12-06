##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
import config
from utils.measure import MeasureCostEstimate, MeasureResources, MeasureNumbers, MeasureSelect

##### MARKET-BASED ALLOCATION FUNCTION (runs the market-based allocation algorithm)
def AllocateMarket(patch_coords: np.ndarray, depot_coords: np.ndarray, initial_demands: tuple, K: int, z: np.ndarray, sigma: float) -> tuple[np.ndarray, np.ndarray]:
    # find number of robots and patches
    N, _ = np.shape(depot_coords)
    M, _ = np.shape(patch_coords)

    # create initial robot assignments and collected resources (np.nan is idle)
    assignments = np.full((K, N), np.nan) # start with all idle
    collected_resources = np.zeros((K, M)) # start with no resources collected

    # create robot cost for each patch
    costs = np.zeros((N, M))
    for robot_idx in range(N): # for each robot
        for patch_idx in range(M): # for each patch
            costs[robot_idx, patch_idx] = MeasureCostEstimate(patch_coords=patch_coords, depot_coords=depot_coords, robot_idx=robot_idx, patch_idx=patch_idx, zij=z[robot_idx, patch_idx], sigma=sigma) # measure cost for task

    # run market-based allocation
    for k in range(K): # for each sequential step
        D = np.sum(np.array(initial_demands)) # total number of assignment slots
        demands = np.array(initial_demands) # remaining demand slots
        step_costs = np.copy(costs) # start with initial costs matrix

        for _ in range(D): # for each demand slot (each bidding round)
            min_robot_indices = np.argmin(step_costs, axis=0) # find minumum cost robot for each patch (column)
            min_costs = step_costs[min_robot_indices, np.arange(0, M)] # extract minimum costs as vector

            for min_patch_idx, _ in enumerate(min_robot_indices): # remove patches with 0 demands from bidding
                if demands[min_patch_idx] == 0: min_costs[min_patch_idx] = np.inf # ignore costs

            min_patch_idx = np.argmin(min_costs) # find patch with minimum cost
            min_robot_idx = min_robot_indices[min_patch_idx] # find robot for that patch

            demands[min_patch_idx] -= 1 # subtract from demand
            assignments[k, min_robot_idx] = min_patch_idx # assign patch to robot
            step_costs[min_robot_idx, :] = np.inf # remove robot's costs from matrix

        collected_resources[k, :] = MeasureResources(assignments=assignments, demands=initial_demands, k=k) # calculate collected resources at step

    # return final sequence allocation
    return assignments, collected_resources

##### THRESHOLD-BASED TASK ALLOCATION FUNCTION (runs the threshold-based allocation algorithm)
def AllocateThreshold(patch_coords: np.ndarray, depot_coords: np.ndarray, initial_demands: tuple, K: int, z: np.ndarray, sigma: float) -> tuple[np.ndarray, np.ndarray]:
    # find number of robots and patches
    N, _ = np.shape(depot_coords)
    M, _ = np.shape(patch_coords)

    # create initial robot assignments and collected resources (np.nan is idle)
    assignments = np.full((K, N), np.nan) # start with all idle
    collected_resources = np.zeros((K, M)) # start with no resources collected

    # create robot threshold for each patch
    thresholds = np.zeros((N, M))
    for robot_idx in range(N): # for each robot
        for patch_idx in range(M): # for each patch
            thresholds[robot_idx, patch_idx] = 0.5 * MeasureCostEstimate(patch_coords=patch_coords, depot_coords=depot_coords, robot_idx=robot_idx, patch_idx=patch_idx, zij=z[robot_idx, patch_idx], sigma=sigma) # measure threshold for task

    # run threshold-based allocation
    for k in range(K): # for each sequential step
        if k != 0: assignments[k, :] = np.copy(assignments[k - 1, :]) # start from last assignment

        robot_indices = config.rng.permutation(np.arange(N)) # generate random robot index ordering

        for robot_idx in robot_indices: # for each robot
            if config.rng.uniform(low=0.0, high=1.0) <= 0.2: # if the robot reconsiders is current task
                assignments[k, robot_idx] = np.nan # remove from assignment

                demands = np.array(initial_demands) - MeasureNumbers(assignments=assignments, demands=initial_demands, k=k) # find unmet demand for each patch
                stimulus = np.max(np.vstack((demands, np.zeros(M))), axis=0) # find stimulus for each patch for robot
                weights = stimulus ** 2 / (stimulus ** 2 + thresholds[robot_idx, :] ** 2) # calculate weight for each patch

                probs = MeasureSelect(weights=weights, w0=0.05) # calculate probability for each task assignment
                tasks = np.append(np.arange(M), np.nan) # possible task assignments
                assignments[k, robot_idx] = config.rng.choice(tasks, p=probs) # select random task assignment

        collected_resources[k, :] = MeasureResources(assignments=assignments, demands=initial_demands, k=k) # calculate collected resources at step

    # return final sequence allocation
    return assignments, collected_resources