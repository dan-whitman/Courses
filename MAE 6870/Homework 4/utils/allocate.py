##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
from utils.measure import MeasureCostEstimate, MeasureResources

##### MARKET-BASED ALLOCATION FUNCTION (runs the market-based allocation algorithm)
def AllocateMarket(patch_coords: tuple, depot_coords: tuple, initial_demands: np.ndarray, K: int, zij: float, sigma: float) -> tuple[np.ndarray, np.ndarray]:
    # find number of robots and patches
    N, _ = np.shape(np.array(depot_coords))
    M, _ = np.shape(np.array(patch_coords))

    # create initial robot assignments and collected resources (np.nan is idle)
    assignments = np.full((K, N), np.nan) # start with all idle
    collected_resources = np.zeros((K, M)) # start with no resources collected

    # run market-based allocation
    for k in range(K): # for each sequential step
        D = np.sum(np.array(initial_demands)) # total number of assignment slots
        demands = np.array(initial_demands) # remaining demand slots

        for _ in range(D): # for each demand slot (each bidding round)
            costs = np.full((N, M), np.inf) # initial costs for tasks for all robots
            robot_indices = np.flatnonzero(~np.isnan(assignments[k, :])) # find all unassigned robots for this round

            for robot_idx in robot_indices: # for each robot
                for patch_idx in range(M): # for each patch
                    costs[robot_idx, patch_idx] = MeasureCostEstimate(patch_coords=patch_coords, depot_coords=depot_coords, robot_idx=robot_idx, patch_idx=patch_idx, zij=zij, sigma=sigma) # measure cost for task

            min_robot_indices = np.argmin(costs, axis=0) # find minumum cost robot for each patch (column)
            min_costs = costs[min_robot_indices, np.arange(0, M)] # extract minimum costs as vector

            for min_patch_idx, min_robot_idx in enumerate(min_robot_indices): # for each found index
                if demands[min_patch_idx] == 0 or costs[min_patch_idx] != np.min(min_costs): # if the demand is already full or cost is not the minimum
                    min_costs[min_patch_idx] == np.inf # ignore costs
                elif demands[min_patch_idx] > 0 and costs[min_patch_idx] == np.min(min_costs): # if there is demand and it is the min cost
                    demands[min_patch_idx] -= 1 # subtract one from demand
                    assignments[k, min_robot_idx] = min_patch_idx # assign patch to robot
                    break # exit loop

        collected_resources[k, :] = MeasureResources(assignments=assignments, demands=initial_demands, k=k) # calculate collected resources at step

    # return final sequence allocation
    return assignments, collected_resources