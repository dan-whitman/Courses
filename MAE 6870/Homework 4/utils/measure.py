##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS

##### TRUE COST MEASUREMENT FUNCTION (calculates true cost for robot i in round trip to patch j)
def MeasureCostTrue(patch_coords: np.ndarray, depot_coords: np.ndarray, robot_idx: int, patch_idx: int) -> float:
    # calculating cost
    return 0.2 + 2 * np.linalg.norm(depot_coords[robot_idx, :] - patch_coords[patch_idx, :])

##### ESTIMATE COST MEASUREMENT FUNCTION (calculates estimated cost for robot i in round trip to patch j)
def MeasureCostEstimate(patch_coords: np.ndarray, depot_coords: np.ndarray, robot_idx: int, patch_idx: int, zij: float, sigma: float) -> float:
    # first find true cost
    cij = MeasureCostTrue(patch_coords=patch_coords, depot_coords=depot_coords, robot_idx=robot_idx, patch_idx=patch_idx)

    # adding noise and returning
    return np.max(np.array([0.05, cij + sigma * zij]))

##### ROBOT NUMBER MEASUREMENT FUNCTION (returns number of robots working on each patch during interval k)
def MeasureNumbers(assignments: np.ndarray, demands: tuple, k: int) -> np.ndarray:
    # find number of patches and initialize vector
    M = len(demands)
    robot_nums = np.zeros(M)

    # calculate number of robots at each patch and return 
    for patch_idx in range(M): # for each patch
        robot_nums[patch_idx] = np.count_nonzero(assignments[k, :] == patch_idx)

    return robot_nums # excluding final nan entry

##### RESOURCE COLLECTED MEASUREMENT FUNCTION (returns how many resources were collected from each patch)
def MeasureResources(assignments: np.ndarray, demands: tuple, k: int) -> np.ndarray:
    # find number of robots at each patch
    robot_nums = MeasureNumbers(assignments=assignments, demands=demands, k=k)

    # return resources collected
    return np.min(np.vstack((robot_nums, np.array(demands))), axis=0)

##### TASK SELECTION FUNCTION (returns probabilities for each task assignment for robot)
def MeasureSelect(weights: np.ndarray, w0: float) -> np.ndarray:
    # calculate probability for each patch and idle and return
    dem = w0 + np.sum(weights) # normalization
    probs = weights / dem # patch weights

    return np.append(probs, w0 / dem)