##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS

##### TRUE COST MEASUREMENT FUNCTION (calculates true cost for robot i in round trip to patch j)
def MeasureCostTrue(patch_coords: tuple, depot_coords: tuple, robot_idx: int, patch_idx: int) -> float:
    # calculating cost
    return 0.2 + 2 * np.linalg.norm(depot_coords[robot_idx] - patch_coords[patch_idx])

##### RESOURCE COLLECTED MEASUREMENT FUNCTION (returns how many resources were collected from patch j)
def MeasureResources(robot_nums: np.ndarray, demands: np.ndarray, patch_idx: int) -> float:
    # return resources collected
    return np.min(np.array([robot_nums[patch_idx], demands[patch_idx]]))