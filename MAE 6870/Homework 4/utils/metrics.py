##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS
from utils.measure import MeasureCostTrue

##### FRACTION DEMAND FUNCTION (calculates fraction of the demand that is met for given resources)
def MetricFraction(collected_resources: np.ndarray, demands: tuple) -> float:
    # find number of trials and patches
    K, _ = np.shape(collected_resources) # K = number of sample trials, n = number of patches

    # calculate fraction and return
    num = np.sum(np.sum(collected_resources, axis=1))
    dem = K * np.sum(np.array(demands))

    return num / dem

##### EFFORT PER COLLECTED UNIT FUNCTION (calculates the effort from robots per collected resource)
def MetricEffort(collected_resources: np.ndarray, assignments: np.ndarray, patch_coords: np.ndarray, depot_coords: np.ndarray) -> float:
    # find number of trials, patches, and robots
    K, N = np.shape(assignments)

    # calculate fraction
    num = 0
    for k in range(K): # for each trial
        for robot_idx in range(N): # for each robot
            if ~np.isnan(assignments[k, robot_idx]): num += MeasureCostTrue(patch_coords=patch_coords, depot_coords=depot_coords, robot_idx=robot_idx, patch_idx=int(assignments[k, robot_idx])) # find true cost and sum

    dem = np.sum(np.sum(collected_resources, axis=1))

    return num / dem

##### ROBOT ACTIVE INTERVAL FUNCTION (calculates number of active intervals for robot i)
def MetricActiveIntervals(assignments: np.ndarray, robot_idx: int) -> float:
    # calculate number of active intervals
    return np.sum(~np.isnan(assignments[:, robot_idx]) * 1.0)

##### AVERAGE ROBOT ACTIVE INTERVAL FUNCTION (calculates average active intervals for all robots)
def MetricAverageIntervals(assignments: np.ndarray) -> float:
    # find number of robots
    _, N = np.shape(assignments)

    # calculate average and return
    W_avg = 0
    for robot_idx in range(N): # for each robot
        W_avg += MetricActiveIntervals(assignments=assignments, robot_idx=robot_idx) # find active intervals for that robot

    return W_avg / N

##### WORKLOAD IMBALANCE FUNCTION (calculates workload imbalance of group)
def MetricImbalance(assignments: np.ndarray) -> float:
    # find number of robots
    _, N = np.shape(assignments)

    # find average imbalance
    W_avg = MetricAverageIntervals(assignments=assignments)

    # calculate work imbalance and return
    B = 0
    for robot_idx in range(N): # for each robot
        B += (MetricActiveIntervals(assignments=assignments, robot_idx=robot_idx) - W_avg) ** 2

    return np.sqrt(B / N) / W_avg