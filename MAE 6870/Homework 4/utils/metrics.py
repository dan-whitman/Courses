##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS

##### FRACTION DEMAND FUNCTION (calculates fraction of the demand that is met for given resources)
def MetricFraction(collected_resources: np.ndarray, demands: tuple) -> float:
    # find number of trials and patches
    K, n = np.shape(collected_resources) # K = number of sample trials, n = number of patches

    # calculate fraction
    num = np.sum(np.sum(collected_resources, axis=1))
    dem = K * np.sum(np.array(demands))

    return num / dem

##### EFFORT PER COLLECTED UNIT FUNCTION (calculates the effort from robots per collected resource)
# def MetricEffort(collected_resources: np.ndarray, ) -> float:
