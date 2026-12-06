##### IMPORTS
import numpy as np

##### SELF-DEFINED IMPORTS

##### AVERAGE AND DEVIATION FUNCTION FOR METRIC (calculates average metric value and standard deviation value)
def AnalysisStats(metric: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    # calculate desired results
    return np.mean(metric, axis=1), np.std(metric, axis=1)