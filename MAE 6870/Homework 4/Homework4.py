##### IMPORTS
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

##### SELF-DEFINED IMPORTS
import config
from utils.allocate import AllocateMarket, AllocateThreshold
from utils.metrics import MetricFraction, MetricEffort, MetricImbalance
from utils.analysis import AnalysisStats
from utils.visual import VisualBars, VisualNoise

##### MAIN SCRIPT FUNCTION
if __name__ == '__main__':
    # resolving directories
    config.LOC_DIR = Path(__file__).resolve().parent # resolve current directory

    config.FIG_DIR = config.LOC_DIR / config.FIG_DIR # update figure directory
    config.FIG_DIR.mkdir(parents=True, exist_ok=True) # create directory if it doesn't exist

    # initializing the simulation
    depot_coords = config.rng.uniform(low=0.0, high=1.0, size=(config.N, 2)) # depot coordinates for all simulations (2D)

    F_market = np.zeros((config.S, config.T)) # initial F value for each trial and noise
    F_thresh = np.zeros((config.S, config.T))
    E_market = np.zeros((config.S, config.T)) # initial E value for each trial and noise
    E_thresh = np.zeros((config.S, config.T))
    B_market = np.zeros((config.S, config.T)) # initial B value for each trial and noise
    B_thresh = np.zeros((config.S, config.T))

    # running the simulation
    for trial_idx in range(config.T): # for each trial
        print(f'\nTrial: {trial_idx + 1}') # show which trial simulation is on

        z = config.rng.normal(loc=0.0, scale=1.0, size=(config.N, config.M)) # find zij for all robots for trial

        for sigma_idx, sigma in enumerate(config.sigmas): # for each noise level in trial trial
            print(f'Sigma: {sigma}')

            # run the market simulation and calculate metrics
            assignments_market, collected_resources_market = AllocateMarket(
                patch_coords=config.patch_coords, depot_coords=depot_coords, initial_demands=config.initial_demands, K=config.K, z=z, sigma=sigma
            )

            F_market[sigma_idx, trial_idx] = MetricFraction(collected_resources=collected_resources_market[50:, :], demands=config.initial_demands)
            E_market[sigma_idx, trial_idx] = MetricEffort(collected_resources=collected_resources_market[50:, :], assignments=assignments_market[50:, :], patch_coords=config.patch_coords, depot_coords=depot_coords)
            B_market[sigma_idx, trial_idx] = MetricImbalance(assignments=assignments_market[50:, :])

            # add threshold stuff here
            assignments_thresh, collected_resources_thresh = AllocateThreshold(
                patch_coords=config.patch_coords, depot_coords=depot_coords, initial_demands=config.initial_demands, K=config.K, z=z, sigma=sigma
            )

            F_thresh[sigma_idx, trial_idx] = MetricFraction(collected_resources=collected_resources_thresh[50:, :], demands=config.initial_demands)
            E_thresh[sigma_idx, trial_idx] = MetricEffort(collected_resources=collected_resources_thresh[50:, :], assignments=assignments_thresh[50:, :], patch_coords=config.patch_coords, depot_coords=depot_coords)
            B_thresh[sigma_idx, trial_idx] = MetricImbalance(assignments=assignments_thresh[50:, :])

    # calculating statistics for trials
    F_avg_market, F_std_market = AnalysisStats(metric=F_market)
    E_avg_market, E_std_market = AnalysisStats(metric=E_market)
    B_avg_market, B_std_market = AnalysisStats(metric=B_market)

    F_avg_thresh, F_std_thresh = AnalysisStats(metric=F_thresh)
    E_avg_thresh, E_std_thresh = AnalysisStats(metric=E_thresh)
    B_avg_thresh, B_std_thresh = AnalysisStats(metric=B_thresh)

    # plotting results
    fig_bars = VisualBars(
        avg_market=(F_avg_market[0], E_avg_market[0], B_avg_market[0]), std_market=(F_std_market[0], E_std_market[0], B_std_market[0]),
        avg_thresh=(F_avg_thresh[0], E_avg_thresh[0], B_avg_thresh[0]), std_thresh=(F_std_thresh[0], E_std_thresh[0], B_std_thresh[0])
    )
    fig_noise = VisualNoise(
        avg_market=(F_avg_market, E_avg_market, B_avg_market), std_market=(F_std_market, E_std_market, B_std_market),
        avg_thresh=(F_avg_thresh, E_avg_thresh, B_avg_thresh), std_thresh=(F_std_thresh, E_std_thresh, B_std_thresh),
        sigmas=config.sigmas
    )

    # saving figures
    fig_bars.savefig(str(config.FIG_DIR / 'accurate_information'), dpi=300, bbox_inches='tight')
    fig_noise.savefig(str(config.FIG_DIR / 'inaccurate_information'), dpi=300, bbox_inches='tight')

    # showing results
    plt.show()
