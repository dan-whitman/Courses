##### IMPORTS
import numpy as np
import matplotlib.pyplot as plt

##### SELF-DEFINED IMPORTS

##### BAR CHART PLOTTING (plots bar chart for F, E, B for each method with std deviation)
def VisualBars(avg_market: tuple, std_market: tuple, avg_thresh: tuple, std_thresh: tuple) -> plt.Figure:
    # figure parameters
    groups = [r'Fraction of Demand ($F$)', r'Effort Per Unit ($E$)', r'Work Imbalance ($B$)']
    x = np.arange(len(avg_market))
    width = 0.25
    capsize = 5
    error_style = {'ecolor': '#000000', 'elinewidth': 1.5, 'capthick': 1.5}

    # creating figure
    fig = plt.figure(f'Bar chart', figsize=(16, 9))
    fig.suptitle(fr'Performance Metrics for Market- and Threshold-Based Allocation Strategies{'\n'}Accurate Information, $T=200$')

    # plotting data
    ax = fig.add_subplot(1, 1, 1)

    ax.bar( # market data
        x=x - width / 2, height=avg_market, width=width, yerr=std_market, capsize=capsize, label='Market-Based', color='#1f77b4', edgecolor='#000000', error_kw=error_style
    )
    ax.bar( # threshold data
        x=x + width / 2, height=avg_thresh, width=width, yerr=std_thresh, capsize=capsize, label='Threshold-Based', color='#ff7f0e', edgecolor='#000000', error_kw=error_style
    )

    ax.set_xticks(x)
    ax.set_xticklabels(groups)
    ax.set_ylabel('Score / Measaurement')
    ax.yaxis.grid(True, linestyle='--', alpha=0.6)
    ax.set_axisbelow(True)
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')

    # return figure
    return fig

##### SIGMA PLOTTING (plots line plot for F, E, B for each method versus sigma with std deviation)
def VisualNoise(avg_market: tuple, std_market: tuple, avg_thresh: tuple, std_thresh: tuple, sigmas: tuple) -> plt.Figure:
    # extracting data
    F_avg_market = avg_market[0]
    E_avg_market = avg_market[1]
    B_avg_market = avg_market[2]

    F_avg_thresh = avg_thresh[0]
    E_avg_thresh = avg_thresh[1]
    B_avg_thresh = avg_thresh[2]

    F_std_market = std_market[0]
    E_std_market = std_market[1]
    B_std_market = std_market[2]

    F_std_thresh = std_thresh[0]
    E_std_thresh = std_thresh[1]
    B_std_thresh = std_thresh[2]

    # figure parameters
    capsize = 5
    elinewidth = 1.5
    capthick = 1.5

    # creating figure
    fig = plt.figure(f'Noise chart', figsize=(16, 9))
    fig.suptitle(fr'Performance Metrics for Market- and Threshold-Based Allocation Strategies vs. Measurement Noise ($\sigma$){'\n'}$T=200$')

    # plotting F data
    ax = fig.add_subplot(3, 1, 1)

    ax.errorbar( # market data
        x=sigmas, y=F_avg_market, yerr=F_std_market, fmt='-o', label='Market-Based', color='#1f77b4', capsize=capsize, ecolor='#005794', elinewidth=elinewidth, capthick=capthick
    )
    ax.errorbar( # threshold data
        x=sigmas, y=F_avg_thresh, yerr=F_std_thresh, fmt='--o', label='Threshold-Based', color='#ff7f0e', capsize=capsize, ecolor='#df5f00', elinewidth=elinewidth, capthick=capthick
    )

    ax.grid(True, linestyle='--', alpha=0.6)
    ax.set_xticks(sigmas)
    ax.set_xticklabels(sigmas)
    ax.set_xlabel(fr'Measurement Noise ($\sigma$)')
    ax.set_ylabel(fr'Fraction of Demand ($F$)')
    ax.set_ylim(0.0, np.max(np.append(F_avg_market, F_avg_thresh)) + 0.2)
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')

    # plotting E data
    ax = fig.add_subplot(3, 1, 2)

    ax.errorbar( # market data
        x=sigmas, y=E_avg_market, yerr=E_std_market, fmt='-o', label='Market-Based', color='#1f77b4', capsize=capsize, ecolor='#005794', elinewidth=elinewidth, capthick=capthick
    )
    ax.errorbar( # threshold data
        x=sigmas, y=E_avg_thresh, yerr=E_std_thresh, fmt='--o', label='Threshold-Based', color='#ff7f0e', capsize=capsize, ecolor='#df5f00', elinewidth=elinewidth, capthick=capthick
    )

    ax.grid(True, linestyle='--', alpha=0.6)
    ax.set_xticks(sigmas)
    ax.set_xticklabels(sigmas)
    ax.set_xlabel(fr'Measurement Noise ($\sigma$)')
    ax.set_ylabel(fr'Effort Per Unit ($E$)')
    ax.set_ylim(0.0, np.max(np.append(E_avg_market, E_avg_thresh)) + 0.2)
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')

    # plotting B data
    ax = fig.add_subplot(3, 1, 3)

    ax.errorbar( # market data
        x=sigmas, y=B_avg_market, yerr=B_std_market, fmt='-o', label='Market-Based', color='#1f77b4', capsize=capsize, ecolor='#005794', elinewidth=elinewidth, capthick=capthick
    )
    ax.errorbar( # threshold data
        x=sigmas, y=B_avg_thresh, yerr=B_std_thresh, fmt='--o', label='Threshold-Based', color='#ff7f0e', capsize=capsize, ecolor='#df5f00', elinewidth=elinewidth, capthick=capthick
    )

    ax.grid(True, linestyle='--', alpha=0.6)
    ax.set_xticks(sigmas)
    ax.set_xticklabels(sigmas)
    ax.set_xlabel(fr'Measurement Noise ($\sigma$)')
    ax.set_ylabel(fr'Work Imbalance ($B$)')
    ax.set_ylim(0.0, np.max(np.append(B_avg_market, B_avg_thresh)) + 0.2)
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')

    # return figure
    fig.tight_layout()
    return fig
