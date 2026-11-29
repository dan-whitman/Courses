##### IMPORTS
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

##### SELF-DEFINED IMPORTS

##### 2D TRAJECTORY VISUALIZATION (visualizes trajectories projected into desired plane)
def VisualTrajectory(poses: np.ndarray, plane: str, idx: int) -> plt.Figure:
    print(f'\n=====PLOTTING TRAJECTORIES=====')

    # input validation and parsing
    assert plane == 'xy' or plane == 'yz' or plane == 'xz', 'Plotting plane not defined properly! Choose xy, yz, or xz.'
    assert np.shape(poses)[1] == 2 or np.shape(poses)[1] == 3, 'Poses are not 2D or 3D!'

    if np.shape(poses)[1] == 2: plane = 'xy' # set plane to xy if only 2D poses

    if plane == 'xy': plot_idx = [0, 1, 'x', 'y']
    elif plane == 'yz': plot_idx = [1, 2, 'y', 'z']
    else: plot_idx = [0, 2, 'x', 'z']

    # plot parameters
    N, _, _ = np.shape(poses) # number of trajectories

    x_min = np.min(poses[:,plot_idx[0],:]) - 0.5 # minimum x to plot
    x_max = np.max(poses[:,plot_idx[0],:]) + 0.5 # maximum x to plot
    y_min = np.min(poses[:,plot_idx[1],:]) - 0.5 # minimum y to plot
    y_max = np.max(poses[:,plot_idx[1],:]) + 0.5 # maximum y to ploy

    # creating figure
    fig = plt.figure(f'Trajectories {plane} Plane {idx}', figsize=(16, 9))
    fig.suptitle(fr'Robot Trajectories in ${plane}$-plane')

    # plotting data
    ax = fig.add_subplot(1, 1, 1)

    for robot_idx in range(N): # for each robot
        ax.plot(poses[robot_idx,plot_idx[0],:], poses[robot_idx,plot_idx[1],:], linestyle='-', label=fr'Robot {robot_idx}') # plot trajectory
        final_pos = plt.Circle( # mark final location
            (poses[robot_idx,plot_idx[0],-1], poses[robot_idx,plot_idx[1],-1]), radius=0.05, fill=False, edgecolor='#000000', linewidth=1
        )
        ax.add_patch(final_pos)

    ax.grid()
    ax.set_xlabel(fr'{plot_idx[2]}-coordinate ($m$)')
    ax.set_ylabel(fr'{plot_idx[3]}-coordinate ($m$)')
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    ax.set_aspect('equal')
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')

    # return figure
    return fig

##### DISTANCE CONSTRAINT ERROR VISUALIZATION (plots distance constraint error)
def VisualConstraintError(time: np.ndarray, error: np.ndarray, idx: int) -> plt.Figure:
    print(f'\n=====PLOTTING DISTANCE CONSTRAINT ERROR=====')

    # creating figure
    fig = plt.figure(f'Distance Constraint Error {idx}', figsize=(16, 9))
    fig.suptitle(fr'Formation Distance Constraint Error')

    # plotting data
    ax = fig.add_subplot(1, 1, 1)

    ax.plot(time, error, linestyle='-')

    ax.grid()
    ax.set_xlabel(fr'Simulation time $t$ ($s$)')
    ax.set_ylabel(fr'Constraint Error ($m$)')

    # return figure
    return fig
