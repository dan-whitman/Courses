##### IMPORTS
import numpy as np
import matplotlib.pyplot as plt

##### SELF-DEFINED IMPORTS
import inputs.config as config

##### 2D TRAJECTORY VISUALIZATION (visualizes trajectories projected into desired plane)
def VisualTrajectory(poses: np.ndarray, plane: str, rigid_arg: str,  idx: int) -> plt.Figure:
    print(f'\n=====PLOTTING TRAJECTORIES=====')

    # input validation and parsing
    assert plane == 'xy' or plane == 'yz' or plane == 'xz', 'Plotting plane not defined properly! Choose xy, yz, or xz.'
    assert np.shape(poses)[1] == 2 or np.shape(poses)[1] == 3, 'Poses are not 2D or 3D!'

    if np.shape(poses)[1] == 2: plane = 'xy' # set plane to xy if only 2D poses

    if plane == 'xy': plot_idx = [0, 1, 'x', 'y']
    elif plane == 'yz': plot_idx = [1, 2, 'y', 'z']
    else: plot_idx = [0, 2, 'x', 'z']

    if rigid_arg == 'r':
        if config.args.move == 0 and config.args.dim == 2:
            rigid_tag = 'Globally rigid'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 1 and config.args.dim == 2:
            rigid_tag = 'Globally rigid'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 0 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid (ambiguous)'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 1 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid'
            move_tag = 'with forced movement'
            line_tag = '-'
    elif rigid_arg == 'n': 
        if config.args.move == 0 and config.args.dim == 2:
            rigid_tag = 'Minimally rigid'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 1 and config.args.dim == 2:
            rigid_tag = 'Minimally rigid'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 0 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid (congruent)'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 1 and config.args.dim == 3:
            rigid_tag = 'Nonrigid'
            move_tag = 'with forced movement'
            line_tag = '-'

    # plot parameters
    N = np.shape(poses)[0] # number of trajectories

    x_min = np.min(poses[:,plot_idx[0],:]) - 0.5 # minimum x to plot
    x_max = np.max(poses[:,plot_idx[0],:]) + 0.5 # maximum x to plot
    y_min = np.min(poses[:,plot_idx[1],:]) - 0.5 # minimum y to plot
    y_max = np.max(poses[:,plot_idx[1],:]) + 0.5 # maximum y to plot

    # creating figure
    fig = plt.figure(f'Trajectories {plane} Plane {idx}', figsize=(16, 9))
    fig.suptitle(fr'Robot Trajectories in ${plane}$-plane{'\n'}{config.args.dim}-dimensional Formation, {rigid_tag} {move_tag}')

    # plotting data
    ax = fig.add_subplot(1, 1, 1)

    for robot_idx in range(N): # for each robot
        ax.plot(poses[robot_idx,plot_idx[0],:], poses[robot_idx,plot_idx[1],:], linestyle=line_tag, label=fr'Robot {robot_idx}') # plot trajectory
        ax.scatter(poses[robot_idx,plot_idx[0],-1], poses[robot_idx,plot_idx[1],-1], s=200, facecolors='none', edgecolors='#000000', linewidths=1)
        ax.text(poses[robot_idx,0,-1] + 0.08, poses[robot_idx,1,-1] - 0.04, robot_idx, color='#000000', weight='bold', fontsize=10, ha='center', va='center')

    ax.grid()
    ax.set_xlabel(fr'${plot_idx[2]}$-coordinate ($m$)')
    ax.set_ylabel(fr'${plot_idx[3]}$-coordinate ($m$)')
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    ax.set_aspect('equal')
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')

    # return figure
    return fig

##### DISTANCE CONSTRAINT ERROR VISUALIZATION (plots distance constraint error)
def VisualConstraintError(time: np.ndarray, errors: np.ndarray, rigid_arg: str, idx: int) -> plt.Figure:
    print(f'\n=====PLOTTING DISTANCE CONSTRAINT ERROR=====')

    # input validation and parsing
    assert len(errors) == 1 or len(errors) == 2, 'Invalid errors! Should be list of [error, ...] (one or two elements for comparison)'

    if rigid_arg == 'r':
        if config.args.move == 0 and config.args.dim == 2:
            rigid_tag = 'Globally rigid'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 1 and config.args.dim == 2:
            rigid_tag = 'Globally rigid'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 0 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid (ambiguous)'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 1 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid'
            move_tag = 'with forced movement'
            line_tag = '-'
    elif rigid_arg == 'n': 
        if config.args.move == 0 and config.args.dim == 2:
            rigid_tag = 'Minimally rigid'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 1 and config.args.dim == 2:
            rigid_tag = 'Minimally rigid'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 0 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid (congruent)'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 1 and config.args.dim == 3:
            rigid_tag = 'Nonrigid'
            move_tag = 'with forced movement'
            line_tag = '-'
    else:
        rigid_tag = '-'
        move_tag = ''
        line_tag = '-'


    if len(errors) == 2: rigid_tag = ''

    # creating figure
    fig = plt.figure(f'Distance Constraint Error {config.args.dim}D {idx}', figsize=(16, 9))
    fig.suptitle(fr'Formation Distance Constraint Error{'\n'}{config.args.dim}-dimensional Formation, {rigid_tag} {move_tag}')

    # plotting data
    ax = fig.add_subplot(1, 1, 1)

    if len(errors) == 1:
        ax.plot(time, errors[0], linestyle=line_tag)
    else:
        if config.args.dim == 3 and config.args.move == 1: 
            ax.plot(time, errors[0], linestyle='-', label='Minimally Rigid')
            ax.plot(time, errors[1], linestyle='--', label='Nonrigid')
        elif config.args.dim == 3 and config.args.move == 0:
            ax.plot(time, errors[0], linestyle='-', label='Amgibuous')
            ax.plot(time, errors[1], linestyle='--', color='#2ca02c', label='Congruent')
        else:
            ax.plot(time, errors[0], linestyle='-', label='Globally rigid')
            ax.plot(time, errors[1], linestyle='--', label='Minimally rigid')

    ax.grid()
    ax.set_xlabel(fr'Simulation time $t$ ($s$)')
    ax.set_ylabel(fr'Constraint Error ($m$)')
    if len(errors) == 2: ax.legend(loc='best')

    # return figure
    return fig

##### FORMATION GRAPH VISUALIZATION (plots formation at given simulation step with graph edges)
def VisualFormation(poses: np.ndarray, step: int, Ws: tuple, rigid_arg: str, idx: int) -> plt.Figure:
    print(f'\n=====PLOTTING FORMATION=====')

    # input validation
    if rigid_arg != 'r' and rigid_arg != 'n': poses = np.stack(np.array([poses]), axis=2)

    assert np.shape(poses)[1] == 2 or np.shape(poses)[1] == 3, 'Poses are not 2D or 3D!'
    assert step < np.shape(poses)[2] and step >= -1, 'Chosen step is not within simulation bounds!'

    if rigid_arg == 'r':
        color_tag = '#1f77b4'
        W_r = Ws[0]
        W_n = Ws[0]
        if config.args.move == 0 and config.args.dim == 2:
            rigid_tag = 'Globally rigid'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 1 and config.args.dim == 2:
            rigid_tag = 'Globally rigid'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 0 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid (ambiguous)'
            move_tag = ''
            line_tag = '-'
        elif config.args.move == 1 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid'
            move_tag = 'with forced movement'
            line_tag = '-'
    elif rigid_arg == 'n': 
        color_tag = '#ff7f0e'
        W_r = Ws[1]
        W_n = Ws[1]
        if config.args.move == 0 and config.args.dim == 2:
            rigid_tag = 'Minimally rigid'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 1 and config.args.dim == 2:
            rigid_tag = 'Minimally rigid'
            move_tag = ''
            line_tag = '--'
        elif config.args.move == 0 and config.args.dim == 3:
            rigid_tag = 'Minimally rigid (congruent)'
            move_tag = ''
            line_tag = '--'
            color_tag = '#2ca02c'
        elif config.args.move == 1 and config.args.dim == 3:
            rigid_tag = 'Nonrigid'
            move_tag = 'with forced movement'
            line_tag = '-'
    else:
        rigid_tag = ''
        line_tag = '-'
        move_tag = ''
        color_tag = '#000000'
        W_r = Ws[0]
        W_n = Ws[1]

    # plot parameters
    N, dims = np.shape(poses)[0:2]

    x_min = np.min(poses[:,0,:]) - 0.5 # minimum x to plot
    x_max = np.max(poses[:,0,:]) + 0.5 # maximum x to plot
    y_min = np.min(poses[:,1,:]) - 0.5 # minimum y to plot
    y_max = np.max(poses[:,1,:]) + 0.5 # maximum y to plot
    if dims == 3:
        z_min = np.min(poses[:,2,:]) - 0.5 # minimum z to plot
        z_max = np.max(poses[:,2,:]) + 0.5 # maximum z to plot

    if step == -1: plot_time = config.sim_iterations * config.sim_time_step
    else: plot_time = step * config.sim_time_step

    # creating figure
    fig = plt.figure(f'Formation Step {step} {idx}', figsize=(16, 9))
    if rigid_arg == 'r' or rigid_arg == 'n': fig.suptitle(fr'Robot Formation with Graph Edges{'\n'}{config.args.dim}-dimensional Formation, {rigid_tag} {move_tag}, $t = {plot_time} s$')
    else: fig.suptitle(fr'Desired Formation with Graph Edges{'\n'}{config.args.dim}-dimensional Formation')

    # plotting data
    if dims == 2: ax = fig.add_subplot(1, 1, 1) # for 2d plotting
    else: 
        ax = fig.add_subplot(1, 1, 1, projection='3d') # for 3d plotting
        ax.view_init(elev=30, azim=30, roll=0) # set camera angle

    for robot_idx in range(N): # for each robot
        for neighbor_idx in range(robot_idx + 1, N): # for each neighbor
            if W_r[robot_idx,neighbor_idx] != 0: # if there is an edge
                if dims == 2:
                    if W_n[robot_idx,neighbor_idx] != 0:
                        ax.plot(
                            (poses[robot_idx,0,step], poses[neighbor_idx,0,step]), (poses[robot_idx,1,step], poses[neighbor_idx,1,step]), linestyle=line_tag, color=color_tag
                        )
                    else:
                        ax.plot(
                            (poses[robot_idx,0,step], poses[neighbor_idx,0,step]), (poses[robot_idx,1,step], poses[neighbor_idx,1,step]), linestyle=':', color=color_tag
                        )
                else:
                    if W_n[robot_idx,neighbor_idx] != 0:
                        ax.plot(
                            (poses[robot_idx,0,step], poses[neighbor_idx,0,step]), (poses[robot_idx,1,step], poses[neighbor_idx,1,step]), (poses[robot_idx,2,step], poses[neighbor_idx,2,step]), linestyle=line_tag, color=color_tag
                        )
                    else:
                        ax.plot(
                            (poses[robot_idx,0,step], poses[neighbor_idx,0,step]), (poses[robot_idx,1,step], poses[neighbor_idx,1,step]), (poses[robot_idx,2,step], poses[neighbor_idx,2,step]), linestyle=':', color=color_tag
                        )
        if dims == 2: 
            ax.scatter(poses[robot_idx,0,step], poses[robot_idx,1,step], s=200, facecolors='none', edgecolors='#000000', linewidths=1)
            ax.text(poses[robot_idx,0,step] + 0.08, poses[robot_idx,1,step] - 0.04, robot_idx, color='#000000', weight='bold', fontsize=10, ha='center', va='center')
        else: ax.scatter(poses[robot_idx,0,step], poses[robot_idx,1,step], poses[robot_idx,2,step], s=200, facecolors='none', edgecolors='#000000', linewidths=1)

    ax.grid()
    ax.set_xlabel(fr'$x$-coordinate ($m$)')
    ax.set_ylabel(fr'$y$-coordinate ($m$)')
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    if dims == 3:
        ax.set_zlabel(fr'$z$-coordinate ($m$)')
        ax.set_zlim(z_min, z_max)
    ax.set_aspect('equal')

    # return figure
    return fig