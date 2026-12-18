%% setup_sim.m - run this before any simulation
params
traj = buildTrajectory();
clear robotModel           % rebuild Charifa's dynamics data from the current params.m
rob = robotModel();
