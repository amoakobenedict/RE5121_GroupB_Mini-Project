%% model_settings.m  - run once after building the skeleton, then save the model
mdl = 'robot_arm';
load_system(mdl);
set_param(mdl, 'SolverType', 'Variable-step', ...
               'Solver',     'daessc', ...     % stiff solver for Simscape; 'ode23t' also works
               'RelTol',     '1e-4', ...
               'AbsTol',     '1e-5', ...
               'MaxStep',    '1e-3', ...
               'StopTime',   '11');            % one full cycle
set_param(mdl, 'SignalLogging', 'on', 'ReturnWorkspaceOutputs', 'on');
% params.m is NOT run automatically: run it yourself (or from a script) before simulating,
% so values you change in the workspace for a test are not overwritten.
set_param(mdl, 'InitFcn', '');
save_system(mdl);
disp('Solver and logging set.');