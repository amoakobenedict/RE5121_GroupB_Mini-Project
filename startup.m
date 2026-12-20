%% startup.m - put every project folder on the MATLAB path
% MATLAB runs this automatically when it starts in this folder.
% Otherwise run it once by typing: startup
here = fileparts(mfilename('fullpath'));
addpath(genpath(here));
rmpath(genpath(fullfile(here, '.git')));
fprintf('RE5121 Group B: project folders added to the path (%s)\n', here);
