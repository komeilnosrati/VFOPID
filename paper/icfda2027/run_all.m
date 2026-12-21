%RUN_ALL  Reproduces the figures and Table 1 of the paper
%   "Variable Fractional-Order PID Control in the FOMCON Toolbox" in MATLAB and Simulink.
%   Press Run (about 5 minutes; needs Simulink).
%
%   Fig. 2(a)-(c)     toolbox functions vfracpid, update, vfo_gl_weights          -> fig2/out
%   Fig. 3(a)-(f)     Simulink: the VFOPID block, FOMCON's FOPID block and the
%                     Oustaloup filter on the loop 1/(s+1)^3 (fig3_simulink)       -> fig3/out_simulink
%   Table 1,          Simulink model of the microgrid of Fig. 4 with the VFOPID
%   Figs. 5 and 6     block and the trained tuners (simulink/mg_simulink_run)      -> microgrid/out
%   Figs. 1, 2(d), 4  drawings (PDF and Visio)                                     -> diagrams
%
%   The runs are compared with the paper's values stored in fig3/data and microgrid/data.
%   For the VFOPID block inside FOMCON's library run vfopid_add_to_fomcon first
%   (otherwise the toolbox's own copy of the same block is used).

root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'common'), fullfile(root, 'fig2'), fullfile(root, 'fig3'), ...
    fullfile(root, 'microgrid'), fullfile(root, 'simulink'));
if ~setup_toolbox()
    error('VFOPID toolbox not found: run vfopid_install in the repository folder first.');
end

% ---- Fig. 2: mechanism, from the toolbox functions
old = cd(fullfile(root, 'fig2', 'data')); fig2_from_toolbox; close all; cd(old);
fig2_plot();

% ---- Fig. 3: exact FOPID references and frequency responses, then the three controllers in Simulink
old = cd(fullfile(root, 'fig3', 'data')); fig3_from_toolbox; close all; cd(old);
fig3_simulink();

% ---- Table 1, Figs. 5 and 6: the microgrid in Simulink with the VFOPID block
mg_simulink_run();
D = fullfile(root, 'simulink', 'data');
mg_table1(D);
fig56_plot(D, fullfile(root, 'microgrid', 'out'));
fprintf('\nDone. Figs. 1, 2(d) and 4 are drawings; they are in the folder diagrams.\n');
