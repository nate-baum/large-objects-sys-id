%% Export the named wheelbarrow results to one plotting-only CSV.
clear; clc;

script_dir = fileparts(mfilename('fullpath'));
wheelbarrow_dir = fileparts(script_dir);
results_dir = fullfile(wheelbarrow_dir, 'results');
output_dir = fullfile(script_dir, 'data');

cad = load(fullfile(results_dir, 'cad.mat'), 'R');
cad_fit = load(fullfile(results_dir, 'cad_fit.mat'), 'R');
R_cad = cad.R;
R_cad_fit = cad_fit.R;

results = table(R_cad.t, R_cad.x, R_cad.y, R_cad.theta, R_cad.phi, R_cad.gamma, ...
    R_cad.w_measured(4, :).', R_cad.w_measured(5, :).', R_cad.w_measured(6, :).', ...
    R_cad.w_predicted(4, :).', R_cad.w_predicted(5, :).', R_cad.w_predicted(6, :).', ...
    R_cad_fit.w_predicted(4, :).', R_cad_fit.w_predicted(5, :).', R_cad_fit.w_predicted(6, :).', ...
    'VariableNames', {'t','x','y','theta','phi','gamma', ...
    'nx_measured','ny_measured','nz_measured', ...
    'nx_cad','ny_cad','nz_cad', ...
    'nx_cad_fit','ny_cad_fit','nz_cad_fit'});

if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end
writetable(results, fullfile(output_dir, 'wheelbarrow_results.csv'));
fprintf('Wrote %d wheelbarrow test samples to %s.\n', ...
    height(results), fullfile(output_dir, 'wheelbarrow_results.csv'));
