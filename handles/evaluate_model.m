% Evaluate one handle inertia model without regression.
% From the repository root:
%   handle_name = 'wb';
%   result_name = 'wb_cad';
%   phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz];
%   run('handles/evaluate_model.m')

clc;
close all;

script_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(script_dir);
addpath(script_dir);
addpath(fullfile(repo_dir, 'utils', 'rigid_body'));
addpath(fullfile(repo_dir, 'utils', 'log'));

assert(exist('handle_name', 'var') == 1, ...
    'Set handle_name = ''wb'' or ''door'' before evaluation.');
assert(exist('result_name', 'var') == 1, ...
    'Set result_name before evaluation.');
assert(exist('phi0', 'var') == 1, ...
    'Set phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz].');

cfg = get_handle_config(handle_name);
load(fullfile(script_dir, 'results', cfg.data_file), 'data');
log_msg('evaluate_model', 'loaded %s (%d samples)', cfg.data_file, data.N);

phi0 = phi0(:);
assert(numel(phi0) == 10, ['phi0 must be [m; c_x; c_y; c_z; ', ...
    'I_xx; I_yy; I_zz; I_xy; I_xz; I_yz].']);
phi_model = [phi0(1); ...
             phi0(1) * phi0(2:4); ...
             phi0(5); phi0(8); phi0(9); phi0(6); phi0(10); phi0(7)];

bias_model = zeros(6, 1);
R = evaluate_handle_model(data, cfg.indices_test, phi_model, bias_model);
R.handle_name = handle_name;
R.result_name = result_name;
save(fullfile(script_dir, 'results', [result_name '.mat']), 'R');
log_msg('evaluate_model', 'saved result: handles/results/%s.mat', result_name);

log_msg('evaluate_model', 'Model: %s (inertia only, zero bias)', cfg.label);
print_handle_report('evaluate_model', R, phi_model, bias_model);

figure('Color', 'w', 'Name', [cfg.label ' Evaluation']);
for j = 1:2
    subplot(2, 1, j);
    i = j + 3;
    plot(R.t, R.w_measured(i, :), 'k-', R.t, R.w_predicted(i, :), 'r-');
    ylabel(sprintf('n_%c (Nm)', 'x' + j - 1));
    grid on;
    if j == 1
        legend('Measured', 'Model', 'Location', 'best');
    end
end
xlabel('Time (s)');
