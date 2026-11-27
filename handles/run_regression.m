% Fit one handle model from a user-supplied physical inertial vector.
% From the repository root:
%   handle_name = 'wb';
%   result_name = 'wb_cad_fit';
%   phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz];
%   lambda = 10;
%   run('handles/run_regression.m')

clc;
close all;

script_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(script_dir);
addpath(script_dir);
addpath(fullfile(repo_dir, 'utils', 'rigid_body'));
addpath(fullfile(repo_dir, 'utils', 'log'));

assert(exist('handle_name', 'var') == 1, ...
    'Set handle_name = ''wb'' or ''door'' before regression.');
assert(exist('result_name', 'var') == 1, ...
    'Set result_name before regression.');
assert(exist('phi0', 'var') == 1, ...
    'Set phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz].');
if ~exist('lambda', 'var')
    lambda = 10;
end

cfg = get_handle_config(handle_name);
load(fullfile(script_dir, 'results', cfg.data_file), 'data');
log_msg('run_regression', 'loaded %s (%d samples)', cfg.data_file, data.N);

phi0 = phi0(:);
assert(numel(phi0) == 10, ['phi0 must be [m; c_x; c_y; c_z; ', ...
    'I_xx; I_yy; I_zz; I_xy; I_xz; I_yz].']);
phi_prior = [phi0(1); ...
             phi0(1) * phi0(2:4); ...
             phi0(5); phi0(8); phi0(9); phi0(6); phi0(10); phi0(7)];
theta_prior = phi_to_logchol(phi_prior);
x_prior = [theta_prior; zeros(6, 1)];
x0 = x_prior;

training_data = get_data_selection(data, cfg.indices_train);
testing_data = get_data_selection(data, cfg.indices_test);
cost = @(x) evaluate_cost_function(x, training_data, x_prior, lambda);

opts = optimoptions('lsqnonlin', ...
    'Algorithm', 'trust-region-reflective', ...
    'SpecifyObjectiveGradient', true, ...
    'MaxFunctionEvaluations', 5000, ...
    'MaxIterations', 400, ...
    'Display', 'iter');

log_msg('run_regression', 'starting optimization...');
[x_opt, resnorm] = lsqnonlin(cost, x0, [], [], opts);
log_msg('run_regression', 'optimization finished, resnorm=%.4g', resnorm);

phi_model = theta_to_phi(x_opt(1:10));
bias_model = x_opt(11:16);
J_sol = compute_jacobian(x_opt, training_data, lambda);
J_data = compute_jacobian(x_opt, training_data, 0);
kappa = cond(J_sol);
kappa_data = cond(J_data);
rank_data = rank(J_data);

R = evaluate_handle_model(data, cfg.indices_test, phi_model, bias_model);
R.handle_name = handle_name;
R.result_name = result_name;
R.phi_prior = phi_prior;
R.lambda = lambda;
R.x_opt = x_opt;
R.resnorm = resnorm;
R.J_sol = J_sol;
R.J_data = J_data;
R.kappa = kappa;
R.kappa_data = kappa_data;
R.rank_data = rank_data;
save(fullfile(script_dir, 'results', [result_name '.mat']), 'R');
log_msg('run_regression', 'saved result: handles/results/%s.mat', result_name);

log_msg('run_regression', 'Model: %s', cfg.label);
print_handle_report('run_regression', R, phi_model, bias_model);
log_msg('run_regression', 'Regression');
log_msg('run_regression', '%-6s %-10s %10s', 'Train', '[sec]', sprintf('%.0f', training_data.N * data.dt));
log_msg('run_regression', '%-6s %-10s %10s', 'Test', '[sec]', sprintf('%.0f', testing_data.N * data.dt));
log_msg('run_regression', '%-6s %-10s %10.0f', 'lambda', '[-]', lambda);
log_msg('run_regression', '%-6s %-10s %10.1f', 'cond(J_sol)', '[-]', kappa);
log_msg('run_regression', '%-6s %-10s %10.1f', 'cond(J_data)', '[-]', kappa_data);
log_msg('run_regression', '%-6s %-10s %10d', 'rank(J_data)', '[-]', rank_data);

figure('Color', 'w', 'Name', [cfg.label ' Regression']);
for j = 1:2
    subplot(2, 1, j);
    i = j + 3;
    plot(R.t, R.w_measured(i, :), 'k-', R.t, R.w_predicted(i, :), 'r-');
    ylabel(sprintf('n_%c (Nm)', 'x' + j - 1));
    grid on;
    if j == 1
        legend('Measured', 'Fit', 'Location', 'best');
    end
end
xlabel('Time (s)');
