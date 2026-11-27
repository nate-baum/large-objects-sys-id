clc;
close all;

script_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(script_dir);
addpath(script_dir);
addpath(fullfile(repo_dir, 'utils', 'plot'));
addpath(fullfile(repo_dir, 'utils', 'log'));
addpath(fullfile(repo_dir, 'utils', 'rigid_body'));
load(fullfile(script_dir, 'results', 'wheelbarrow_data.mat'), 'data', 'dt');
log_msg('run_regression', 'loaded wheelbarrow_data.mat (%d samples)', data.N);
assert(exist('result_name', 'var') == 1, ...
    'Set result_name before regression, for example result_name = ''cad_fit''.');
assert(exist('phi0', 'var') == 1, ...
    'Set phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz] before regression.');

% User-facing initialization convention:
% phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz],
% where the inertia entries are about the sensor-frame origin.  The
% regression internally converts this physical vector to log-Cholesky
% coordinates and supplies the friction initial guesses.
phi0 = phi0(:);
assert(numel(phi0) == 10, ['phi0 must be [m; c_x; c_y; c_z; ', ...
    'I_xx; I_yy; I_zz; I_xy; I_xz; I_yz].']);
phi_prior = [phi0(1); ...
             phi0(1) * phi0(2:4); ...
             phi0(5); phi0(8); phi0(9); phi0(6); phi0(10); phi0(7)];
theta0 = phi_to_logchol(phi_prior);
x0 = [theta0(2:10); log(0.5); log(0.5); log(1.0)];
if ~exist('lambda', 'var')
    lambda = 100;
end

d1 = 1879:4883;
d2 = 6000:7755;
d3 = 9265:11646;
d4 = 12422:14345;
d5 = 15713:17817;
d6 = 18586:20859;

indices_train   = d1;
indices_test    = d6;


m_known = 45.0;
mu_r    = 0.02;

sigma_f = [950 * 0.015; 950 * 0.015; 1900 * 0.010];
sigma_n = [40 * 0.0125; 40 * 0.0125; 40 * 0.0125];

data.C = [zeros(3, 3), eye(3)];
data.G = diag(sigma_n(1) ./ [sigma_f; sigma_n]);

data.b = [-13.7; 0; 0; 0; 0; 9.5];

training_data = get_data_selection(data, indices_train);
testing_data = get_data_selection(data, indices_test);
log_msg('run_regression', 'training set: %d samples, testing set: %d samples', ...
    training_data.N, testing_data.N);

opts = optimoptions('lsqnonlin', ...
    'Algorithm', 'trust-region-reflective', ...
    'SpecifyObjectiveGradient', true, ...
    'MaxIterations', 1000, ...
    'MaxFunctionEvaluations', 10000, ...
    'FunctionTolerance', 1e-12, ...
    'StepTolerance', 1e-12, ...
    'Display', 'iter');

cost = @(x) evaluate_cost_function(x, training_data, m_known, x0, lambda);
log_msg('run_regression', 'starting optimization...');
[x_opt, resnorm] = lsqnonlin(cost, x0, [], [], opts);
log_msg('run_regression', 'optimization finished, resnorm=%.4g', resnorm);

[phi_final, bv, bc, bpsi] = extract_wheelbarrow_results(x_opt, m_known);

J_sol = compute_jacobian(x_opt, training_data, m_known, lambda);
J_data = compute_jacobian(x_opt, training_data, m_known, 0.0);
kappa = cond(J_sol);
kappa_data = cond(J_data);
rank_data = rank(J_data);

if kappa > 1e6
    log_msg('run_regression', 'warning: cond(J_sol)=%.2e is poorly conditioned', kappa);
end

% -------------------------------------------------------------------------
% Evaluate the fitted model on the test set using the shared evaluator.
% -------------------------------------------------------------------------
R = evaluate_wheelbarrow_model(data, dt, indices_test, phi_final, bv, bc, bpsi);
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
log_msg('run_regression', 'saved result: wheelbarrow/results/%s.mat', result_name);

w_hand = R.w_measured;
w_bal = R.w_predicted;
resid = R.residual;

% -------------------------------------------------------------------------
% Report
% -------------------------------------------------------------------------
log_msg('run_regression', 'Training set: d%d   Test set: d%d', ...
    find(cellfun(@(d) isequal(d, indices_train), {d1, d2, d3, d4, d5, d6})), ...
    find(cellfun(@(d) isequal(d, indices_test), {d1, d2, d3, d4, d5, d6})));

rms_axes    = R.rms_axes';  % [Fx Fy Fz Tx Ty Tz]
labels_axes = {'', '', '', 'n_x', 'n_y', 'n_z'};
units_axes  = {'', '', '', 'Nm', 'Nm', 'Nm'};
range_all   = R.signal_range';

cx_final = phi_final(2) / m_known;  cy_final = phi_final(3) / m_known;  cz_final = phi_final(4) / m_known;
cx_cad   = phi_prior(2) / phi_prior(1);   cy_cad   = phi_prior(3) / phi_prior(1);   cz_cad   = phi_prior(4) / phi_prior(1);

log_msg('run_regression', '');
log_msg('run_regression', 'Inertial - CAD prior in italics');
print_param('m',   '[kg]',      m_known,  phi_prior(1));
print_param('c_x', '[m]',       cx_final, cx_cad);
print_param('c_y', '[m]',       cy_final, cy_cad);
print_param('c_z', '[m]',       cz_final, cz_cad);
print_param('Ixx', '[kg m^2]',  phi_final(5),  phi_prior(5));
print_param('Iyy', '[kg m^2]',  phi_final(8),  phi_prior(8));
print_param('Izz', '[kg m^2]',  phi_final(10), phi_prior(10));
print_param('Ixy', '[kg m^2]',  phi_final(6),  phi_prior(6));
print_param('Ixz', '[kg m^2]',  phi_final(7),  phi_prior(7));
print_param('Iyz', '[kg m^2]',  phi_final(9),  phi_prior(9));

log_msg('run_regression', '');
log_msg('run_regression', 'Friction');
log_msg('run_regression', '%-6s %-10s %10.4f', 'bv',   '[Nm s/rad]', bv);
log_msg('run_regression', '%-6s %-10s %10.4f', 'bc',   '[Nm]',       bc);
log_msg('run_regression', '%-6s %-10s %10.4f', 'bpsi', '[Nm s/rad]', bpsi);
log_msg('run_regression', '%-6s %-10s %10.4f', 'mu_r', '[-]',        mu_r);

log_msg('run_regression', '');
log_msg('run_regression', 'Regression - condition number');
log_msg('run_regression', '%-6s %-10s %10s', 'Train', '[sec]', sprintf('%.0f', training_data.N * dt));
log_msg('run_regression', '%-6s %-10s %10s', 'Test',  '[sec]', sprintf('%.0f', testing_data.N * dt));
log_msg('run_regression', '%-6s %-10s %10s', 'lambda', '[-]',  sprintf('%.0f', lambda));
log_msg('run_regression', '%-6s %-10s %10s', 'cond(J_sol)', '[-]', sprintf('%.1f', kappa));
log_msg('run_regression', '%-6s %-10s %10s', 'cond(J_data)', '[-]', sprintf('%.1f', kappa_data));
log_msg('run_regression', '%-6s %-10s %10d', 'rank(J_data)', '[-]', rank_data);

log_msg('run_regression', '');
log_msg('run_regression', 'RMS residuals - %% is percent of signal range');
for i = 4:6
    pct = 100 * rms_axes(i) / range_all(i);
    log_msg('run_regression', '%-6s %-10s %10.4f', labels_axes{i}, sprintf('[%s]', units_axes{i}), rms_axes(i));
    log_msg('run_regression', '%-6s %-10s %10.1f', '', '[%]', pct);
end

%%

log_msg('run_regression', 'plotting test-set results');

fig = figure('Color', 'w', 'Name', 'Test Results', 'Units', 'inches', 'Position', [0 0 5 5.8]);
t_col_test = R.t;

c_red = [228 26 28] / 255;
c_blue = [55 126 184] / 255;
c_blk = [0 0 0];
c_grn = [77 175 74] / 255;

pad = 0.35;
tq_idx = [4 5 6];
tq_labels = {'$x$ Torque (Nm)', '$y$ Torque (Nm)', '$z$ Torque (Nm)'};

tl = tiledlayout(5, 1, 'TileSpacing', 'compact', 'Padding', 'tight');
legs = gobjects(5, 1);
axs = gobjects(5, 1);

axs(1) = nexttile;
plot(t_col_test, R.x, 'Color', c_red, 'LineWidth', 1.0); hold on;
plot(t_col_test, R.y, 'Color', c_grn, 'LineWidth', 1.0);
ylabel('Position (m)', 'Interpreter', 'latex'); grid on; grid minor;
legs(1) = legend({'$x$', '$y$'}, 'Interpreter', 'latex', 'Location', 'southeast', ...
    'FontSize', 6, 'Orientation', 'horizontal');
legs(1).BoxFace.ColorType = 'truecoloralpha';
legs(1).BoxFace.ColorData = uint8([255; 255; 255; 180]);
ylim_pad([R.x, R.y], pad);
xlim([t_col_test(1), t_col_test(end)]);
set(gca, 'XTickLabel', [], 'FontSize', 7, 'TickLabelInterpreter', 'latex', 'Box', 'off');

axs(2) = nexttile;
plot(t_col_test, R.theta, 'Color', c_grn, 'LineWidth', 1.0); hold on;
plot(t_col_test, R.phi, 'Color', c_red, 'LineWidth', 1.0);
plot(t_col_test, R.gamma, 'Color', c_blue, 'LineWidth', 1.0);
ylabel('Orientation (deg)', 'Interpreter', 'latex'); grid on; grid minor;
legs(2) = legend({'Pitch', 'Camber', 'Yaw'}, 'Interpreter', 'latex', 'Location', 'southeast', ...
    'FontSize', 6, 'Orientation', 'horizontal');
legs(2).BoxFace.ColorType = 'truecoloralpha';
legs(2).BoxFace.ColorData = uint8([255; 255; 255; 180]);
ylim_pad([R.theta, R.phi, R.gamma], pad);
xlim([t_col_test(1), t_col_test(end)]);
set(gca, 'XTickLabel', [], 'FontSize', 7, 'TickLabelInterpreter', 'latex', 'Box', 'off');

for j = 1:3
    axs(j + 2) = nexttile;
    i = tq_idx(j);
    d1 = abs(w_hand(i, :) - w_bal(i, :));
    d2 = w_bal(i, :);
    d3 = w_hand(i, :);
    plot(t_col_test, d1, '-', 'Color', c_blue, 'LineWidth', 0.8); hold on;
    plot(t_col_test, d2, '-', 'Color', c_red, 'LineWidth', 1.0);
    plot(t_col_test, d3, '-', 'Color', c_blk, 'LineWidth', 1.0);
    ylabel(tq_labels{j}, 'Interpreter', 'latex');
    grid on; grid minor;
    legs(j + 2) = legend({'$|$Res$|$', 'Est', 'Ref'}, 'Interpreter', 'latex', 'Location', 'southeast', ...
        'FontSize', 6, 'Orientation', 'horizontal');
    legs(j + 2).BoxFace.ColorType = 'truecoloralpha';
    legs(j + 2).BoxFace.ColorData = uint8([255; 255; 255; 180]);
    ylim_pad([d1, d2, d3], pad);
    xlim([t_col_test(1), t_col_test(end)]);
    set(gca, 'FontSize', 7, 'TickLabelInterpreter', 'latex', 'Box', 'off');

    if j < 3
        set(gca, 'XTickLabel', []);
    else
        xlabel('Time (s)', 'Interpreter', 'latex', 'FontSize', 7);
    end

end

drawnow;
repin_all(legs, axs);
fig.SizeChangedFcn = @(~, ~) repin_all(legs, axs);
