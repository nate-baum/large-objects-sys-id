% Evaluate an inertia-only wheelbarrow model without running regression.
% From the repository root:
%   phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz];
%   run('wheelbarrow/evaluate_model.m')

clc;
close all;

script_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(script_dir);
addpath(script_dir);
addpath(fullfile(repo_dir, 'utils', 'plot'));
addpath(fullfile(repo_dir, 'utils', 'log'));
addpath(fullfile(repo_dir, 'utils', 'rigid_body'));

assert(exist('phi0', 'var') == 1, ...
    'Set phi0 = [m; c_x; c_y; c_z; I_xx; I_yy; I_zz; I_xy; I_xz; I_yz] before evaluation.');
assert(exist('result_name', 'var') == 1, ...
    'Set result_name before evaluation, for example result_name = ''cad''.');
phi0 = phi0(:);
assert(numel(phi0) == 10, ['phi0 must be [m; c_x; c_y; c_z; ', ...
    'I_xx; I_yy; I_zz; I_xy; I_xz; I_yz].']);
load(fullfile(script_dir, 'results', 'wheelbarrow_data.mat'), 'data', 'dt');
log_msg('evaluate_model', 'loaded wheelbarrow_data.mat (%d samples)', data.N);

d1 = 1879:4883;
d6 = 18586:20859;
indices_train = d1;
indices_test = d6;

m_known = 45.0;
sigma_f = [950 * 0.015; 950 * 0.015; 1900 * 0.010];
sigma_n = [40 * 0.0125; 40 * 0.0125; 40 * 0.0125];
data.C = [zeros(3, 3), eye(3)];
data.G = diag(sigma_n(1) ./ [sigma_f; sigma_n]);
data.b = [-13.7; 0; 0; 0; 0; 9.5];

data.t = (0:data.N - 1) * dt;
D_train = get_data_selection(data, indices_train);
D_test = get_data_selection(data, indices_test);
phi = [phi0(1); ...
       phi0(1) * phi0(2:4); ...
       phi0(5); phi0(8); phi0(9); phi0(6); phi0(10); phi0(7)];
bv = 0;
bc = 0;
bpsi = 0;

R = evaluate_wheelbarrow_model(data, dt, indices_test, phi, bv, bc, bpsi);
R.result_name = result_name;
save(fullfile(script_dir, 'results', [result_name '.mat']), 'R');
log_msg('evaluate_model', 'saved result: wheelbarrow/results/%s.mat', result_name);
w_hand = R.w_measured;
w_bal = R.w_predicted;
resid = R.residual;
rms_axes = R.rms_axes';
range_all = R.signal_range';

log_msg('evaluate_model', 'Result: %s (inertia-only, no regression)', result_name);
log_msg('evaluate_model', 'training set: %d samples, testing set: %d samples', D_train.N, D_test.N);
log_msg('evaluate_model', '');
log_msg('evaluate_model', 'Inertial');
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'm',   '[kg]',      phi(1));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'c_x', '[m]',       phi(2) / phi(1));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'c_y', '[m]',       phi(3) / phi(1));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'c_z', '[m]',       phi(4) / phi(1));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'Ixx', '[kg m^2]',  phi(5));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'Iyy', '[kg m^2]',  phi(8));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'Izz', '[kg m^2]',  phi(10));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'Ixy', '[kg m^2]',  phi(6));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'Ixz', '[kg m^2]',  phi(7));
log_msg('evaluate_model', '%-6s %-10s %10.4f', 'Iyz', '[kg m^2]',  phi(9));
log_msg('evaluate_model', '');
log_msg('evaluate_model', 'RMS residuals - %% is percent of signal range');
for i = 4:6
    pct = 100 * rms_axes(i) / range_all(i);
    log_msg('evaluate_model', '%-6s %-10s %10.4f', sprintf('n_%c', 'x' + i - 4), '[Nm]', rms_axes(i));
    log_msg('evaluate_model', '%-6s %-10s %10.1f', '', '[%]', pct);
end

log_msg('evaluate_model', 'plotting test-set torque results');
figure('Color', 'w', 'Name', 'Inertia-Only Model Evaluation');
for j = 1:3
    i = j + 3;
    subplot(3, 1, j);
    plot(R.t, abs(resid(i, :)), 'b-', R.t, w_bal(i, :), 'r-', R.t, w_hand(i, :), 'k-');
    ylabel(sprintf('n_%c (Nm)', 'x' + j - 1));
    grid on;
    if j == 1
        legend('|Res|', 'Est', 'Ref', 'Location', 'best');
    end
end
xlabel('Time (s)');
