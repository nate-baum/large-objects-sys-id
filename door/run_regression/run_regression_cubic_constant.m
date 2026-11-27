function run_regression_cubic_constant()
% Run and save the cubic-spring, constant-damping door regression.

clc;
close all;
addpath('utils/plot');
addpath('utils/log');
addpath('door/run_regression/helpers');
addpath('door/forward_simulation/helpers');

load('door/results/door_data.mat', 'D');

R = struct();

R.spring_model  = 'cubic';
R.damping_model = 'constant';

R.vel_thresh = 0.02;
R.qs_start   = 1;
R.qs_end     = 6023;

R.indices_train = [6024:10833, 14129:15000];
R.indices_test  = 10833:14129;

dt = 0.01;

m = struct();

m.L1 = 11.25 * 0.0254;
m.L2 = 10.75 * 0.0254;
m.L3 = 10.25 * 0.0254;
m.L4 = 13.75 * 0.0254;

m.q_bc  = deg2rad(69);
m.q_l   = deg2rad(25);

m.width_bc  = deg2rad(2);
m.width_l   = deg2rad(2);

% compute q2 from fourbar linkage
D.q2 = pi - D.q1 + freudenstein(D.q1, m);

% compute velocity ratio
D.nu = estimate_nu(D.q1, m, 1e-6);
D.q2_dot = D.nu .* D.q1_dot;

% fit cubic spring model to spring experimental data
D_spring = get_spring_experimental_data(D, R);
[D_qs, R] = get_quasistatic_data(D_spring, R);
[m, R] = compute_cubic_spring_fit(D_qs, m, R);

% set up regression reference
D.y = D.tau_ext + D.nu .* evaluate_spring(D, m);

D_train = get_data_selection(D, R.indices_train);
D_test  = get_data_selection(D, R.indices_test);

save('door/results/door_spring_data.mat', 'D_spring');
save('door/results/door_qs_data.mat', 'D_qs');
save('door/results/door_test_data_cubic_constant.mat', 'D_test');

log_msg('run_regression_cubic_constant', 'training set: %d samples, testing set: %d samples', D_train.N, D_test.N);

% four regression parameters, use cost4
x0   = zeros(4, 1);
cost = @(x) evaluate_cost4(x, D_train, m);

[R.x_opt, R.resnorm, ~, ~, ~, ~, R.J_sol] = lsqnonlin(cost, x0, [], [], regression_options());

% store x_opt in m
m = update_m4(m, R.x_opt);

% compute regression results
R.residual_test = evaluate_cost4(R.x_opt, D_test, m);
R.rms_test      = sqrt(mean(R.residual_test .^ 2));
R.f_hat         = evaluate_f4(D, m);
R.f_test        = evaluate_f4(D_test, m);

singular_values = svd(full(R.J_sol));
R.kappa = singular_values(1) / singular_values(end);
R.J_data = R.J_sol;
R.kappa_data = R.kappa;
R.rank_data = rank(full(R.J_data));

R.train_seconds = D_train.N * dt;
R.test_seconds = D_test.N * dt;

R = compute_rms_percent_of_range(R, D);
R = compute_zone_rms(R, D_test, m);

save('door/results/m3.mat', 'm');
save('door/results/R3.mat', 'R');

print_report('door/results/R3.mat', 'door/results/m3.mat');

end
