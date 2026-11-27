function R = evaluate_wheelbarrow_model(data, dt, indices_test, phi_model, bv, bc, bpsi)
%EVALUATE_WHEELBARROW_MODEL Build the common wheelbarrow test result.
%   This is the sole place where test-set kinematics, predicted wrenches,
%   residuals, and plotted series are assembled for both nominal and fitted
%   models.

data.t = (0:data.N - 1) * dt;
D_test = get_data_selection(data, indices_test);

% Plot and export time relative to the beginning of the held-out window.
R.t = reshape(D_test.t - D_test.t(1), [], 1);
R.x = reshape(D_test.r_WB_W(1, :), [], 1);
R.y = reshape(D_test.r_WB_W(2, :), [], 1);
R.theta = rad2deg(reshape(D_test.pitch, [], 1));
R.phi = rad2deg(reshape(D_test.roll, [], 1));
yaw = reshape(D_test.yaw, [], 1);
R.gamma = rad2deg(unwrap(yaw) - yaw(1));

R.w_measured = D_test.y;
R.w_predicted = zeros(6, D_test.N);
for k = 1:D_test.N
    R.w_predicted(:, k) = evaluate_f(D_test, k, phi_model, bv, bc, bpsi) + D_test.b;
end

R.residual = R.w_measured - R.w_predicted;
R.rms_axes = sqrt(mean(R.residual .^ 2, 2));
R.signal_range = max(R.w_measured, [], 2) - min(R.w_measured, [], 2);
R.rms_percent = 100 * R.rms_axes ./ R.signal_range;
R.phi_model = phi_model;
R.bv = bv;
R.bc = bc;
R.bpsi = bpsi;
R.indices_test = indices_test;
R.dt = dt;
end
