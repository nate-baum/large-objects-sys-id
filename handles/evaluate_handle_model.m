function R = evaluate_handle_model(data, indices_test, phi_model, bias_model)
%EVALUATE_HANDLE_MODEL Build the common held-out handle result.
%   The returned struct is the single source for test-set plotted data used
%   by both evaluate_model.m and run_regression.m.

D_test = get_data_selection(data, indices_test);

R.t = reshape(D_test.t - D_test.t(1), [], 1);
R.w_measured = reshape(D_test.w, 6, D_test.N);
R.w_predicted = reshape(D_test.A * phi_model, 6, D_test.N) + bias_model(:);
R.residual = R.w_measured - R.w_predicted;
R.rms_axes = sqrt(mean(R.residual .^ 2, 2));
R.signal_range = max(R.w_measured, [], 2) - min(R.w_measured, [], 2);
R.rms_percent = 100 * R.rms_axes ./ R.signal_range;
R.phi_model = phi_model;
R.bias_model = bias_model(:);
R.indices_test = indices_test;
R.dt = data.dt;
end
