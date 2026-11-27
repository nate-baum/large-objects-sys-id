function R = compute_zone_rms(R, D_test, m)

% opening and less than backcheck
opening = (D_test.q1_dot > 0) & (D_test.q1 < m.q_bc);

% opening and greater than backcheck
backcheck = (D_test.q1_dot > 0) & (D_test.q1 >= m.q_bc);

% closing and greater than latch
sweep = (D_test.q1_dot < 0) & (D_test.q1 > m.q_l);

% closing and less than latch
latch = (D_test.q1_dot < 0) & (D_test.q1 <= m.q_l);

% count up the data points in each zone
R.opening_count   = sum(opening);
R.backcheck_count = sum(backcheck);
R.sweep_count     = sum(sweep);
R.latch_count     = sum(latch);

% rms of residuals per zone
R.opening_rms   = sqrt(mean(R.residual_test(opening).^2));
R.backcheck_rms = sqrt(mean(R.residual_test(backcheck).^2));
R.sweep_rms     = sqrt(mean(R.residual_test(sweep).^2));
R.latch_rms     = sqrt(mean(R.residual_test(latch).^2));
end
