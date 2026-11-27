function [m, R] = compute_cubic_spring_fit(D_qs, m, R)
% fits polynomial to the quasistatic-thresholded data

c = polyfit(D_qs.q2, D_qs.tau_s, 3);

m.c3 = c(1);
m.c2 = c(2);
m.c1 = c(3);
m.c0 = c(4);

% sample some q2 values (for plotting)
R.q2_fit = linspace(min(D_qs.q2), max(D_qs.q2), 400);

% fit the model (for plotting)
R.tau_s_fit = evaluate_spring(struct('q2', R.q2_fit), m);

end
