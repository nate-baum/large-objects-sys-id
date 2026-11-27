function nu = estimate_nu(q1, m, h)
% Estimate nu = dq2/dq1 from the four-bar mapping.
% Basically (f(t + h) - f(t - h))/(2*h)

gamma_plus = freudenstein(q1 + h, m);
gamma_minus = freudenstein(q1 - h, m);

q2_plus = pi - (q1 + h) + gamma_plus;
q2_minus = pi - (q1 - h) + gamma_minus;

nu = (q2_plus - q2_minus) ./ (2 * h);
end
