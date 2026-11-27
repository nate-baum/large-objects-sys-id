function res = compute_residuals(x, d, x_prior, lambda)

    theta  = x(1:10);
    b_bias = x(11:16);
    phi    = theta_to_phi(theta);

    r_data = d.G .* (d.w - d.A * phi - repmat(b_bias, d.N, 1));

    % DLS toward CAD prior (inertial only, not bias)
    damp = zeros(16, 1);
    damp(1:10) = lambda * (x(1:10) - x_prior(1:10));

    res = [r_data; damp];

end
