function J = compute_jacobian(x, d, lambda)

    theta = x(1:10);

    J_inertial = d.A * compute_dphi_dtheta(theta);
    J_bias     = repmat(eye(6), d.N, 1);
    J_data     = -d.G .* [J_inertial, J_bias];

    J_damp = zeros(16, 16);
    J_damp(1:10, 1:10) = lambda * eye(10);

    J = [J_data; J_damp];

end
