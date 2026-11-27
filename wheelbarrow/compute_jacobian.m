function J = compute_jacobian(x, d, m_known, lambda)
    
    N = d.N;
    J = zeros(3 * N, 12);
        
    [phi, bv, bc, b_psi] = logchol_to_real(x, m_known);

    dphi_dd = compute_dphi_dtheta_quotient(phi, x(1), x(2), x(3), x(4), x(5), x(6), x(7), x(8), x(9), m_known);

    for k = 1:N
        
        Jk_C = [d.W_B_C(:, :, k) * d.A(:, :, k) * dphi_dd, ...
                    d.W_B_C(:, :, k) * d.omega_w(k) * [zeros(3, 1); 0;0;1] * bv, ...
                    d.W_B_C(:, :, k) * sign(d.omega_w(k)) * [zeros(3, 1); 0;0;1] * bc, ...
                    [0; 0; 0; 0; 0; d.psidot(k)] * b_psi];


        rows = (3 * k - 2):(3 * k);
        J(rows, :) = -d.C * d.G * Jk_C;
    end

    J_damp = zeros(12, 12);
    J_damp(1:9, 1:9) = lambda * eye(9);
    J = [J; J_damp];
end
