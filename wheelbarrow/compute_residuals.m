function res = compute_residuals(x, d, m_known, x_prior, lambda)

    N = d.N;

    [phi, bv, bc, b_psi] = logchol_to_real(x, m_known);

    res = zeros(3 * N, 1);

    for k = 1:N
        f = evaluate_f(d, k, phi, bv, bc, b_psi);
        
        rows = (3 * k - 2):(3 * k);
        res(rows) = d.C * d.G * (d.y(:, k) - f - d.b);
    end

    theta_m = x(1:9);
    theta_m_CAD = x_prior(1:9);
    
    damp = [lambda * (theta_m - theta_m_CAD); zeros(3, 1)];
    res = [res; damp];

end
