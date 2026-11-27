function [res, J] = evaluate_cost_function(x, pre, m_known, x_prior, lambda)
    res = compute_residuals(x, pre, m_known, x_prior, lambda);

    if nargout > 1
        J = compute_jacobian(x, pre, m_known, lambda);
    end

end
