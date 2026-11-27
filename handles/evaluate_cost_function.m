function [res, J] = evaluate_cost_function(x, d, x_prior, lambda)
    res = compute_residuals(x, d, x_prior, lambda);

    if nargout > 1
        J = compute_jacobian(x, d, lambda);
    end

end
