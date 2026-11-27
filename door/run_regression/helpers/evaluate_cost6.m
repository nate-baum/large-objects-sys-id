function res = evaluate_cost6(x, D, m)
% use model, compute residual

m = update_m6(m, x);
res = D.y - evaluate_f6(D, m);

end
