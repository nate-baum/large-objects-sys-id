function res = evaluate_cost4(x, D, m)
% use model, compute residual

m = update_m4(m, x);
res = D.y - evaluate_f4(D, m);

end
