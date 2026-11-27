function tau_s_hat = evaluate_spring(D, m)

if isfield(m, 'c3')
    tau_s_hat = m.c3 .* D.q2.^3 + m.c2 .* D.q2.^2 + m.c1 .* D.q2 + m.c0;
else
    tau_s_hat = m.c1 .* D.q2 + m.c0;
end

end
