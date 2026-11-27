function f = evaluate_f6(D, m)

% weights
w_bc = 0.5 * (1 + tanh((D.q1 - m.q_bc) / m.width_bc));
w_l = 0.5 * (1 + tanh((m.q_l - D.q1) / m.width_l));
w_s = 1 - w_l;

tau_b = zeros(size(D.q2_dot));

opening = D.q2_dot < 0;
closing = D.q2_dot > 0;

tau_b(opening) = w_bc(opening) .* m.b_bc .* D.q2_dot(opening);
tau_b(closing) = (w_s(closing) .* m.b_s + w_l(closing) .* m.b_l) .* D.q2_dot(closing);

f = m.Izz .* D.q1_ddot + m.b_v .* D.q1_dot + m.b_C .* sign(D.q1_dot) + D.nu .* tau_b;

end
