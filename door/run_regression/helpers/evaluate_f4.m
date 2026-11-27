function f = evaluate_f4(D, m)
f = m.Izz .* D.q1_ddot + m.b_d .* D.nu .* D.q2_dot +  m.b_v .* D.q1_dot + m.b_C .* sign(D.q1_dot);
end
