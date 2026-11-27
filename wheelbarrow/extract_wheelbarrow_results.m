function [phi_final, bv, bc, bpsi] = extract_wheelbarrow_results(x_opt, m_known)

    t1 = x_opt(7);
    t2 = x_opt(8);
    t3 = x_opt(9);

    alpha = 0.5 * log(m_known / (t1 ^ 2 + t2 ^ 2 + t3 ^ 2 + 1));

    phi_final = theta_to_phi([alpha; x_opt(1:9)]);

    bv   = exp(x_opt(10));
    bc   = exp(x_opt(11));
    bpsi = exp(x_opt(12));

end
