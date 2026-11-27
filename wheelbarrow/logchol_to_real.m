function [phi, bv, bc, b_psi] = logchol_to_real(x, m_known)
    
    theta_m = x(1:9);
    theta_f = x(10:12);
    
    alpha = 0.5 * log(m_known / (theta_m(7) ^ 2 + theta_m(8) ^ 2 + theta_m(9) ^ 2 + 1));
    
    phi = theta_to_phi([alpha; theta_m]);
    
    bv    = exp(theta_f(1));
    bc    = exp(theta_f(2));
    b_psi = exp(theta_f(3));
end
