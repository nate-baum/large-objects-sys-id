function f = evaluate_f(d, k, phi, bv, bc, b_psi)

    wC = [0; 0; 0; 0; 0; -b_psi * d.psidot(k)];
    
     wA = (-bv * d.omega_w(k) - bc * sign(d.omega_w(k))) * [zeros(3, 1); 
                                                            [0;0;1]];
    
      f = d.W_B_C(:, :, k) * d.A(:, :, k) * phi - wC - d.W_B_C(:, :, k) * wA;

end
