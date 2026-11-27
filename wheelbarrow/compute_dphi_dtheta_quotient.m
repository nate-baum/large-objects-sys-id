function dphi_dd = compute_dphi_dtheta_quotient(phi, d1, d2, d3, s12, s23, s13, t1, t2, t3, m_known)

    D   = t1^2 + t2^2 + t3^2 + 1;
    mD  = m_known / D;      

    dn = [           0,            0,           0,        0,        0,       0,    2*t1,    2*t2,    2*t3
            exp(d1)*t1,            0,           0,        0,        0,       0, exp(d1),       0,       0
                     0,   exp(d2)*t2,           0,       t1,        0,       0,     s12, exp(d2),       0
                     0,            0,  exp(d3)*t3,        0,       t2,      t1,     s13,     s23, exp(d3)
                     0,  2*exp(d2)^2, 2*exp(d3)^2,    2*s12,    2*s23,   2*s13,       0,       0,       0
          -exp(d1)*s12,            0,           0, -exp(d1),        0,       0,       0,       0,       0
          -exp(d1)*s13,            0,           0,        0,        0, -exp(d1),      0,       0,       0
           2*exp(d1)^2,            0, 2*exp(d3)^2,        0,    2*s23,    2*s13,      0,       0,       0
                     0, -exp(d2)*s23,           0,     -s13, -exp(d2),     -s12,      0,       0,       0
           2*exp(d1)^2,  2*exp(d2)^2,           0,    2*s12,        0,        0,      0,       0,       0];

    dphi_dd = mD * dn;
    dphi_dd(:,7) = dphi_dd(:,7) - (2*t1/D) * phi;
    dphi_dd(:,8) = dphi_dd(:,8) - (2*t2/D) * phi;
    dphi_dd(:,9) = dphi_dd(:,9) - (2*t3/D) * phi;

end
