function q1_ddot = door_dynamics(m, d)

gamma = freudenstein(d.q1, m);
q2 = pi - d.q1 + gamma;

h = 1e-6;
nu = estimate_nu(d.q1, m, h);

q2_dot = nu * d.q1_dot;

if isfield(m, 'c3')
    % cubic spring model
    tau_s = m.c3 * q2^3 + m.c2 * q2^2 + m.c1 * q2 + m.c0;
else
    % linear spring model
    tau_s = m.c1 * q2 + m.c0;
end

if isfield(m, 'b_bc')
    % use zoned damping model
    if q2_dot < 0

        w_bc = 0.5 * (1 + tanh((d.q1 - m.q_bc) / m.width_bc));
        tau_b = w_bc * m.b_bc * q2_dot;
    
    elseif q2_dot > 0
    
        w_l = 0.5 * (1 + tanh((m.q_l - d.q1) / m.width_l));
        w_s = 1 - w_l;
        tau_b = (w_s * m.b_s + w_l * m.b_l) * q2_dot;
    
    else
    
        tau_b = 0;
    
    end
    
else
    % use constant damping model
    tau_b = m.b_d * q2_dot;
end

q1_ddot = (d.tau_ext + nu * tau_s - m.b_v * d.q1_dot - m.b_C * sign(d.q1_dot) - nu * tau_b) / m.Izz;

end
