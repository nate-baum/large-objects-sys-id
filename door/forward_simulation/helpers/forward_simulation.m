function S = forward_simulation(m, S)

d = struct();

for i = 1:S.N - 1

    % build single state vector
    d.q1        = S.q1(i);
    d.q1_dot    = S.q1_dot(i);
    d.tau_ext   = S.tau_ext(i);

    % evaluate dynamics
    d.q1_ddot = door_dynamics(m, d);
    
    % semi-implicit integration
    d.q1_dot = d.q1_dot + d.q1_ddot * S.dt;
    d.q1     = d.q1     + d.q1_dot * S.dt;
    
    % store the things
    S.q1(i + 1)     = d.q1;
    S.q1_dot(i + 1) = d.q1_dot;

end

% compute error over the entire forward simulation
S.q1_error      = S.q1 - S.q1_m;
S.q1_dot_error  = S.q1_dot - S.q1_dot_m;

end
