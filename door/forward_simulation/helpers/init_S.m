function S = init_S(tau_ext, dt, q1_m, q1_dot_m, t0, t)

    S.t0    = t0;
    S.t     = t;
    S.dt    = dt;

    % driving input
    S.tau_ext = tau_ext;

    % measured
    S.q1_m      = q1_m;
    S.q1_dot_m  = q1_dot_m;
    
    S.N = length(S.tau_ext);
    
    % preallocate stuff
    S.q1            = zeros(1, S.N);
    S.q1_dot        = zeros(1, S.N);
    S.q1_error      = zeros(1, S.N);
    S.q1_dot_error  = zeros(1, S.N);
    
    % initial conditions
    S.q1(1)     = S.q1_m(1);
    S.q1_dot(1) = S.q1_dot_m(1);

end
