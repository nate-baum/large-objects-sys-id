function D_spring = get_spring_experimental_data(D, R)

dexes = R.qs_start:R.qs_end;

D_spring = struct();

D_spring.q2     = D.q2(dexes);
D_spring.q1_dot = D.q1_dot(dexes);

% torque at closer
D_spring.tau_s  = -D.tau_ext(dexes) ./ D.nu(dexes);
end
