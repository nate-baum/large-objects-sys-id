function gamma = freudenstein(q1, m)
K1 = m.L4 / m.L1;
K4 = m.L4 / m.L2;
K5 = (m.L3^2 - m.L4^2 - m.L1^2 - m.L2^2) / (2 * m.L1 * m.L2);

D = (1 + K4) .* cos(q1) - K1 + K5;
E = -2 .* sin(q1);
F = K1 + (K4 - 1) .* cos(q1) + K5;

gamma = 2 .* atan((-E - sqrt( E.^2 - 4 .* D .* F)) ./ (2 .* D));

if any(~isreal(gamma), 'all')
    error('freudenstein.m');
end

end
