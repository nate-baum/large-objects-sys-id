function m = update_m4(m, x)
m.Izz = exp(x(1));
m.b_d = exp(x(2));
m.b_v = exp(x(3));
m.b_C = exp(x(4));
end
