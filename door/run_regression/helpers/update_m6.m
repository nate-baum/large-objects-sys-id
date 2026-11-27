function m = update_m6(m, x)
m.Izz   = exp(x(1));
m.b_bc  = exp(x(2));
m.b_s   = exp(x(3));
m.b_l   = exp(x(4));
m.b_v   = exp(x(5));
m.b_C   = exp(x(6));
end
