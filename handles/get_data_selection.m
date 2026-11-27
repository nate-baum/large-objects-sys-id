function pre = get_data_selection(data, indices)

    pre = struct();
    pre.N = numel(indices);

    aa =  data.aa(:, indices);
    av =  data.av(:, indices);
    a  =  data.a(:, indices);
    f  = -data.w(1:3, indices);
    n  = -data.w(4:6, indices);

    A = zeros(6 * pre.N, 10);
    w = zeros(6 * pre.N, 1);

    for k = 1:pre.N
    
        idx   = (k-1)*6 + (1:6);
    
        Swdot = skew(aa(:,k));
        Sw    = skew(av(:,k));
        Lwdot = vectorize_inertia(aa(:,k));
        Lw    = vectorize_inertia(av(:,k));
        acc   = a(:,k);

        A(idx, :) = [         acc,  Swdot + Sw*Sw,      zeros(3,6);
                      zeros(3,1),      skew(-acc),  Lwdot + Sw*Lw];

        w(idx, 1) = [f(:,k); n(:,k)];
    
    end

    pre.A = A;
    pre.w = w;
    pre.G = repmat(diag(data.G), pre.N, 1);

    pre.t      = data.t(indices);
    pre.w_meas = data.w(:, indices);

end
