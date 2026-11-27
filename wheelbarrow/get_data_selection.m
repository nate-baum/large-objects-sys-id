function pre = get_data_selection(data, indices)

    pre = struct();

    pre.N = length(indices);
    pre.C = data.C;
    pre.G = data.G;
    pre.b = data.b;
    pre.A = data.A(:, :, indices);
    pre.y = data.y(:, indices);
    pre.omega_w = data.omega_w(indices);
    pre.psidot = data.psidot(indices);
    pre.z_B_C = data.z_B_C(:, indices);
    pre.W_B_C = data.W_B_C(:, :, indices);
    if isfield(data, 't'),       pre.t = data.t(indices); end
    if isfield(data, 'r_WB_W'),  pre.r_WB_W = data.r_WB_W(:, indices); end
    if isfield(data, 'pitch'),   pre.pitch = data.pitch(indices); end
    if isfield(data, 'roll'),    pre.roll = data.roll(indices); end
    if isfield(data, 'yaw'),     pre.yaw = data.yaw(indices); end
end
