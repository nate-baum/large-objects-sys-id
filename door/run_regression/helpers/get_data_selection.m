function D_selection = get_data_selection(D, indices)
D_selection = struct();

D_selection.N = length(indices);

D_selection.t       = D.t(indices);
D_selection.tau_ext = D.tau_ext(indices);
D_selection.q1      = D.q1(indices);
D_selection.q1_ddot = D.q1_ddot(indices);
D_selection.q1_dot  = D.q1_dot(indices);
D_selection.q2_dot  = D.q2_dot(indices);
D_selection.nu      = D.nu(indices);
D_selection.q2      = D.q2(indices);
D_selection.y       = D.y(indices);

end
