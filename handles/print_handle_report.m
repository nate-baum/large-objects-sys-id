function print_handle_report(tag, R, phi_model, bias_model)
%PRINT_HANDLE_REPORT Print common handle model and held-out residual metrics.

cx = phi_model(2) / phi_model(1);
cy = phi_model(3) / phi_model(1);
cz = phi_model(4) / phi_model(1);

log_msg(tag, 'Inertial');
log_msg(tag, '%-6s %-10s %10.4f', 'm', '[kg]', phi_model(1));
log_msg(tag, '%-6s %-10s %10.4f', 'c_x', '[m]', cx);
log_msg(tag, '%-6s %-10s %10.4f', 'c_y', '[m]', cy);
log_msg(tag, '%-6s %-10s %10.4f', 'c_z', '[m]', cz);
log_msg(tag, '%-6s %-10s %10.4f', 'Ixx', '[kg m^2]', phi_model(5));
log_msg(tag, '%-6s %-10s %10.4f', 'Iyy', '[kg m^2]', phi_model(8));
log_msg(tag, '%-6s %-10s %10.4f', 'Izz', '[kg m^2]', phi_model(10));
log_msg(tag, '%-6s %-10s %10.4f', 'Ixy', '[kg m^2]', phi_model(6));
log_msg(tag, '%-6s %-10s %10.4f', 'Ixz', '[kg m^2]', phi_model(7));
log_msg(tag, '%-6s %-10s %10.4f', 'Iyz', '[kg m^2]', phi_model(9));

log_msg(tag, 'Bias');
log_msg(tag, '  f_bias: [%.4f, %.4f, %.4f] N', bias_model(1), bias_model(2), bias_model(3));
log_msg(tag, '  n_bias: [%.4f, %.4f, %.4f] Nm', bias_model(4), bias_model(5), bias_model(6));

labels = {'f_x', 'f_y', 'f_z', 'n_x', 'n_y', 'n_z'};
units = {'N', 'N', 'N', 'Nm', 'Nm', 'Nm'};
log_msg(tag, 'RMS residuals - %% is percent of signal range');
for i = 1:6
    log_msg(tag, '%-6s %-10s %10.4f', labels{i}, ['[' units{i} ']'], R.rms_axes(i));
    log_msg(tag, '%-6s %-10s %10.1f', '', '[%]', R.rms_percent(i));
end
end
