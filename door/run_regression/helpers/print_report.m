function print_report(results_file, model_file)
% Print a fitted door model report from saved result and model files.

addpath(fullfile(fileparts(mfilename('fullpath')), '..', '..', '..', 'utils', 'log'));
load(results_file, 'R');
load(model_file, 'm');

log_msg('print_report', 'q_bc = %.1f deg   q_l = %.1f deg   width_bc = %.1f deg   width_l = %.1f deg', ...
    rad2deg(m.q_bc), rad2deg(m.q_l), rad2deg(m.width_bc), rad2deg(m.width_l));

log_msg('print_report', '');
log_msg('print_report', '=== PER-ZONE TEST RMS ===');
log_msg('print_report', '%-12s %10s %14s', 'Zone', 'N pts', 'RMS (Nm)');
log_msg('print_report', '%-12s %10d %14.4f', 'opening', R.opening_count, R.opening_rms);
log_msg('print_report', '%-12s %10d %14.4f', 'backcheck', R.backcheck_count, R.backcheck_rms);
log_msg('print_report', '%-12s %10d %14.4f', 'sweep', R.sweep_count, R.sweep_rms);
log_msg('print_report', '%-12s %10d %14.4f', 'latch', R.latch_count, R.latch_rms);

log_msg('print_report', '');
log_msg('print_report', 'Damping model: %s', R.damping_model);
log_msg('print_report', 'Spring model: %s', R.spring_model);

log_msg('print_report', '');
log_msg('print_report', 'Inertial');
log_msg('print_report', '%-6s %-10s %10.4f', 'Izz', '[kg m^2]', m.Izz);

log_msg('print_report', '');
log_msg('print_report', 'Damping');
if isfield(m, 'b_bc')
    log_msg('print_report', '%-6s %-10s %10.4f', 'b_bc', '[Nm s/rad]', m.b_bc);
    log_msg('print_report', '%-6s %-10s %10.4f', 'b_s', '[Nm s/rad]', m.b_s);
    log_msg('print_report', '%-6s %-10s %10.4f', 'b_l', '[Nm s/rad]', m.b_l);
else
    log_msg('print_report', '%-6s %-10s %10.4f', 'b_d', '[Nm s/rad]', m.b_d);
end

log_msg('print_report', '');
log_msg('print_report', 'Friction');
log_msg('print_report', '%-6s %-10s %10.4f', 'b_v', '[Nm s/rad]', m.b_v);
log_msg('print_report', '%-6s %-10s %10.4f', 'b_C', '[Nm]', m.b_C);

log_msg('print_report', '');
log_msg('print_report', 'Regression');
log_msg('print_report', '%-6s %-10s %10s', 'Train', '[sec]', sprintf('%.0f', R.train_seconds));
log_msg('print_report', '%-6s %-10s %10s', 'Test', '[sec]', sprintf('%.0f', R.test_seconds));
log_msg('print_report', '%-6s %-10s %10s', 'kappa', '[-]', sprintf('%.1f', R.kappa));
log_msg('print_report', '%-6s %-10s %10s', 'k_data', '[-]', sprintf('%.1f', R.kappa_data));
log_msg('print_report', '%-6s %-10s %10d', 'rank', '[-]', R.rank_data);

log_msg('print_report', '');
log_msg('print_report', 'RMS residuals - %% is percent of signal range');
log_msg('print_report', '%-6s %-10s %10.4f', 'n_z', '[Nm]', R.rms_test);
log_msg('print_report', '%-6s %-10s %10.1f', '', '[%]', R.rms_percent);
end
