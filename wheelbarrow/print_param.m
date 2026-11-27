function print_param(name, unit, value, cad_value)
    log_msg('run_regression', '%-6s %-10s %10.4f', name, unit, value);
    log_msg('run_regression', '%-6s %-10s %10.4f', '', '', cad_value);
end
