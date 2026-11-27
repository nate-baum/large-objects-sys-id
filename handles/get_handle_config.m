function cfg = get_handle_config(handle_name)
%GET_HANDLE_CONFIG Select the saved data and fixed train/test recordings.

switch lower(char(handle_name))
    case {'wb', 'wheelbarrow'}
        cfg.label = 'Wheelbarrow Handle';
        cfg.data_file = 'wb_handle_data.mat';
        cfg.indices_train = 20387:46965;
        cfg.indices_test = 51066:66693;
    case {'door', 'door_handle'}
        cfg.label = 'Door Handle';
        cfg.data_file = 'door_handle_data.mat';
        cfg.indices_train = 2736:47446;
        cfg.indices_test = 47446:66936;
    otherwise
        error('Unknown handle_name: %s. Use ''wb'' or ''door''.', char(handle_name));
end
end
