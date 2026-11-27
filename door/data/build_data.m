clear;
clc;
close all;

script_dir = fileparts(mfilename('fullpath'));
door_dir = fileparts(script_dir);
results_dir = fullfile(door_dir, 'results');
data_dir = script_dir;
if ~isfolder(results_dir)
    mkdir(results_dir);
end

addpath(fullfile(door_dir, '..', 'utils', 'vicon'));
addpath(fullfile(door_dir, '..', 'utils', 'load_cell'));
addpath(fullfile(door_dir, '..', 'utils', 'imu'));
addpath(fullfile(door_dir, '..', 'utils', 'log'));
addpath(fullfile(door_dir, '..', 'utils', 'filter'));
addpath(fullfile(door_dir, '..', 'utils', 'rigid_body'));

downsample        = 10;
start_offset      = 900;
n_samples         = 15400;
dt                = 0.01;
N                 = 15401;
VICON_start_index = 1058;
m_h     = 1.5310;
r_com_h = [-0.0007; -0.0015; 0.0260];

%============================================================================================
log_msg('build_data', 'Load VICON data');

win_vicon = 31;
deg_vicon = 4;

marker_data_s = load_VICON_raw(fullfile(data_dir, 'Trajectories.csv'));
marker_static_data_s = load_VICON_raw(fullfile(data_dir, 'Static.csv'));
VICON_dexes = (VICON_start_index + start_offset):(VICON_start_index + n_samples + start_offset);
marker_data = marker_data_s(:, :, VICON_dexes);

P_ref = make_static_reference(marker_static_data_s, 1, size(marker_static_data_s, 3));
align_dexes = [1,2,3,4,5,6,7,8,9,10,13,14,16,17,19,20];
aligned_marker_data = align_markers(marker_data, P_ref, align_dexes);

vicon_report(aligned_marker_data, marker_data, align_dexes);

%============================================================================================
log_msg('build_data', 'Load force/torque sensor data');

LC_start_index    = 2082;

[w_S_S, ~, t] = load_LC(fullfile(data_dir, 'exp1_021.mat'), ...
                    downsample, ...
                    LC_start_index, ...
                    start_offset, ...
                    n_samples);


%============================================================================================
log_msg('build_data', 'Load IMU sensor data');

IMU_start_index     = 787;
win_imu             = 101;   
deg_imu             = 4;

[aS_S, aaS_S, avS_S] = load_IMU(fullfile(data_dir, 'IMU_Door.csv'),...
                                        win_imu, ...
                                        deg_imu, ...
                                        downsample, ...
                                        IMU_start_index, ...
                                        start_offset, ...
                                        n_samples);


%============================================================================================
log_msg('build_data', 'World frames');

[R_S_W, r_WS_W] = compute_handle_frame_in_world(aligned_marker_data, [], 1, 2, 3);
[R_B_W, r_WB_W] = compute_body_frame_in_world(aligned_marker_data);


%============================================================================================
log_msg('build_data', 'handle wrench estimates');

w_S_hat = compute_handle_wrench_estimate(R_S_W, m_h, r_com_h);


%============================================================================================
log_msg('build_data', 'static preload');

static_preload_idx = 1:500;

b_S = compute_static_preload(w_S_S, w_S_hat, static_preload_idx);


%============================================================================================
log_msg('build_data', 'VICON-based dynamics');

D = struct();
D.N = N;
D.t = t;
D.q1 = zeros(1, N);
for k = 1:N
    x_hat = R_B_W(1:3, 1, k);
    D.q1(k) = atan2(x_hat(2), x_hat(1));
end

D.q1 = unwrap(D.q1);
D.q1 = D.q1 - D.q1(1);
D.q1 = -D.q1;

D.q1_dot = differentiate_and_sgolay(D.q1, 1, dt, win_vicon, deg_vicon);
D.q1_ddot = differentiate_and_sgolay(D.q1, 2, dt, win_vicon, deg_vicon);

% -------------------- select dynamic measurement type -------------------

% D.q1_dot = q1_dot_imu;
% D.q1_ddot = q1_ddot_imu;

%============================================================================================
log_msg('build_data', 'compute tau_ext');

R_S_B    = zeros(3,3,N);
r_BS_B   = zeros(3,N);
W_S_B    = zeros(6,6,N);
wrench_B = zeros(6,N);

for k = 1:N
    R_S_B(:,:,k)  = R_B_W(:,:,k)' * R_S_W(:,:,k);
    r_BS_B(:,k)   = R_B_W(:,:,k)' * (r_WS_W(:,k) - r_WB_W(:,k));
    W_S_B(:,:,k)  = wrench_transmission(R_S_B(:,:,k), r_BS_B(:,k));
    wrench_B(:,k) = W_S_B(:,:,k) * (w_S_S(:,k) - w_S_hat(:,k) - b_S);
end

D.tau_ext = wrench_B(6,:);


save(fullfile(results_dir, 'door_data.mat'), 'D');
log_msg('build_data', 'saved %s (%d samples)', fullfile(results_dir, 'door_data.mat'), N);


%%
% helper functions



function [R_B_W, r_WB_W] = compute_body_frame_in_world(aligned_marker_data)
    N = size(aligned_marker_data, 3);
    R_B_W  = zeros(3,3,N);
    r_WB_W = zeros(3,N);

    for k = 1:N
        h1 = squeeze(aligned_marker_data(13, :, k))';
        h2 = squeeze(aligned_marker_data(14, :, k))';
        h3 = squeeze(aligned_marker_data(16, :, k))';
        h4 = squeeze(aligned_marker_data(17, :, k))';
        h5 = squeeze(aligned_marker_data(19, :, k))';
        h6 = squeeze(aligned_marker_data(20, :, k))';

        hinge_pts = [h1'; h2'; h3'; h4'; h5'; h6'];
        mean_pt   = mean(hinge_pts, 1);
        [~, ~, V] = svd(hinge_pts - mean_pt, 0);
        z_hat     = V(:, 1);
        if z_hat(3) > 0
            z_hat = -z_hat;
        end

        O = mean_pt';

        % marker 11 is on the other side of the door...
        lc_pt = squeeze(aligned_marker_data(11, :, k))';
        x_raw = lc_pt - O;
        x_hat = x_raw - dot(x_raw, z_hat) * z_hat;
        x_hat = x_hat / norm(x_hat);
        y_hat = cross(z_hat, x_hat);
        y_hat = y_hat / norm(y_hat);

        R_B_W(:,:,k) = [x_hat, y_hat, z_hat];
        r_WB_W(:,k)  = O;
    end
end
