% Export browser playback data using the repository's MATLAB Vicon pipeline.
clear; close all;
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'utils', 'vicon'));
addpath(fullfile(repo, 'utils', 'log'));
cd(repo);

source_rate = 100;
fps = 60;
start_offset = 1;
n_samples = 21200;
vicon_start_index = 1008;
static_ref_start = 20951;
static_ref_end = 21201;

[marker_data, marker_map] = load_VICON_raw('wheelbarrow/data/WB Trajectories.csv');
vicon_dexes = (vicon_start_index + start_offset):(vicon_start_index + start_offset + n_samples);
marker_data = marker_data(:, :, vicon_dexes);
P_ref = make_static_reference(marker_data, static_ref_start, static_ref_end);
[aligned_marker_data, T_align] = align_markers(marker_data, P_ref);

sample_indices = round(linspace(1, size(marker_data, 3), round((size(marker_data, 3)-1)*fps/source_rate)+1));
raw = marker_data(:, :, sample_indices);
aligned = aligned_marker_data(:, :, sample_indices);
body = compute_body_frame_in_world(aligned, marker_map);
[R_L_W, r_WL_W] = compute_handle_frame_in_world(aligned, marker_map, 'WBObject_WB_ID14', 'WBObject_WB_ID15', 'WBObject_WB_ID16');
[R_R_W, r_WR_W] = compute_handle_frame_in_world(aligned, marker_map, 'WBObject_WB_ID5', 'WBObject_WB_ID4', 'WBObject_WB_ID3');
R_M_W = zeros(size(R_L_W)); r_WM_W = 0.5 * (r_WL_W + r_WR_W);
for k = 1:size(R_M_W, 3)
    [u, ~, v] = svd(R_L_W(:, :, k) + R_R_W(:, :, k));
    R_M_W(:, :, k) = u * v';
    if det(R_M_W(:, :, k)) < 0
        u(:, 3) = -u(:, 3); R_M_W(:, :, k) = u * v';
    end
end
R_C_W = compute_contact_to_world_rotation(body.R_B_W);
r_WC_W = [body.r_WB_W(1, :); body.r_WB_W(2, :); zeros(1, size(body.r_WB_W, 2))];

payload.source = 'wheelbarrow/data/WB Trajectories.csv';
payload.markers = marker_map.Name';
payload.units = 'meters';
payload.sourceRate = source_rate;
payload.fps = fps;
payload.duration = (size(marker_data, 3)-1) / source_rate;
payload.rawFrames = permute(raw, [3 1 2]);
payload.alignedFrames = permute(aligned, [3 1 2]);
payload.frames = payload.alignedFrames;
payload.staticReference = P_ref';
payload.alignmentValid = all(reshape(isfinite(T_align), 16, []), 1);
payload.bodyFrames = cell(1, size(body.R_B_W, 3));
payload.leftLoadCellFrames = make_frame_payload(R_L_W, r_WL_W, 1:size(R_L_W, 3));
payload.rightLoadCellFrames = make_frame_payload(R_R_W, r_WR_W, 1:size(R_R_W, 3));
payload.averageLoadCellFrames = make_frame_payload(R_M_W, r_WM_W, 1:size(R_M_W, 3));
payload.contactFrames = make_frame_payload(R_C_W, r_WC_W, 1:size(R_C_W, 3));
for k = 1:size(body.R_B_W, 3)
    if all(isfinite(body.r_WB_W(:, k))) && all(isfinite(body.R_B_W(:, :, k)), 'all')
        payload.bodyFrames{k}.origin = body.r_WB_W(:, k)';
        payload.bodyFrames{k}.axes = body.R_B_W(:, :, k)';
    else
        payload.bodyFrames{k} = [];
    end
end

out_file = fullfile(repo, 'viewer', 'data', 'wheelbarrow.json');
fid = fopen(out_file, 'w');
fwrite(fid, jsonencode(payload), 'char');
fclose(fid);
fprintf('Wrote %s\n', out_file);

trajectory.frames = cell(1, numel(sample_indices));
S = [1 0 0; 0 0 1; 0 -1 0]; % Vicon Z-up to Three.js Y-up
for j = 1:numel(sample_indices)
    k = j;
    position_three = S * r_WM_W(:, k);
    rotation_three = S * R_M_W(:, :, k) * S';
    trajectory.frames{j}.time = (j - 1) / fps;
    trajectory.frames{j}.position = position_three';
    trajectory.frames{j}.quaternion = rotation_to_quaternion(rotation_three);
end
trajectory.fps = fps;
trajectory.duration = (numel(sample_indices) - 1) / fps;
trajectory.units = 'meters';
trajectory.sourceFrame = 'Vicon_Z_up';
trajectory.targetFrame = 'Three_Y_up';
trajectory.frame = 'averaged_left_right_load_cell';
trajectory_file = fullfile(repo, 'viewer', 'data', 'average_sensor_trajectory.json');
fid = fopen(trajectory_file, 'w');
fwrite(fid, jsonencode(trajectory), 'char');
fclose(fid);
fprintf('Wrote %s\n', trajectory_file);

function frames = make_frame_payload(R, origin, indices)
    frames = cell(1, numel(indices));
    for j = 1:numel(indices)
        k = indices(j);
        if all(isfinite(origin(:, k))) && all(isfinite(R(:, :, k)), 'all')
            frames{j}.origin = origin(:, k)';
            frames{j}.axes = R(:, :, k)';
        else
            frames{j} = [];
        end
    end
end

function q = rotation_to_quaternion(R)
    t = trace(R);
    if t > 0
        s = 2 * sqrt(t + 1);
        w = 0.25 * s; x = (R(3,2) - R(2,3)) / s; y = (R(1,3) - R(3,1)) / s; z = (R(2,1) - R(1,2)) / s;
    elseif R(1,1) > R(2,2) && R(1,1) > R(3,3)
        s = 2 * sqrt(1 + R(1,1) - R(2,2) - R(3,3));
        w = (R(3,2) - R(2,3)) / s; x = 0.25 * s; y = (R(1,2) + R(2,1)) / s; z = (R(1,3) + R(3,1)) / s;
    elseif R(2,2) > R(3,3)
        s = 2 * sqrt(1 + R(2,2) - R(1,1) - R(3,3));
        w = (R(1,3) - R(3,1)) / s; x = (R(1,2) + R(2,1)) / s; y = 0.25 * s; z = (R(2,3) + R(3,2)) / s;
    else
        s = 2 * sqrt(1 + R(3,3) - R(1,1) - R(2,2));
        w = (R(2,1) - R(1,2)) / s; x = (R(1,3) + R(3,1)) / s; y = (R(2,3) + R(3,2)) / s; z = 0.25 * s;
    end
    q = [x y z w];
end

function R_C_W = compute_contact_to_world_rotation(R_B_W)
    N = size(R_B_W, 3); R_C_W = zeros(3, 3, N); z_C_W = [0; 0; 1];
    for k = 1:N
        z_B_W = R_B_W(:, 3, k); y_C_W = z_B_W - (z_C_W' * z_B_W) * z_C_W; y_C_W = y_C_W / norm(y_C_W); x_C_W = cross(y_C_W, z_C_W); R_C_W(:, :, k) = [x_C_W, y_C_W, z_C_W];
    end
end

function body = compute_body_frame_in_world(aligned_marker_data, marker_map)
    p_1_W = get_marker(aligned_marker_data, marker_map, 'WBObject_WB_ID8');
    p_2_W = get_marker(aligned_marker_data, marker_map, 'WBObject_WB_ID11');
    p_a1_W = get_marker(aligned_marker_data, marker_map, 'WBObject_WB_ID9');
    p_a2_W = get_marker(aligned_marker_data, marker_map, 'WBObject_WB_ID6');
    p_b1_W = get_marker(aligned_marker_data, marker_map, 'WBObject_WB_ID10');
    p_b2_W = get_marker(aligned_marker_data, marker_map, 'WBObject_WB_ID13');
    N = size(p_1_W, 2); R_B_W = zeros(3, 3, N); r_WB_W = zeros(3, N);
    for k = 1:N
        z_raw = p_2_W(:, k) - p_1_W(:, k);
        y_raw = 0.5 * ((p_a2_W(:, k) - p_a1_W(:, k)) + (p_b2_W(:, k) - p_b1_W(:, k)));
        z_hat = z_raw / norm(z_raw); x_hat = cross(y_raw, z_hat); x_hat = x_hat / norm(x_hat); y_hat = cross(z_hat, x_hat);
        R_B_W(:, :, k) = [x_hat, y_hat, z_hat]; r_WB_W(:, k) = 0.5 * (p_1_W(:, k) + p_2_W(:, k));
    end
    body.R_B_W = R_B_W; body.r_WB_W = r_WB_W;
end
