function [D_qs, R] = get_quasistatic_data(D_spring, R)

% get indices that meet quasistatic threshold from the spring experiment data
R.qs_indices = find(abs(D_spring.q1_dot) < R.vel_thresh);

D_qs = struct();

% store closer angle and tau_s
D_qs.q2     = D_spring.q2(R.qs_indices);
D_qs.tau_s  = D_spring.tau_s(R.qs_indices);

% NOTE: below is collecting data for the plot. It guarantees the opening data points are separated from the closing data points for visualization purposes.
% the actual spring model fits to both opening and closing data combined.

% collected by hand from the data set
opening_dexes = [696:777, 881:942, 1026:1110, 1190:1258, 1339:1402, ...
    1484:1554, 1640:1706, 1799:1857, 1953:2008, 2094:2171, ...
    2267:2323, 2408:2475, 2570:2621, 2704:2759, 2849:2883, ...
    2962:2998, 3146:3212, 3293:3329];
closing_dexes = [3573:3648, 3744:3783, 3856:3938, 4025:4101, ...
    4175:4244, 4328:4407, 4494:4562, 4658:4718, 4817:4881, ...
    4975:5073, 5154:5223, 5311:5384, 5453:5499, 5580:5640, ...
    5718:5752, 5819:5859, 5948:6023];

% get the indices that are quasistatic
opening_qs = abs(D_spring.q1_dot(opening_dexes)) < R.vel_thresh;
closing_qs = abs(D_spring.q1_dot(closing_dexes)) < R.vel_thresh;

% get the handpicked data that meets the threshold
opening_qs_dexes = opening_dexes(opening_qs);
closing_qs_dexes = closing_dexes(closing_qs);

D_qs.q2_opening     = D_spring.q2(opening_qs_dexes);
D_qs.tau_s_opening  = D_spring.tau_s(opening_qs_dexes);
D_qs.q2_closing     = D_spring.q2(closing_qs_dexes);
D_qs.tau_s_closing  = D_spring.tau_s(closing_qs_dexes);
end
