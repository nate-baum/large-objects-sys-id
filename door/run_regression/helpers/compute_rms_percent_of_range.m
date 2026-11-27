function R = compute_rms_percent_of_range(R, D)
% TODO: use D_test...
    
% get range of test data from full data set
signal_range = max(D.y(R.indices_test)) - min(D.y(R.indices_test));
R.signal_range = signal_range;

% compare the rms from test data to the test data range
R.rms_percent = 100 * R.rms_test / signal_range;

end
