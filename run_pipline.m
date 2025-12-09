% Run all MATLAB scripts in sequence
run('A001_generate_ground_truth_data.m');
run('A002_data_downsampling.m');
run('A003_pose_estimation.m');

% Display final errors for SB observer
fprintf('\n=== MATLAB SB Observer Final Errors ===\n');
fprintf('Position Error - Final: %.4f\n', Error_position3(end));
fprintf('Velocity Error - Final: %.4f\n', Error_velocity3(end));
fprintf('Attitude Error - Final: %.4f\n', Error_attitude3(end));

fprintf('\n=== MATLAB DB Observer Final Errors ===\n');
fprintf('Position Error - Final: %.4f\n', Error_position2(end));
fprintf('Attitude Error - Final: %.4f\n', Error_attitude2(end));