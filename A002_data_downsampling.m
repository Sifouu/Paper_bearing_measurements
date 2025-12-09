% This script downsamples sensor data to simulate different sensor frequencies 
% and adds noise to the measurements to test the robustness of the system. 
% The script also provides options to test the accuracy of the downsampling.
%
% Inputs:
%   - a_B: Acceleration in the body frame (from the ground truth data).
%   - w: Angular velocity in the body frame (from the ground truth data).
%   - eta_B_1, eta_B_2, eta_B_3, eta_B_4, eta_B_5: Bearing vectors to landmarks (from the ground truth data).
%   - p_land_2_B: Position of landmark 2 in the body frame (from the ground truth data).
%   - p_I: Inertial position data (from the ground truth data).
%   - v_I: Inertial velocity data (from the ground truth data).
%   - e_B_1, e_B_2, e_B_3: Auxiliary state vectors in the body frame (from the ground truth data).
%   - R: True orientation matrix (from the ground truth data).
%
% Outputs:
%   Measurements :
%       - a_B_imu: Downsampled acceleration data.
%       - w_B_imu: Downsampled angular velocity data.
%       - eta_B_cam_1, eta_B_cam_2, eta_B_cam_3, eta_B_cam_4, eta_B_cam_5: Downsampled bearing measurements.
%       - m_B_mag: Downsampled magnetic field data.
%   Downsampled Ground truth :
%       - p_land_2_B_imu: Downsampled position of landmark 2 in the body frame.
%       - p_I_imu, v_I_imu, e_B_1_imu, e_B_2_imu, e_B_3_imu, R_imu: Downsampled ground truth data.
%   Time parameters
%       - time_imu: Timestamps for IMU data (1xN vector)
%       - time_camera: Timestamps for camera data (1xM vector)
%       - time_magnetometer: Timestamps for magnetometer data (1xP vector)
%       - dt_imu: Time step for IMU (scalar)
%       - dt_camera: Time step for camera (scalar)
%       - dt_magnetometer: Time step for magnetometer (scalar)
clc;
display('_______________________________________________________________')
display('---> I downsample the data...')
display('_______________________________________________________________')
%%%%%%% Down sampling the sensor data
% IMU measurements
frequency_imu =  1000;
dt_imu        =  round(1/frequency_imu,3);
a_B_imu       = ALLFUNCS.downsample_my_data(a_B,1/dt,frequency_imu);
w_B_imu       = ALLFUNCS.downsample_my_data(w,1/dt,frequency_imu);
time_imu      = 0:dt_imu:(length(a_B_imu)-1)*dt_imu;

% Bearing measurements
frequency_camera =  1000;
dt_camera        =  1/frequency_camera;
eta_B_cam_1      = ALLFUNCS.downsample_my_data(eta_B_1,1/dt,frequency_camera);
eta_B_cam_2      = ALLFUNCS.downsample_my_data(eta_B_2,1/dt,frequency_camera);
eta_B_cam_3      = ALLFUNCS.downsample_my_data(eta_B_3,1/dt,frequency_camera);
eta_B_cam_4      = ALLFUNCS.downsample_my_data(eta_B_4,1/dt,frequency_camera);
eta_B_cam_5      = ALLFUNCS.downsample_my_data(eta_B_5,1/dt,frequency_camera);
p_land_2_B_imu   = ALLFUNCS.downsample_my_data(p_land_2_B,1/dt,frequency_imu); % for comparison only, so sampled using IMU frequency
time_camera      = 0:dt_camera:(length(eta_B_cam_1)-1)*dt_camera;

% Magnetometer measurements
frequency_magnetometer = 1000;
dt_magnetometer        = round(1/frequency_magnetometer,3);
m_B_mag                = ALLFUNCS.downsample_my_data(m_B,1/dt,frequency_magnetometer);
time_magnetometer      = 0:dt_magnetometer:(length(m_B_mag)-1)*dt_magnetometer;

% Ground truth downsampled data (useful for comparison)
p_I_imu       = ALLFUNCS.downsample_my_data(p_I,1/dt,frequency_imu);
v_I_imu       = ALLFUNCS.downsample_my_data(v_I,1/dt,frequency_imu);
e_B_1_imu     = ALLFUNCS.downsample_my_data(e_B_1,1/dt,frequency_imu);
e_B_2_imu     = ALLFUNCS.downsample_my_data(e_B_2,1/dt,frequency_imu);
e_B_3_imu     = ALLFUNCS.downsample_my_data(e_B_3,1/dt,frequency_imu);
R_imu         = ALLFUNCS.downsample_my_data(R,1/dt,frequency_imu); % Down sample the groun

% Add some noise to the sensors measurements
noisy_measurement = 1;
if noisy_measurement == 1
    n_a = diag([sqrt(0.01),sqrt(0.01),sqrt(0.01)]);
    n_w = diag([sqrt(0.001),sqrt(0.001),sqrt(0.001)]);
    n_mag = diag([sqrt(0.01),sqrt(0.01),sqrt(0.1)]);
    

    noise_a = mvnrnd([0; 0;0], n_a^2, length(a_B_imu))';
    noise_w = mvnrnd([0; 0;0], n_w^2, length(w_B_imu))';
    noise_mag = mvnrnd([0; 0;0], n_mag^2, length(m_B_mag))';
    
    a_B_imu       = a_B_imu + noise_a;    %0.1*randn(size(a_B_imu));
    w_B_imu       = w_B_imu + noise_w;    %0.1*randn(size(w_B_imu));
    m_B_mag       = m_B_mag + noise_mag;
    % % eta_B_cam_1   = eta_B_cam_1 + noise_y;  %0.001*randn(size(eta_B_cam_1));
    % % eta_B_cam_2   = eta_B_cam_2 + noise_y;  %0.001*randn(size(eta_B_cam_2));
    % % eta_B_cam_3   = eta_B_cam_3 + noise_y;  %0.001*randn(size(eta_B_cam_3));
    % % eta_B_cam_4   = eta_B_cam_4 + noise_y;  %0.001*randn(size(eta_B_cam_4));
    % % eta_B_cam_5   = eta_B_cam_5 + noise_y;  %0.001*randn(size(eta_B_cam_5));
    n_a = diag(n_a)';
    n_w = diag(n_w)';
    n_mag = diag(n_mag)';
 
end



% Optional: Test the accuracy of downsampling
test_the_sampling = 0;
if test_the_sampling == 1 
    close all;
    % Plot downsampled acceleration data
    figure(1)
    plot(time(1,1:size(a_B,2)),a_B)
    hold on
    plot(time_imu,a_B_imu,'*')
    legend('a_x','a_y','a_z','interpreter','latex')
    title('Linear acceleration downsampling test')

    % Plot downsampled angular velocity data
    figure(2)
    plot(time,w)
    hold on
    plot(time_imu,w_B_imu(:,1:length(time_imu)),'*')
    legend('w_x','w_y','w_z','interpreter','latex')
    title('angular velocity downsampling test')

    % Plot downsampled bearing vectors
    figure(3)
    plot(time,eta_B_1)
    hold on
    plot(time_camera,eta_B_cam_1,'*')
    legend('eta_B_x','eta_B_y','eta_B_z','interpreter','latex')
    title('bearing downsampling test')


    % Plot downsampled magnetic field data
    figure(4)
    plot(time,m_B)
    hold on
    plot(time_magnetometer,m_B_mag,'*')
    legend('m_B_x','m_B_y','m_B_z','interpreter','latex')
    title('magnetic field downsampling test')
end

