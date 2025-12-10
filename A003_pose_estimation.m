% This script includes three Riccati-based observers for pose estimation:
% - Multiple Bearing Observer
% - Double Bearing Observer
% - Single Bearing Observer

%%% List of Inputs
% - a_B_imu: Accelerations in the body frame from IMU (Nx3 matrix)
% - w_imu: Angular velocities from IMU (Nx3 matrix)
% - e_I_1, e_I_2, e_I_3 : unit vector in the inertial frame
% - p_land_1_I, p_land_2_I, p_land_3_I, p_land_4_I, p_land_5_I: Landmark positions in the inertial frame.
% - eta_B_cam_1, eta_B_cam_2, eta_B_cam_3, eta_B_cam_4, eta_B_cam_5: Downsampled bearing measurements.
% - m_B_mag: Magnetometer measurements (3xN matrix)
% - m_I: Magnetic field vector in the inertial frame (3x1 vector)
% - time_imu: Timestamps for IMU data (1xN vector)
% - time_camera: Timestamps for camera data (1xM vector)
% - time_magnetometer: Timestamps for magnetometer data (1xP vector)
% - dt_imu: Time step for IMU (scalar)
% - dt_camera: Time step for camera (scalar)
% - dt_magnetometer: Time step for magnetometer (scalar)

%%% List of Outputs
%   - p_I_hat1: Estimated positions in the inertial frame (3xN matrix) for Multiple Bearing Observer
%   - v_I_hat1: Estimated velocities in the inertial frame (3xN matrix) for Multiple Bearing Observer
%   - R_hat1: Estimated rotation matrices (3x3xN array) for Multiple Bearing Observer
%   - p_I_hat2: Estimated positions in the inertial frame (3xN matrix) for Double Bearing Observer
%   - v_I_hat2: Estimated velocities in the inertial frame (3xN matrix) for Double Bearing Observer
%   - R_hat2: Estimated rotation matrices (3x3xN array) for Double Bearing Observer
%   - p_I_hat3: Estimated positions in the inertial frame (3xN matrix) for Single Bearing Observer
%   - v_I_hat3: Estimated velocities in the inertial frame (3xN matrix) for Single Bearing Observer
%   - R_hat3: Estimated rotation matrices (3x3xN array) for Single Bearing Observer
%%% Error Metrics Outputs
%   - Error_position1: Position estimation error for Multiple Bearing Observer (1xN vector)
%   - Error_velocity1: Velocity estimation error for Multiple Bearing Observer (1xN vector)
%   - Error_attitude1: Attitude estimation error for Multiple Bearing Observer (1xN vector)
%   - Sum_error_auxilary_state1: Sum of auxiliary state estimation errors for Multiple Bearing Observer (scalar)

%   - Error_position2: Position estimation error for Double Bearing Observer (1xN vector)
%   - Error_velocity2: Velocity estimation error for Double Bearing Observer (1xN vector)
%   - Error_attitude2: Attitude estimation error for Double Bearing Observer (1xN vector)
%   - Sum_error_auxilary_state2: Sum of auxiliary state estimation errors for Double Bearing Observer (scalar)

%   - Error_position3: Position estimation error for Single Bearing Observer (1xN vector)
%   - Error_velocity3: Velocity estimation error for Single Bearing Observer (1xN vector)
%   - Error_attitude3: Attitude estimation error for Single Bearing Observer (1xN vector)
%   - Sum_error_auxilary_state3: Sum of auxiliary state estimation errors for Single Bearing Observer (scalar)
clc;
display('_______________________________________________________________')
display('---> I estimate the position and orientation...')
display('_______________________________________________________________')

%%% Observer parameters
% Multiple Bearings observer :

% ============================================================================
% NEW INITIALIZATION - PHYSICALLY MOTIVATED (START)
% ============================================================================

% Noise parameters from sensor specifications
n_w_var = [0.001, 0.001, 0.001];   % Gyroscope variance (rad²/s²)
n_a_var = [0.01, 0.01, 0.01];      % Accelerometer variance (m²/s⁴)
bearing_var = 0.001;                % Bearing measurement variance
mag_var = [0.01, 0.01, 0.1];       % Magnetometer variance (z-axis higher)

% ============================================================================
% FREQUENCY-ADAPTIVE SCALING (Camera Rate Compensation)
% ============================================================================
% Key insight: Lower camera rates need different tuning to maintain convergence
% - Q should scale with measurement interval (longer gaps -> more valuable measurements)
% - P should be larger initially to trust measurements more
% - V should be reduced to trust IMU integration more between sparse updates

dt_ratio_camera = dt_camera / dt_imu;          % IMU steps per camera measurement
camera_rate_factor = 200 / frequency_camera;   % Baseline 200 Hz reference

% For low camera rates (< 150 Hz), scale parameters adaptively
if frequency_camera < 150
    P_scale = camera_rate_factor;              % Increase initial uncertainty
    V_scale_factor = 1.0 / camera_rate_factor; % Reduce process noise (trust model more)
else
    P_scale = 1.0;                             % Standard scaling
    V_scale_factor = 1.0;
end

% Double Bearing (DB) Observer
% State: [p_I(3); v_I(3); e_B_3(3); p_land_2_B(3)]
P2{1} = diag([10*P_scale, 10*P_scale, 10*P_scale, ...       % Position uncertainty (m²)
              1*P_scale, 1*P_scale, 1*P_scale, ...           % Velocity uncertainty (m²/s²)
              0.5*P_scale, 0.5*P_scale, 0.5*P_scale, ...     % e_B_3 direction uncertainty
              25*P_scale, 25*P_scale, 25*P_scale]);          % p_land_2_B uncertainty (m²)

% Frequency-adaptive Q: Scale with measurement interval
% Rationale: Longer gaps between measurements -> measurements more valuable -> lower Q
Q2 = bearing_var * sqrt(dt_ratio_camera) * eye(6);         % 2 bearing measurements, 3D each

V2 = V_scale_factor * diag([n_a_var(1)*dt_imu^2, n_a_var(2)*dt_imu^2, n_a_var(3)*dt_imu^2, ...  % Position
           n_a_var(1)*dt_imu,   n_a_var(2)*dt_imu,   n_a_var(3)*dt_imu, ...    % Velocity
           n_w_var(1)*dt_imu,   n_w_var(2)*dt_imu,   n_w_var(3)*dt_imu, ...    % e_B_3
           0.0001, 0.0001, 0.0001]);                                             % p_land_2_B (nearly constant)

% Single Bearing (SB) Observer
% State: [p_I(3); v_I(3); e_B_3(3); m_B(3)]
P3{1} = diag([10*P_scale, 10*P_scale, 10*P_scale, ...       % Position uncertainty (m²)
              1*P_scale, 1*P_scale, 1*P_scale, ...           % Velocity uncertainty (m²/s²)
              0.5*P_scale, 0.5*P_scale, 0.5*P_scale, ...     % e_B_3 direction uncertainty
              0.1*P_scale, 0.1*P_scale, 0.5*P_scale]);       % m_B magnetic field uncertainty

Q3_mag = diag(mag_var);                                      % Magnetometer noise (anisotropic)
Q3_cam = bearing_var * sqrt(dt_ratio_camera) * eye(3);      % Single bearing measurement (frequency-adaptive)

V3 = V_scale_factor * diag([n_a_var(1)*dt_imu^2, n_a_var(2)*dt_imu^2, n_a_var(3)*dt_imu^2, ...  % Position
           n_a_var(1)*dt_imu,   n_a_var(2)*dt_imu,   n_a_var(3)*dt_imu, ...    % Velocity
           n_w_var(1)*dt_imu,   n_w_var(2)*dt_imu,   n_w_var(3)*dt_imu, ...    % e_B_3
           0.0001, 0.0001, 0.001]);                                              % m_B (nearly constant, z higher)

% Display adaptation info
fprintf('Camera Rate: %d Hz (dt = %.4f s)\n', frequency_camera, dt_camera);
fprintf('Adaptive Scaling: P_scale = %.2f, V_scale = %.2f\n', P_scale, V_scale_factor);
fprintf('Initial trace(P2) = %.2f, Initial trace(P3) = %.2f\n', trace(P2{1}), trace(P3{1}));

% ============================================================================
% NEW INITIALIZATION - PHYSICALLY MOTIVATED (END)
% ============================================================================

%%% Initial conditions
% ============================================================================
% NEW INITIALIZATION - PHYSICALLY MOTIVATED (START)
% ============================================================================
q           = [1;0;0;0];

% Better initial guesses (adjust based on your scenario)
p_init = [0; 0; 0];              % Start at origin or use prior info
v_init = [0; 0; 0];              % Assume initially at rest
e_B_3_init = [0; 0; 1];          % Vertical direction guess
e_B_3_init = e_B_3_init / norm(e_B_3_init);  % Ensure unit vector

% DB Observer - use known landmark position as initial guess
p_land_2_B_init = p_land_2_I;
x2              = [p_init; v_init; e_B_3_init; p_land_2_B_init];
XX2             = [x2];
p_I_hat2        = [x2(1:3)];
v_I_hat2        = [x2(4:6)];
e_B_3_hat2      = [x2(7:9)];
p_land_2_B_hat2 = [x2(10:12)];
R_hat2          = cell(1,1);
R_hat2{1}       = eye(3);

% SB Observer - use known magnetic field as initial guess
m_B_init = m_I;
x3              = [p_init; v_init; e_B_3_init; m_B_init];
XX3             = [x3];
p_I_hat3        = [x3(1:3)];
v_I_hat3        = [x3(4:6)];
e_B_3_hat3      = [x3(7:9)];
m_B_hat3        = [x3(10:12)];
R_hat3          = cell(1,1);
R_hat3{1}       = eye(3);

% ============================================================================
% NEW INITIALIZATION - PHYSICALLY MOTIVATED (END)
% ============================================================================


% define R_bar matrix in Martin 2017, becareful cross(v1,v2) shouldn't be 0

R_bar2 = ALLFUNCS.define_R_Martin(e_I_3,p_land_2_I,e_I_3,p_land_2_I);
R_bar3 = ALLFUNCS.define_R_Martin(e_I_3,m_I,e_I_3,m_I);

% Matrices for exact discretization

A_bar2                 =  [ zeros(3)      eye(3)       zeros(3)       zeros(3);
                            zeros(3)      zeros(3)     9.81*eye(3)    zeros(3); 
                            zeros(3)      zeros(3)     zeros(3)       zeros(3);
                            zeros(3)      zeros(3)     zeros(3)       zeros(3)];
Exp_A_bar2             =  eye(12)+A_bar2*dt_imu+A_bar2^2*dt_imu^2/2;
Integral_of_Exp_A_bar2 =  eye(12)*dt_imu+A_bar2*dt_imu^2/2+A_bar2^2*dt_imu^3/6;
B2                     = [zeros(3);eye(3);zeros(3);zeros(3)];

A_bar3                 =  [ zeros(3)      eye(3)       zeros(3)       zeros(3);
                            zeros(3)      zeros(3)     9.81*eye(3)    zeros(3); 
                            zeros(3)      zeros(3)     zeros(3)       zeros(3);
                            zeros(3)      zeros(3)     zeros(3)       zeros(3)];
Exp_A_bar3             =  eye(12)+A_bar3*dt_imu+A_bar3^2*dt_imu^2/2;
Integral_of_Exp_A_bar3 =  eye(12)*dt_imu+A_bar3*dt_imu^2/2+A_bar3^2*dt_imu^3/6;
B3                     = [zeros(3);eye(3);zeros(3);zeros(3)];

% start the estimation procedure
i     = 0;
i_cam = 1;
i_mag = 1;
distemp = 0;

% Track trace(P) for convergence analysis
trace_P2 = zeros(1, length(time_imu)+1);
trace_P3 = zeros(1, length(time_imu)+1);
trace_P2(1) = trace(P2{1});
trace_P3(1) = trace(P3{1});

% start the estimation procedure
tic;  % Start timer
for i_imu=1:length(time_imu)
 
    if (mod(floor(100*i_imu/length(time_imu)),10)==0)&&(floor(100*i_imu/length(time_imu))>distemp)
         clc
         display('_______________________________________________________________')
         display('---> I estimate the position and orientation...')
         disp(['____________Complete ' num2str(floor(100*i_imu/length(time_imu))) '%' '_____________________'])
         distemp = floor(100*i_imu/length(time_imu));
    end

    % Computation of pseudo attitude used only for discretization
    T_w         = [0                               -w_B_imu(:,i_imu)'
                  w_B_imu(:,i_imu)                -ALLFUNCS.skew(w_B_imu(:,i_imu))];
    q           = [q (cos(0.5*norm(w_B_imu(:,i_imu))*dt_imu)*eye(4)+dt_imu/2*ALLFUNCS.sincc(0.5*norm(w_B_imu(:,i_imu))*dt_imu)*T_w)*q(:,end)];
    Lambda      = quat2rotm(q(:,end-1)'); 
    Lambda_plus = quat2rotm(q(:,end)');


    T2          = blkdiag(Lambda',Lambda',Lambda',Lambda');
    T_plus2     = blkdiag(Lambda_plus',Lambda_plus',Lambda_plus',Lambda_plus');

    T3          = blkdiag(Lambda',Lambda',Lambda',Lambda');
    T_plus3     = blkdiag(Lambda_plus',Lambda_plus',Lambda_plus',Lambda_plus');


    
    % Exact discreet matrices


    A_dis2      = T_plus2*Exp_A_bar2*T2';
    B_dis2      = T_plus2*Integral_of_Exp_A_bar2*T2'*B2;

    A_dis3      = T_plus3*Exp_A_bar3*T3';
    B_dis3      = T_plus3*Integral_of_Exp_A_bar3*T3'*B3;
  
   
   
    % Prediction step


    x2          = A_dis2*x2+B_dis2*a_B_imu(:,i_imu);
    P2{i_imu+1} = A_dis2*P2{i_imu}*A_dis2'+V2;

    x3          = A_dis3*x3+B_dis3*a_B_imu(:,i_imu);
    P3{i_imu+1} = A_dis3*P3{i_imu}*A_dis3'+V3;



    % Enforcing the symetry of P
  
    P2{i_imu+1} = 1/2*(P2{i_imu+1}+P2{i_imu+1}');
    P3{i_imu+1} = 1/2*(P3{i_imu+1}+P3{i_imu+1}');
   
    % Update if new measurement arrive
    if time_imu(i_imu)>=time_magnetometer(i_mag)  &&  i_mag < length(time_magnetometer)
        
        C3          = [zeros(3) zeros(3) zeros(3) eye(3)];
        K3          = P3{i_imu+1}*C3'*inv(C3*P3{i_imu+1}*C3'+Q3_mag);
        x3          = x3+K3*(m_B_mag(:,i_mag)-C3*x3);
        P3{i_imu+1} = (eye(12)-K3*C3)*P3{i_imu+1};
        P3{i_imu+1} = 1/2*(P3{i_imu+1}+P3{i_imu+1}');
        
        i_mag=i_mag+1;
    end

    if time_imu(i_imu)>=time_camera(i_cam)  &&  i_cam < length(time_camera)

        % Compute the projection matrices related to the bearings
        Pi_eta_B_1  = (eye(3)-eta_B_cam_1(:,i_cam)*eta_B_cam_1(:,i_cam)');
        Pi_eta_B_2  = (eye(3)-eta_B_cam_2(:,i_cam)*eta_B_cam_2(:,i_cam)');
        Pi_eta_B_3  = (eye(3)-eta_B_cam_3(:,i_cam)*eta_B_cam_3(:,i_cam)');
        Pi_eta_B_4  = (eye(3)-eta_B_cam_4(:,i_cam)*eta_B_cam_4(:,i_cam)');
        Pi_eta_B_5  = (eye(3)-eta_B_cam_5(:,i_cam)*eta_B_cam_5(:,i_cam)');

        % Compute the output matrix        
      

        C2  = [Pi_eta_B_1      zeros(3)    zeros(3)     zeros(3);
               Pi_eta_B_2      zeros(3)    zeros(3)    -Pi_eta_B_2];

        C3  = [Pi_eta_B_1      zeros(3)    zeros(3)     zeros(3)];


        % compute tha gain K
   
        K2 = P2{i_imu+1}*C2'*inv(C2*P2{i_imu+1}*C2'+Q2);
        K3 = P3{i_imu+1}*C3'*inv(C3*P3{i_imu+1}*C3'+Q3_cam);
        
        % Correct the covariance prediction
       
        P2{i_imu+1}  = (eye(12)-K2*C2)*P2{i_imu+1};
        P3{i_imu+1}  = (eye(12)-K3*C3)*P3{i_imu+1};

        % Enforce the symmetry of P
       
        P2{i_imu+1}  = 1/2*(P2{i_imu+1}+P2{i_imu+1}');
        P3{i_imu+1}  = 1/2*(P3{i_imu+1}+P3{i_imu+1}');

        % Correct the estimaton using the measured data
       
        shifting_term        = [zeros(3,1); Pi_eta_B_2*R_imu{i_imu}'*p_land_1_I(:,i_cam)];
        x2                   = x2+K2*(zeros(6,1)-(C2*x2+shifting_term));
        x3                   = x3+K3*(zeros(3,1)-(C3*x3));


        i_cam = i_cam+1;
        
    end

    % save the new estimate in the estimate_vector

     G2     = -[ALLFUNCS.skew(x2(1:3)) zeros(3);ALLFUNCS.skew(x2(4:6)) -eye(3);...
                ALLFUNCS.skew(x2(7:9)) zeros(3);ALLFUNCS.skew(x2(10:12)) zeros(3)];
     G2_dis = T_plus2*Integral_of_Exp_A_bar2*T2'*G2;

     MM2    = blkdiag(Pi_eta_B_1,Pi_eta_B_2);

     V2     = G2_dis*diag([n_w.^2,n_a.^2])*G2_dis';%+0.00000001*eye(15);
       
    Q2     = MM2*kron(eye(2),diag(n_y.^2))*MM2'+0.01*eye(6);%ny^2*eye(3*5);%



     G3     = -[ALLFUNCS.skew(x3(1:3)) zeros(3);ALLFUNCS.skew(x3(4:6)) -eye(3);...
                ALLFUNCS.skew(x3(7:9)) zeros(3);ALLFUNCS.skew(x3(10:12)) zeros(3)];

     G3_dis = T_plus3*Integral_of_Exp_A_bar3*T3'*G3;

     MM3    = blkdiag(Pi_eta_B_1);
      
     V3     = G3_dis*diag([n_w.^2,n_a.^2])*G3_dis';%+0.000001*eye(12);
       
     Q3_cam     = MM3*kron(eye(1),diag(n_y.^2))*MM3'+0.01*eye(3);%ny^2*eye(3*5);%


     MM3_mag = eye(3);
     Q3_mag  = MM3_mag*kron(eye(1),diag(n_mag.^2))*MM3_mag'+0.01*eye(3);%ny^2*eye(3*5);%

    % Store trace(P) for convergence monitoring
    trace_P2(i_imu+1) = trace(P2{i_imu+1});
    trace_P3(i_imu+1) = trace(P3{i_imu+1});

    XX2=[XX2  x2];
    XX3=[XX3  x3];
    
    % Compute the estimate of auxilary state vectors in the body frame
  

    e_B_3_hat2      = [e_B_3_hat2      XX2(7:9,i_imu+1)];
    p_land_2_B_hat2 = [p_land_2_B_hat2 XX2(10:12,i_imu+1)];

    e_B_3_hat3      = [e_B_3_hat3 XX3(7:9,i_imu+1)];
    m_B_hat3        = [m_B_hat3   XX3(10:12,i_imu+1)];

    % Reconstruction of the attitude using Martin IFAC2017 
     
    R_hat2{i_imu+1} = [ALLFUNCS.define_R_Martin(e_B_3_hat2(:,i_imu+1),p_land_2_B_hat2(:,i_imu+1),e_I_3,p_land_2_I)*R_bar2']';
    R_hat3{i_imu+1} = [ALLFUNCS.define_R_Martin(e_B_3_hat3(:,i_imu+1),m_B_hat3(:,i_imu+1),e_I_3,m_I)*R_bar3']';

    % Correction : Compute the position and velocity in inertial frame
   

    p_I_hat2  = [p_I_hat2 R_hat2{i_imu+1}*XX2(1:3,i_imu+1)];
    v_I_hat2  = [v_I_hat2 R_hat2{i_imu+1}*XX2(4:6,i_imu+1)];

    p_I_hat3  = [p_I_hat3 R_hat3{i_imu+1}*XX3(1:3,i_imu+1)];
    v_I_hat3  = [v_I_hat3 R_hat3{i_imu+1}*XX3(4:6,i_imu+1)];
end

timeElapsed = toc;  % End timer and get elapsed time
fprintf('Time elapsed: %.5f seconds\n', timeElapsed);

%%% Readjust the size of the vectors
% Ground truth
p_I_imu        = p_I_imu(:,1:length(time_imu));
v_I_imu        = v_I_imu(:,1:length(time_imu));
e_B_1_imu      = e_B_1_imu(:,1:length(time_imu));
e_B_2_imu      = e_B_2_imu(:,1:length(time_imu));
e_B_3_imu      = e_B_3_imu(:,1:length(time_imu));
p_land_2_B_imu = p_land_2_B_imu(:,1:length(time_imu));
m_B_mag        = m_B_mag(:,1:length(time_magnetometer));


p_land_1_I_imu = ALLFUNCS.downsample_my_data(p_land_1_I,1/dt,frequency_imu)


% DB
p_I_hat2(:,2:end)        = p_I_hat2(:,2:end)  + p_land_1_I_imu(:,3:end);
p_I_hat2                 = p_I_hat2(:,1:length(time_imu));
v_I_hat2                 = v_I_hat2(:,1:length(time_imu));
e_B_3_hat2               = e_B_3_hat2(:,1:length(time_imu));
p_land_2_B_hat2          = p_land_2_B_hat2(:,1:length(time_imu));

% SB
p_I_hat3(:,2:end)    = p_I_hat3(:,2:end) + p_land_1_I_imu(:,3:end);
p_I_hat3             = p_I_hat3(:,1:length(time_imu));
v_I_hat3             = v_I_hat3(:,1:length(time_imu));
e_B_3_hat3           = e_B_3_hat3(:,1:length(time_imu));
m_B_hat3             = m_B_hat3(:,1:length(time_imu));




% DB
Error_position2 = ALLFUNCS.compute_the_norm_error_two_vectors(p_I_hat2,p_I_imu);
Error_velocity2 = ALLFUNCS.compute_the_norm_error_two_vectors(v_I_hat2,v_I_imu);
Error_attitude2 = ALLFUNCS.compute_the_error_two_matrices(R_imu,R_hat2,time_imu);
Sum_error_auxilary_state2  = ALLFUNCS.compute_the_norm_error_two_vectors(e_B_3_hat2,e_B_3_imu)+ ...
                             ALLFUNCS.compute_the_norm_error_two_vectors(p_land_2_B_hat2,p_land_2_B_imu);

% SB

Error_position3 = ALLFUNCS.compute_the_norm_error_two_vectors(p_I_hat3,p_I_imu);
Error_velocity3 = ALLFUNCS.compute_the_norm_error_two_vectors(v_I_hat3,v_I_imu);
Error_attitude3 = ALLFUNCS.compute_the_error_two_matrices(R_imu,R_hat3,time_imu);
Sum_error_auxilary_state3  = ALLFUNCS.compute_the_norm_error_two_vectors(e_B_3_hat3,e_B_3_imu);
                  



run('A004_visualization.m')