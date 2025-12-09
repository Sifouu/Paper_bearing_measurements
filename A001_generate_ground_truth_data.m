
% This script generates ground truth data for testing the bearing Riccati-based 
% observers under different measurement scenarios (MB, DB, and SB). It simulates 
% the inertial position, velocity, attitude, and related measurements.
%
% Inputs:
%   - /
%
% Outputs:
%   Ground truth :
%   - p_x_I, p_y_I, p_z_I: Inertial position components.
%   - v_x_I, v_y_I, v_z_I: Inertial linear velocity components.
%   - R: Cell array storing the true orientation matrix at each time step.
%   - p_land_2_B: Position of landmark 2 in the body frame.
%   - e_B_1, e_B_2, e_B_3: Auxiliary state vectors in the body frame.
%   Measurements :
%   - a_B: Acceleration in the body frame.
%   - w: Angular velocity in the body frame.
%   - m_B: Magnetic field in the body frame.
%   - eta_B_1, eta_B_2, eta_B_3, eta_B_4, eta_B_5: Bearing vectors to landmarks.
%   - p_land_1_I, p_land_2_I, p_land_3_I, p_land_4_I, p_land_5_I: Landmark positions in the inertial frame.
%   - m_I: Magnetic field in the inertial frame.



clc;
display('_______________________________________________________________')
display('---> I generate true position, velocity and attitude...')
display('_______________________________________________________________')
clear all;
close all;


% x, y and z components of the inertial position, inertial linear velocity
% inertial linear accelaration
p_x_I = [];    
p_y_I = [];    
p_z_I = [];    
v_x_I = [];   
v_y_I = [];    
v_z_I = [];   
a_x_I = [];    
a_y_I = [];   
a_z_I = [];    

% IMU data
a_B   = [];      % acceleration in body frame
w     = [];      % angular velocity in the body frame
m_B   = [];      % magnetic field in the body frame

% Constant inertial values
m_I   = [1/sqrt(2);0;1/sqrt(2)]; % magnetic field in the inertial frame, which is constant
g     = 9.81;    % gravity value

% Landmarks position in the inertial frame
p_land_1_I = [2; 0; 0]; 
p_land_2_I = [1; 0;0];
p_land_3_I = [0.5; 0; 0];
p_land_4_I = [0; 4; 0];
p_land_5_I = [0; 0;1];

% p_land_1_I = [2; 0; 0]; 
% p_land_2_I = [0; 4; 0];
% p_land_3_I = [0; 0; 0.5];
% p_land_4_I = [1; 0;0];
% p_land_5_I = [0; 0;1];

% time 
dt      = 0.001;                   % step time
t_final = 6;                       % final time
time    = [dt:dt:t_final];               % time vector

% Simulation variables
wx      = cell(1,size(time,2));    % cell variable to store the angular velocity matrix  [w]x
R       = cell(1,size(time,2));    % cell variable to store true orientation matrix

% bearing in $\mathcal{B}$ to the i-th landmark
eta_B_1 = [];                     
eta_B_2 = [];                      
eta_B_3 = [];                     
eta_B_4 = [];                    
eta_B_5 = [];                      

% Initial conditions :
R{1}       =   expm([0     0   pi/2; ...
                     0     0   0; ...
                    -pi/2  0   0 ]);
wn_scale   = 10;                % to sacale the frequency of the position
m_B        = m_I;
p_land_2_B = p_land_2_I;
% Auxilary state vectors in the inertial frame and in the body frame,
% respectively.
e_I_1      = [1;0;0];
e_I_2      = [0;1;0];
e_I_3      = [0;0;1];
e_B_1      = [];
e_B_2      = [];
e_B_3      = [];
distemp    = 0;
q_real     = [];
% Ground truth data generation
bearing_covariance = 0*0.001;
noise_y = sqrt(bearing_covariance)*randn(1,length(time));
n_y = [sqrt(bearing_covariance),sqrt(bearing_covariance),sqrt(bearing_covariance)];
for i=1:1:length(time)
     if (mod(floor(100*i/length(time)),10)==0)&&(floor(100*i/length(time))>distemp)
         clc
         display('_______________________________________________________________')
         display('---> I generate true position, velocity and attitude...')
         disp(['____________Complete ' num2str(floor(100*i/length(time))) '%' '_____________________'])
         distemp = floor(100*i/length(time));
     end

    t=time(i);
    % Orientation using Rodriges' fromula    
    w     = [w     [sin(0.3*t) ;...
                    0.7*sin(0.2*t+pi);...
                    0.5*sin(0.1*t+pi/3)]]; 
    wx    = ALLFUNCS.skew(w(:,i));

      R{i+1} = R{i}*ALLFUNCS.Rexp(w(:,end)*dt);
    %q_real      = [q_real rotm2quat(R{i})'];
  
    % True position in the inertial frame
    p_x_I    = [p_x_I cos(wn_scale*t/2)];%4+2*
    p_y_I    = [p_y_I sin(wn_scale*t)/4];%4+2*
    p_z_I    = [p_z_I -sqrt(3)*sin(wn_scale*t)/4 ];%2-
    p_I(:,i) = [p_x_I(i); p_y_I(i); p_z_I(i)];

    % Bearing vectors in the body frame
    
   
    
    eta_B_1(:,i) = -(R{i}'*(p_I(:,i)-p_land_1_I(:,i))+noise_y(1,i))/norm(R{i}'*(p_I(:,i)-p_land_1_I(:,i))+noise_y(1,i));
    eta_B_2(:,i) = -(R{i}'*(p_I(:,i)-p_land_2_I)+noise_y(1,i))/norm(R{i}'*(p_I(:,i)-p_land_2_I)+noise_y(1,i));
    eta_B_3(:,i) = -(R{i}'*(p_I(:,i)-p_land_3_I)+noise_y(1,i))/norm(R{i}'*(p_I(:,i)-p_land_3_I)+noise_y(1,i));
    eta_B_4(:,i) = -(R{i}'*(p_I(:,i)-p_land_4_I)+noise_y(1,i))/norm(R{i}'*(p_I(:,i)-p_land_4_I)+noise_y(1,i));
    eta_B_5(:,i) = -(R{i}'*(p_I(:,i)-p_land_5_I)+noise_y(1,i))/norm(R{i}'*(p_I(:,i)-p_land_5_I)+noise_y(1,i));

    if i<length(time)
        p_land_1_I=[p_land_1_I p_land_1_I(:,i)+0.1*dt*[1;1;1]];
    end
    % True linear velocity in the inertial frame
    if i>1  % i>1 beacause v_x_I=v_y_I=v_z_I=[];
        v_x_I    = [v_x_I  (p_x_I(i)-p_x_I(i-1))/dt];
        v_y_I    = [v_y_I  (p_y_I(i)-p_y_I(i-1))/dt];
        v_z_I    = [v_z_I  (p_z_I(i)-p_z_I(i-1))/dt];
        v_I(:,i-1) = [v_x_I(i-1); v_y_I(i-1); v_z_I(i-1)];
    end
    
    %  True linear acceleration in the inertial and body frames
    if i>2
        a_x_I = [a_x_I  (v_x_I(i-1)-v_x_I(i-2))/dt];
        a_y_I = [a_y_I  (v_y_I(i-1)-v_y_I(i-2))/dt];
        a_z_I = [a_z_I  (v_z_I(i-1)-v_z_I(i-2))/dt-g];
        a_B   =[a_B R{i-2}'*[a_x_I(i-2); a_y_I(i-2); a_z_I(i-2)]]; 
    end

    % Auxilary state

    e_B_1 = [e_B_1 R{i}'*e_I_1];
    e_B_2 = [e_B_2 R{i}'*e_I_2];
    e_B_3 = [e_B_3 R{i}'*e_I_3];

    % Magnetic field in the body frame
    if i<length(time)
        m_B = [m_B m_B(:,i)-dt*wx*m_B(:,i)];
        p_land_2_B=[p_land_2_B p_land_2_B(:,i)-dt*wx*p_land_2_B(:,i)];
    end
   
    
end

