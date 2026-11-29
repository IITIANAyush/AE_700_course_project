% initialize the mav viewer
addpath('../../00. Tools/')

% initial conditions
MAV.pn0             =  0;                                       % initial North position
MAV.pe0             =  0;                                       % initial East position
MAV.pd0             = -200;                                     % initial Down position (negative altitude)
MAV.u0              = 35;                                       % initial velocity along body x-axis
MAV.v0              =  0;                                       % initial velocity along body y-axis
MAV.w0              =  0;                                       % initial velocity along body z-axis
MAV.phi0            =  0;                                       % initial roll angle
MAV.theta0          =  0;                                       % initial pitch angle
MAV.psi0            =  0;                                       % initial yaw angle
MAV.p0              =  0;                                       % initial body frame roll rate
MAV.q0              =  0;                                       % initial body frame pitch rate
MAV.r0              =  0;                                       % initial body frame yaw rate
   
%physical parameters of airframe
MAV.gravity         =  9.81;
MAV.mass            =  190.508;                                 % [kg]
MAV.Jx              =  47.225851249;                            % [kg/m^2]
MAV.Jy              =  90.94826888;                             % [kg/m^2]
MAV.Jz              =  111.47535283;                            % [kg/m^2]
MAV.Jxz             = -6.6462196492;                            % [kg/m^2]
MAV.S_wing          =  2.82611048;                              % [m^2]
MAV.b               =  5.15112;                                 % [m]
MAV.c               =  0.54864;                                 % [m]
MAV.rho             =  1.197;                                   % [kg/m^3]
MAV.e               =  0.9;
MAV.AR              =  MAV.b^2/MAV.S_wing;

% Gamma parameters from uavbook page 36
MAV.Gamma           =  MAV.Jx*MAV.Jz-MAV.Jxz^2;
MAV.Gamma1          =  (MAV.Jxz*(MAV.Jx-MAV.Jy+MAV.Jz))/MAV.Gamma;
MAV.Gamma2          =  (MAV.Jz*(MAV.Jz-MAV.Jy)+MAV.Jxz*MAV.Jxz)/MAV.Gamma;
MAV.Gamma3          =  MAV.Jz/MAV.Gamma;
MAV.Gamma4          =  MAV.Jxz/MAV.Gamma;
MAV.Gamma5          =  (MAV.Jz-MAV.Jx)/MAV.Jy;
MAV.Gamma6          =  MAV.Jxz/MAV.Jy;
MAV.Gamma7          =  (MAV.Jx*(MAV.Jx-MAV.Jy)+MAV.Jxz*MAV.Jxz)/MAV.Gamma;
MAV.Gamma8          =  MAV.Jx/MAV.Gamma;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% aerodynamic coefficients
MAV.C_L_0           =  0.385;
MAV.C_L_alpha       =  4.78;                                    % [/rad]
MAV.C_L_adot        =  2.42;                                    % [/rad]
MAV.C_L_q           =  8.05;                                    % [/rad]
MAV.C_L_delta_e     =  0.401;                                   % [/rad]

MAV.C_D_0           =  0.060;
MAV.C_D_alpha       =  0.430;                                   % [/rad]
MAV.C_D_q           =  0.0;                                     % [/rad]
MAV.C_D_delta_e     =  0.018;                                   % [/rad]

MAV.C_m_0           =  0.194;
MAV.C_m_alpha       = -2.12;                                    % [/rad]
MAV.C_m_adot        = -11.0;                                    % [/rad]
MAV.C_m_q           = -36.6;                                    % [/rad]
MAV.C_m_delta_e     =  -1.76;                                   % [/rad]

MAV.C_Y_0           =  0.0;
MAV.C_Y_beta        = -0.819;                                   % [/rad]
MAV.C_Y_p           =  0.0;                                     % [/rad]
MAV.C_Y_r           =  0.0;                                     % [/rad]
MAV.C_Y_delta_a     =  0.0;                                     % [/rad]
MAV.C_Y_delta_r     =  0.191;                                   % [/rad]

MAV.C_ell_0         =  0.0;
MAV.C_ell_beta      = -0.023;                                   % [/rad]
MAV.C_ell_p         = -0.450;                                   % [/rad]
MAV.C_ell_r         =  0.265;                                   % [/rad]
MAV.C_ell_delta_a   = -0.161;                                   % [/rad]
MAV.C_ell_delta_r   = -0.00229;                                 % [/rad]

MAV.C_n_0           =  0.0;
MAV.C_n_beta        =  0.109;                                   % [/rad]
MAV.C_n_p           = -0.110;                                   % [/rad]
MAV.C_n_r           = -0.200;                                   % [/rad]
MAV.C_n_delta_a     =  0.020;                                   % [/rad]
MAV.C_n_delta_r     = -0.0917;                                  % [/rad]

MAV.M               =  0;                                       % because the data is linear 
MAV.alpha0          = -MAV.C_L_0 / MAV.C_L_alpha;               % [rad]
MAV.epsilon         =  0.16;                                    % [rad] (typically small)

% Parameters for propulsion thrust and torque models
MAV.Tmax            =  511.5;                                   % maximum thrust [N}

MAV.k_motor         =  80.0;                                    % assume              
MAV.S_prop          =  0.18;                                    % [m^2]           
MAV.C_prop          =  0.918;                                   %

% MAV.S_prop        =  0.2027;     
% MAV.D_prop        =  0.508;                                   % prop diameter [m]
% 
% % Motor parameters
% MAV.K_V           =  145;                                     % from datasheet RPM/V
% MAV.KQ            =  (1/MAV.K_V)*60/(2*pi);                   % KQ in N-m/A, V-s/rad
% MAV.R_motor       =  0.042;                                   % [ohms]
% MAV.i0            =  1.5;                                     % no-load (zero-torque) current [A]
% 
% % Inputs
% MAV.ncells        =  12;
% MAV.V_max         =  3.7*MAV.ncells;                          % max voltage for specified number of battery cells
% 
% % Coeffiecients from prop_data fit
% MAV.C_Q2          = -0.01664;
% MAV.C_Q1          =  0.004970;
% MAV.C_Q0          =  0.005230;
% 
% MAV.C_T2          = -0.1079;
% MAV.C_T1          = -0.06044;
% MAV.C_T0          =  0.09357;



