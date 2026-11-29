% compute trim conditions using 'mavsim_chap5_trim.slx'
% nominal airspeed P.Va0 specified above with aircraft parameters
gamma = 0*pi/180;                                       % desired flight path angle (radians)
R     = Inf;                                            % desired radius (m) - use (+) for right handed orbit, 
                                                        %                          (-) for left handed orbit
Va = MAV.u0;

alpha = 5*pi/180;

% set initial conditions
phi0   = 0; 
theta0 = alpha + gamma;
psi0   = 0;

x0 = [0; 0; -200;                                       % pn, pe, pd
      Va*cos(alpha); 0; Va*sin(alpha);                  % u, v, w
      phi0; theta0; psi0;                               % phi, theta, psi (Euler angles)
      0; 0; 0];                                         % p, q, r

% specify which states to hold equal to the initial conditions
if gamma == 0
    ix = [3, 5, 7, 9, 10, 11, 12];                      % hold pd, v, roll, yaw, p, q, r;
else
    ix = [5, 7, 9, 10, 11, 12];                         % hold v, roll, yaw, p, q, r;
end
% specify initial inputs 
u0 = [...
    0;...                                               % 1 - delta_e
    0;...                                               % 2 - delta_a
    0;...                                               % 3 - delta_r
    0.9;...                                             % 4 - delta_t
    ];
% specify which inputs to hold constant
iu = []; % set all  free

% define constant outputs
y0 = [...
    Va;...                                              % 1 - Va
    alpha;...                                           % 2 - alpha
    0;...                                               % 3 - beta
    ];      
% specify which outputs to hold constant
iy = [2, 3];                                            % hold Va and beta

% define constant derivatives
dx0 = zeros(12,1);                                      % all zero by default
dx0(3) = -Va*sin(gamma);
if R ~= Inf
    dx0(9) = Va*cos(gamma)/R;                           % psi_dot for turn
end 

% specify which derivaties to hold constant in trim algorithm
idx = [3; 4; 5; 6; 7; 8; 9; 10; 11; 12]; % hold pd_dot, u_dot, v_dot, w_dot, phi_dot, theta_dot, psi_dot, p_dot, q_dot, r_dot;

% compute trim conditions
ops = zeros(1,18);
ops(14) = 1000000; 
[x_trim,u_trim,y_trim,dx_trim] = trim('mavsim_trim',x0,u0,y0,ix,iu,iy,dx0,idx,ops);

% check to make sure that the linearization worked (should be small)
norm(dx_trim(3:end)-dx0(3:end))
u_trim

% P.u_trim = u_trim;
% P.x_trim = x_trim;

% set initial conditions to trim conditions
% initial conditions
MAV.pn0    = x_trim(1);                                 % initial North position
MAV.pe0    = x_trim(2);                                 % initial East position
MAV.pd0    = x_trim(3);                                 % initial Down position (negative altitude)
MAV.u0     = x_trim(4);                                 % trim velocity along body x-axis
MAV.v0     = x_trim(5);                                 % trim velocity along body y-axis
MAV.w0     = x_trim(6);                                 % trim velocity along body z-axis
MAV.phi0   = x_trim(7);
MAV.theta0 = x_trim(8);
MAV.psi0   = x_trim(9);
MAV.p0     = x_trim(10);                                % trim body frame roll rate
MAV.q0     = x_trim(11);                                % trim body frame pitch rate
MAV.r0     = x_trim(12);                                % trim body frame yaw rate  
        
Va_trim    = sqrt(MAV.u0^2 + MAV.v0^2 + MAV.w0^2);      % body x-velocity
theta_trim = MAV.theta0;                                % pitch angle
alpha_trim = atan2(MAV.w0, MAV.u0);
gamma_trim = theta_trim - alpha_trim;

x_trim
