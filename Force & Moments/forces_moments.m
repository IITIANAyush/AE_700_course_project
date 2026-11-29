% forces_moments.m
%   Computes the forces and moments acting on the airframe. 
%
%   Output is
%       F     - forces
%       M     - moments
%       Va    - airspeed
%       alpha - angle of attack
%       beta  - sideslip angle
%       wind  - wind vector in the inertial frame
%

function out = forces_moments(x, delta, wind, P)

    % relabel the inputs
    pn      = x(1);
    pe      = x(2);
    pd      = x(3);
    u       = x(4);
    v       = x(5);
    w       = x(6);
    phi     = x(7);
    theta   = x(8);
    psi     = x(9);
    p       = x(10);
    q       = x(11);
    r       = x(12);
    delta_e = delta(1);
    delta_a = delta(2);
    delta_r = delta(3);
    delta_t = delta(4);
    w_ns    = wind(1);                          % steady wind - North
    w_es    = wind(2);                          % steady wind - East
    w_ds    = wind(3);                          % steady wind - Down
    u_wg    = wind(4);                          % gust along body x-axis
    v_wg    = wind(5);                          % gust along body y-axis    
    w_wg    = wind(6);                          % gust along body z-axis
    
    % compute wind data in NED
    ctheta = cos(theta); 
    stheta = sin(theta);
    cphi = cos(phi);  
    sphi = sin(phi);
    cpsi    = cos(psi);   
    spsi    = sin(psi);
    
    Rb2i    = [ctheta*cpsi, sphi*stheta*cpsi-cphi*spsi, cphi*stheta*cpsi+sphi*spsi;
               ctheta*spsi, sphi*stheta*spsi+cphi*cpsi, cphi*stheta*spsi-sphi*cpsi;
               -stheta,     sphi*ctheta,                   cphi*ctheta];
    
    gust_body     = [u_wg; v_wg; w_wg];         % gust in body frame
    gust_inertial = Rb2i * gust_body;           % gust in inertial frame
    
    w_n     = w_ns + gust_inertial(1);          % total north wind
    w_e     = w_es + gust_inertial(2);          % total east wind
    w_d     = w_ds + gust_inertial(3);          % total down wind

    % compute air data
    % relative air velocity in body frame
    u_r     = u - (Rb2i(1,1)*w_n + Rb2i(1,2)*w_e + Rb2i(1,3)*w_d);
    v_r     = v - (Rb2i(2,1)*w_n + Rb2i(2,2)*w_e + Rb2i(2,3)*w_d);
    w_r     = w - (Rb2i(3,1)*w_n + Rb2i(3,2)*w_e + Rb2i(3,3)*w_d);

    Va      = sqrt(u_r^2 + v_r^2 + w_r^2);        % airspeed
    alpha   = atan2(w_r, u_r);                    % angle of attack
    beta    = asin(v_r / Va);                     % sideslip angle

    % compute external forces and torques on aircraft
    % Aerodynamic forces in body frame
    qbar    = 0.5 * P.rho * Va^2;

    % alpha_dot = 2*P.c/(2*Va) * q;                 % approx. expression
    CL      = P.C_L_0 + P.C_L_alpha*alpha + P.C_L_q*(P.c/(2*Va))*q + P.C_L_delta_e*delta_e; % + P.C_L_adot*alpha_dot
    CD      = P.C_D_0 + P.C_D_alpha*alpha + P.C_D_q*P.c*q/(2*Va) + P.C_D_delta_e*delta_e;

    % Convert lift/drag to body frame (Lecture 7, p.no. 16, 18)
    F_aero_x  = -CD*cos(alpha) + (CL*sin(alpha));
    F_aero_z  = -CD*sin(alpha) - (CL*cos(alpha));
    F_aero_y  = P.C_Y_0 + P.C_Y_beta*beta + P.C_Y_p*P.b*p/(2*Va) + P.C_Y_r*P.b*r/(2*Va) ...
                + P.C_Y_delta_a*delta_a + P.C_Y_delta_r*delta_r;
    F_aero    = qbar * P.S_wing * [F_aero_x; F_aero_y; F_aero_z];

    % gravitational force in body frame
    F_gravity = P.mass * P.gravity * [-sin(theta);
                                       cos(theta)*sin(phi);
                                       cos(theta)*cos(phi)];
    
    % % propulsion force in body frame
    % V_in    = delta_t * P.V_max;
    % % quadratic equation: a*Omega^2 + b*Omega + c = 0
    % a       = (P.rho * P.D_prop^5 / ((2*pi)^3)) * P.C_Q2;
    % b       = (P.rho * P.D_prop^5 / ((2*pi)^3)) * P.C_Q1 * (Va / P.D_prop) + (P.KQ^2 / P.R_motor);
    % c       = (P.rho * P.D_prop^5 / ((2*pi)^3)) * P.C_Q0 * (Va / P.D_prop)^2 - (P.KQ / P.R_motor) * V_in + P.i0 * P.KQ;
    % % solve omega
    % Omega   = (-b + sqrt(b^2 - 4*a*c)) / (2*a);
    % % compute advance ratio (J)
    % if Omega > 0
    %     J   = (2*pi * Va) / (Omega * P.D_prop); 
    % else
    %     J   = 0;
    % end
    % % non-dimensional thrust coefficient CT
    % C_T     = P.C_T2 * J^2 + P.C_T1 * J + P.C_T0; 
    % F_prop  = [P.rho * (Omega^2 * P.D_prop^4 / (4*pi^2)) * C_T; 0; 0]; %
    
    T = 0.5*P.rho*P.S_prop*P.C_prop*(P.k_motor^2 - Va^2) * delta_t;
    T = max(0 , 0.5*P.rho*P.S_prop*P.C_prop*(P.k_motor^2 - Va^2)) * delta_t;

    % T = P.Tmax * delta_t;
    F_prop = [T;0;0];

    Force   = F_aero + F_gravity + F_prop;

    % aerodynamic moments (Lecture 7, p.no. 16, 18)
    l       = P.C_ell_0 + P.C_ell_beta*beta + P.C_ell_p*P.b*p/(2*Va) + P.C_ell_r*P.b*r/(2*Va) ...
              + P.C_ell_delta_a*delta_a + P.C_ell_delta_r*delta_r;
    m       = P.C_m_0 + P.C_m_alpha*alpha + P.C_m_q*P.c*q/(2*Va) + P.C_m_delta_e*delta_e;
    n       = P.C_n_0 + P.C_n_beta*beta + P.C_n_p*P.b*p/(2*Va) + P.C_n_r*P.b*r/(2*Va) ...
              + P.C_n_delta_a*delta_a + P.C_n_delta_r*delta_r;

    % propulsion moment in body frame
    % % non-dimensional torque coefficient CQ
    % C_Q     = P.C_Q2 * J^2 + P.C_Q1 * J + P.C_Q0; 
    % % propeller torque magnitude (counter-torque on body)
    % m_prop = [-P.rho * (Omega^2 * P.D_prop^5 / (8*pi^3)) * C_Q; 0; 0]; 

    m_prop = [0; 0; 0];
    Torque = qbar * P.S_wing * [P.b * l; P.c * m; P.b * n] + m_prop;

    out     = [Force; Torque; Va; alpha; beta; w_n; w_e; w_d];
end



