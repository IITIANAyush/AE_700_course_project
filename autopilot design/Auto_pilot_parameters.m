%% LATERAL AUTOPILOT DESIGN COEFFICIENTS

% --- Parameters ---
rho = 1.1970;%1.225; % kg/m^3   
V_a = 35;%41;    % m/s
V_g = 35;%41;    % m/s
S = 2.82506;    % m^2 
b = 5.15112; % in meter 
c = 0.54864; % in meter
m = 190.4434; % kg
g = 9.81; % m/s^2  
Jxx  = 47.21;     % kg·m^2
Jyy  = 90.92;    % kg·m^2
Jzz  = 111.48;    % kg·m^2
Jxz = -6.65;     % kg·m^2
Gamma  = Jxx*Jzz - Jxz^2;
Gamma_1 = (Jxz*(Jxx - Jyy + Jzz))  / Gamma;
Gamma_2 = ((Jzz*(Jzz - Jyy)) + Jxz^2) / Gamma;
Gamma_3 = Jzz / Gamma;
Gamma_4 = Jxz / Gamma;
C_l_p = -0.45;
C_l_delta_a = -0.161;
C_n_p = -0.11;
C_n_delta_a = 0.02;
C_p_p       = Gamma_3 * C_l_p       + Gamma_4 * C_n_p;
C_p_delta_a = Gamma_3 * C_l_delta_a + Gamma_4 * C_n_delta_a;
C_Y_beta   = -0.819;  
C_Y_delta_r =  0.191; 
q_bar = 0.5 * rho * V_a^2;  
delta_a_max = deg2rad(40);
delta_e_max = deg2rad(40);
delta_r_max = deg2rad(40);
e_phi_max = deg2rad(20);
e_beta_max = deg2rad(20);
e_theta_max = deg2rad(20);
zeta_phi = 0.7;  % chose nominal value
bandwidth_chi = 5;  % nominal value
zeta_chi = 0.7;   % nominal value

%% Roll coefficients
a_phi_1 = -q_bar * S * b * C_p_p *b / (2 * V_a);  
a_phi_2 =  q_bar * S * b * C_p_delta_a;               
d_phi_2 = 0.2;
d_chi = 0.2;

k_p_phi = delta_a_max/e_phi_max*sign(a_phi_2);
omega_phi = sqrt(abs(a_phi_2)*delta_a_max/e_phi_max);
k_d_phi = (2*zeta_phi*omega_phi-a_phi_1)/a_phi_2;

% for root locus
alpha_1 = a_phi_1 + a_phi_2 * k_d_phi;   
alpha_2 = k_p_phi * a_phi_2;
num = [a_phi_2];
den = [1, alpha_1, alpha_2, 0];  

G = tf(num, den);

figure();
rlocus(-G);
% range of -24.1<k_i_phi<0
k_i_phi = -1;

%% course hold coefficients

omega_chi = omega_phi/bandwidth_chi;
k_i_chi = omega_chi^2*V_g/g;
k_p_chi = 2*zeta_chi*omega_chi*V_g/g;



%%  SIDESLIP HOLD AUTOPILOT

a_beta_1 = (rho * V_a * S) / (2 * m) * C_Y_beta;     
a_beta_2 = (rho * V_a * S) / (2 * m) * C_Y_delta_r;        
d_beta = 0.02;

k_p_beta = delta_r_max/e_beta_max*sign(a_beta_2);
zeta_beta = 0.7;
k_i_beta = 1/a_beta_2*((a_beta_1+a_beta_2*k_p_beta)/(2*zeta_beta))^2;



%% LONGITUDINAL AUTOPILOT DESIGN FOR ALTITUDE CONTROLLER USING PITCH
C_m0        =  0.194;   
C_m_q       = -36.6;   
C_m_alpha   = -2.12;   
C_m_delta_e =  -1.76;  

a_theta_1 = -(rho * V_a^2 * S * c) / (2 * Jyy) * C_m_q * (c / (2 * V_a));  
a_theta_2 = -(rho * V_a^2 * S * c) / (2 * Jyy) * C_m_alpha;               
a_theta_3 =  (rho * V_a^2 * S * c) / (2 * Jyy) * C_m_delta_e; 
  
d_theta_1 = 0.2;
d_theta_2 = 0.2;

k_p_theta = delta_e_max/e_theta_max*sign(a_theta_3);

omega_theta = sqrt(a_theta_2+(delta_e_max/e_theta_max)*abs(a_theta_3));
zeta_theta = 0.8;

k_d_theta = (2*zeta_theta*omega_theta-a_theta_1)/a_theta_3;

%% altitude hold using pitch coefficients

d_h = 0.2;
zeta_h = 0.7;
bandwidth_h = 5;
omega_h = omega_theta/bandwidth_h;
k_theta_DC = (k_p_theta*a_theta_3)/(a_theta_2+k_p_theta*a_theta_3);
k_p_h = (2*zeta_h*omega_h)/(k_theta_DC*V_a);
k_i_h = omega_h^2/(k_theta_DC*V_a);

%% LONGITUDINAL AUTOPILOT DESIGN FOR AIRSPEED CONTROLLER USING PITCH

d_V = 0.2;
k_motor =  80.0;    % assume              
S_prop  = 0.18;    % m^2
C_prop  = 0.918;   %

V_a_star     = 35;%41.0;   % m/s
% Longitudinal aero (Beard & McLain — Pioneer)
C_L0        =  0.385;
C_L_alpha   =  4.78;
C_D0       = 0.06;    
C_D_alpha  = 0.43;    
C_D_delta_e = 0.018;
 

C_L_trim    = (2 * m * g) / (rho * V_a^2 * S);
alpha_star = (C_L_trim - C_L0) / C_L_alpha;    % rad
theta_star = alpha_star; 
delta_e_star = -(C_m0 + C_m_alpha * alpha_star) / C_m_delta_e; % rad
C_D_trim = C_D0 + C_D_alpha * alpha_star + C_D_delta_e * delta_e_star^2;
D_trim  = 0.5 * rho * V_a^2 * S * C_D_trim;
RR = (2 * D_trim) / (rho * S_prop * C_prop) + V_a^2;
delta_t_star = sqrt(RR) / k_motor;  
   

a_V_1 = (rho * V_a_star * S / m)*(C_D0 + C_D_alpha * alpha_star + C_D_delta_e * delta_e_star) +...
       (rho * S_prop * C_prop / m) * V_a_star;
a_V_2 = (rho * S_prop * C_prop * k_motor^2 * delta_t_star) / m;

bandwidth_V_2 = 5.1;
omega_V_2 = omega_theta/bandwidth_V_2;
zeta_V_2 = 0.7;
k_p_V_2 = (a_V_1-2*zeta_V_2*omega_V_2)/(k_theta_DC*g);
k_i_V_2 = -(omega_V_2^2)/(k_theta_DC*g);


%% LONGITUDINAL AUTOPILOT DESIGN FOR AIRSPEED CONTROLLER USING THROTTLE
zeta_V =0.7;
bandwidth_V = 5.1;
omega_V = omega_theta/bandwidth_V;
k_i_V = omega_V^2/a_V_2;
k_p_V = (2*zeta_V*omega_V-a_V_1)/a_V_2;
