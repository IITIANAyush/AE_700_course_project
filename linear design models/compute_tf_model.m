% x_trim is the trimmed state,
% u_trim is the trimmed input

% Lecture 10, p.no. 7
a_theta1 = -(MAV.C_m_q * MAV.c / (2 * Va_trim)) * (MAV.rho * Va_trim^2 * MAV.S_wing * MAV.c / (2 * MAV.Jy));
a_theta2 = -(MAV.C_m_alpha) * (MAV.rho * Va_trim^2 * MAV.S_wing * MAV.c / (2 * MAV.Jy));
a_theta3 = (MAV.C_m_delta_e) * (MAV.rho * Va_trim^2 * MAV.S_wing * MAV.c / (2 * MAV.Jy));

% Lecture 10, p.no. 14
a_V1 = (MAV.rho * Va_trim * MAV.S_wing / MAV.mass) * (MAV.C_D_0 + MAV.C_D_alpha * x_trim(8) + MAV.C_D_delta_e * u_trim(1)) + (MAV.rho * MAV.S_prop * MAV.C_prop / MAV.mass) * Va_trim; 
a_V2 = ((MAV.rho * MAV.S_prop * MAV.C_prop * MAV.k_motor^2) / MAV.mass) * u_trim(4);
% a_V2 = (MAV.Tmax / MAV.mass) * u_trim(4);
a_V3 = MAV.gravity * cos(theta_trim - x_trim(8));
% Lecture 8, p.no. 15
C_p_p       = MAV.Gamma3 * MAV.C_ell_p + MAV.Gamma4 * MAV.C_n_p;
C_p_delta_a = MAV.Gamma3 * MAV.C_ell_delta_a + MAV.Gamma4 * MAV.C_n_delta_a;
% Lecture 10, p.no. 2
a_phi1 = -(C_p_p * MAV.b / (2 * Va_trim)) * (MAV.rho * Va_trim^2 * MAV.S_wing * MAV.b / 2);
a_phi2 = C_p_delta_a * (MAV.rho * Va_trim^2 * MAV.S_wing * MAV.b / 2);

a_beta1 = (MAV.rho * Va_trim * MAV.S_wing / (2 * MAV.mass)) * MAV.C_Y_beta;
a_beta2 = (MAV.rho * Va_trim * MAV.S_wing / (2 * MAV.mass)) * MAV.C_Y_delta_r;

% define transfer functions
% Lecture 11, p.no. 16
T_phi_delta_a   = tf([a_phi2],[1,a_phi1,0]);
T_chi_phi       = tf([MAV.gravity/Va_trim],[1,0]);
% Lecture 12, p.no. 13
T_theta_delta_e = tf(a_theta3,[1,a_theta1,a_theta2]);
% Lecture 12, p.no. 17
T_h_theta       = tf([Va_trim],[1,0]);
%
T_h_Va          = tf([theta_trim],[1,0]);
% Lecture 12, p.no. 21, 25
T_Va_delta_t    = tf([a_V2],[1,a_V1]);
T_Va_theta      = tf([-a_V3],[1,a_V1]);
% Lecture 12, p.no. 7
T_v_delta_r     = tf([a_beta2],[1,a_beta1]);
