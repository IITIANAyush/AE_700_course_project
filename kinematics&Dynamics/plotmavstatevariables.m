function plotmavstatevariables(uu)
%
% modified 12/11/2009 - RB

    % process inputs to function
    pn          = uu(1);             % North position (meters)
    pe          = uu(2);             % East position (meters)
    h           = -uu(3);            % altitude (meters)
    u           = uu(4);             % body velocity along x-axis (meters/s)
    v           = uu(5);             % body velocity along y-axis (meters/s)
    w           = uu(6);             % body velocity along z-axis (meters/s)
    phi         = 180/pi*uu(7);      % roll angle (degrees)   
    theta       = 180/pi*uu(8);      % pitch angle (degrees)
    psi         = uu(9);             % yaw angle (degrees)
    p           = 180/pi*uu(10);     % body angular rate along x-axis (degrees/s)
    q           = 180/pi*uu(11);     % body angular rate along y-axis (degrees/s)
    r           = 180/pi*uu(12);     % body angular rate along z-axis (degrees/s)
    Va          = uu(13);            % airspeed (m/s)
    alpha       = 180/pi*uu(14);     % angle of attack (degrees)
    beta        = 180/pi*uu(15);     % side slip angle (degrees)
    wn          = uu(16);            % wind in the North direction
    we          = uu(17);            % wind in the East direction
    wd          = uu(18);            % wind in the Down direction
    pn_c        = uu(19);            % commanded North position (meters)
    pe_c        = uu(20);            % commanded East position (meters)
    h_c         = uu(21);            % commanded altitude (meters)
    Va_c        = uu(22);            % commanded airspeed (meters/s)
    alpha_c     = 180/pi*uu(23);     % commanded angle of attack (degrees)
    beta_c      = 180/pi*uu(24);     % commanded side slip angle (degrees)
    phi_c       = 180/pi*uu(25);     % commanded roll angle (degrees)   
    theta_c     = 180/pi*uu(26);     % commanded pitch angle (degrees)
    chi_c       = 180/pi*uu(27);     % commanded course (degrees)
    p_c         = 180/pi*uu(28);     % commanded body angular rate along x-axis (degrees/s)
    q_c         = 180/pi*uu(29);     % commanded body angular rate along y-axis (degrees/s)
    r_c         = 180/pi*uu(30);     % commanded body angular rate along z-axis (degrees/s)
    pn_hat      = uu(31);            % estimated North position (meters)
    pe_hat      = uu(32);            % estimated East position (meters)
    h_hat       = uu(33);            % estimated altitude (meters)
    Va_hat      = uu(34);            % estimated airspeed (meters/s)
    alpha_hat   = 180/pi*uu(35);     % estimated angle of attack (degrees)
    beta_hat    = 180/pi*uu(36);     % estimated side slip angle (degrees)
    phi_hat     = 180/pi*uu(37);     % estimated roll angle (degrees)   
    theta_hat   = 180/pi*uu(38);     % estimated pitch angle (degrees)
    chi_hat     = 180/pi*uu(39);     % estimated course (degrees)
    p_hat       = 180/pi*uu(40);     % estimated body angular rate along x-axis (degrees/s)
    q_hat       = 180/pi*uu(41);     % estimated body angular rate along y-axis (degrees/s)
    r_hat       = 180/pi*uu(42);     % estimated body angular rate along z-axis (degrees/s)
%    Vg_hat      = uu(43);            % estimated groundspeed
%    wn_hat      = uu(44);            % estimated North wind
%    we_hat      = uu(45);            % estimated East wind
%    psi_hat     = 180/pi*uu(46);     % estimated heading
%    bx_hat      = uu(47);            % estimated x-gyro bias
%    by_hat      = uu(48);            % estimated y-gyro bias
%    bz_hat      = uu(49);            % estimated z-gyro bias
    delta_e     = 180/pi*uu(50);     % elevator angle (degrees)
    delta_a     = 180/pi*uu(51);     % aileron angle (degrees)
    delta_r     = 180/pi*uu(52);     % rudder angle (degrees)
    delta_t     = uu(53);            % throttle setting (unitless)
    t           = uu(54);            % simulation time
    
    % compute course angle
    chi = 180/pi*atan2(Va*sin(psi)+we, Va*cos(psi)+wn);

    % define persistent variables 
    persistent pn_handle
    persistent pe_handle
    persistent h_handle
    persistent Va_handle
    persistent alpha_handle
    persistent beta_handle
    persistent phi_handle
    persistent theta_handle
    persistent chi_handle
    persistent p_handle
    persistent q_handle
    persistent r_handle
    persistent delta_e_handle
    persistent delta_a_handle
    persistent delta_r_handle
    persistent delta_t_handle
    

  % % first time function is called, initialize plot and persistent vars
  %   if t==0,
  %       figure(2), clf
  % 
  %       subplot(8,2,1)
  %       hold on
  %       pn_handle = graph_y_yhat_yd(t, pn, pn_hat, pn_c, 'p_n', []);
  % 
  %       subplot(8,2,2)
  %       hold on
  %       Va_handle = graph_y_yhat_yd(t, Va, Va_hat, Va_c, 'V_a', []);
  % 
  %       subplot(8,2,3)
  %       hold on
  %       pe_handle = graph_y_yhat_yd(t, pe, pe_hat, pe_c, 'p_e', []);
  % 
  %       subplot(8,2,4)
  %       hold on
  %       alpha_handle = graph_y_yhat_yd(t, alpha, alpha_hat, alpha_c, '\alpha', []);
  % 
  %       subplot(8,2,5)
  %       hold on
  %       h_handle = graph_y_yhat_yd(t, h, h_hat, h_c, 'h', []);
  % 
  %       subplot(8,2,6)
  %       hold on
  %       beta_handle = graph_y_yhat_yd(t, beta, beta_hat, beta_c, '\beta', []);
  % 
  %       subplot(8,2,7)
  %       hold on
  %       phi_handle = graph_y_yhat_yd(t, phi, phi_hat, phi_c, '\phi', []);
  % 
  %       subplot(8,2,8)
  %       hold on
  %       p_handle = graph_y_yhat_yd(t, p, p_hat, p_c, 'p', []);
  % 
  %       subplot(8,2,9)
  %       hold on
  %       theta_handle = graph_y_yhat_yd(t, theta, theta_hat, theta_c, '\theta', []);
  % 
  %       subplot(8,2,10)
  %       hold on
  %       q_handle = graph_y_yhat_yd(t, q, q_hat, q_c, 'q', []);
  % 
  %       subplot(8,2,11)
  %       hold on
  %       chi_handle = graph_y_yhat_yd(t, chi, chi_hat, chi_c, '\chi', []);
  % 
  %       subplot(8,2,12)
  %       hold on
  %       r_handle = graph_y_yhat_yd(t, r, r_hat, r_c, 'r', []);
  % 
  %       subplot(8,2,13)
  %       hold on
  %       delta_e_handle = graph_y(t, delta_e, [], 'b');
  %       ylabel('\delta_e')
  % 
  %       subplot(8,2,14)
  %       hold on
  %       delta_a_handle = graph_y(t, delta_a, [], 'b');
  %       ylabel('\delta_a')
  % 
  %       subplot(8,2,15)
  %       hold on
  %       delta_r_handle = graph_y(t, delta_r, [], 'b');
  %       ylabel('\delta_r')
  % 
  %       subplot(8,2,16)
  %       hold on
  %       delta_t_handle = graph_y(t, delta_t, [], 'b');
  %       ylabel('\delta_t')
  % 
  %   % at every other time step, redraw state variables
  %   else 
  %      graph_y_yhat_yd(t, pn, pn_hat, pn_c, 'p_n', pn_handle);
  %      graph_y_yhat_yd(t, pe, pe_hat, pe_c, 'p_e', pe_handle);
  %      graph_y_yhat_yd(t, h, h_hat, h_c, 'h', h_handle);
  %      graph_y_yhat_yd(t, Va, Va_hat, Va_c, 'V_a', Va_handle);
  %      graph_y_yhat_yd(t, alpha, alpha_hat, alpha_c, '\alpha', alpha_handle);
  %      graph_y_yhat_yd(t, beta, beta_hat, beta_c, '\beta', beta_handle);
  %      graph_y_yhat_yd(t, phi, phi_hat, phi_c, '\phi', phi_handle);
  %      graph_y_yhat_yd(t, theta, theta_hat, theta_c, '\theta', theta_handle);
  %      graph_y_yhat_yd(t, chi, chi_hat, chi_c, '\chi', chi_handle);
  %      graph_y_yhat_yd(t, p, p_hat, p_c, 'p', p_handle);
  %      graph_y_yhat_yd(t, q, q_hat, q_c, 'q', q_handle);
  %      graph_y_yhat_yd(t, r, r_hat, r_c, 'r', r_handle);
  %      graph_y(t, delta_e, delta_e_handle);
  %      graph_y(t, delta_a, delta_a_handle);
  %      graph_y(t, delta_r, delta_r_handle);
  %      graph_y(t, delta_t, delta_t_handle);
  %   end
% % if t==0
% % 
% %     %=== Figure 2: Position ===
% %     figure(2), clf
% % 
% %     subplot(3,1,1)
% %     hold on; grid on
% %     pn_handle = graph_y_yhat_yd(t, pn, pn_hat, pn_c, '$p_n$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$p_n$ (m)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$p_n$', '$\hat{p}_n$', '$p_n^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,2)
% %     hold on; grid on
% %     pe_handle = graph_y_yhat_yd(t, pe, pe_hat, pe_c, '$p_e$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$p_e$ (m)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$p_e$', '$\hat{p}_e$', '$p_e^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,3)
% %     hold on; grid on
% %     h_handle = graph_y_yhat_yd(t, h, h_hat, h_c, '$h$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$h$ (m)', 'Interpreter', 'latex', 'FontSize', 22)
% %     xlabel('Time (s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$h$', '$\hat{h}$', '$h^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     %=== Figure 3: Air Data ===
% %     figure(3), clf
% % 
% %     subplot(3,1,1)
% %     hold on; grid on
% %     Va_handle = graph_y_yhat_yd(t, Va, Va_hat, Va_c, '$V_a$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$V_a$ (m/s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$V_a$', '$\hat{V}_a$', '$V_a^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,2)
% %     hold on; grid on
% %     alpha_handle = graph_y_yhat_yd(t, alpha, alpha_hat, alpha_c, '$\alpha$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\alpha$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\alpha$', '$\hat{\alpha}$', '$\alpha^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,3)
% %     hold on; grid on
% %     beta_handle = graph_y_yhat_yd(t, beta, beta_hat, beta_c, '$\beta$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\beta$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     xlabel('Time (s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\beta$', '$\hat{\beta}$', '$\beta^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     %=== Figure 4: Euler Angles and Course ===
% %     figure(4), clf
% % 
% %     subplot(3,1,1)
% %     hold on; grid on
% %     phi_handle = graph_y_yhat_yd(t, phi, phi_hat, phi_c, '$\phi$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\phi$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\phi$', '$\hat{\phi}$', '$\phi^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,2)
% %     hold on; grid on
% %     theta_handle = graph_y_yhat_yd(t, theta, theta_hat, theta_c, '$\theta$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\theta$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\theta$', '$\hat{\theta}$', '$\theta^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,3)
% %     hold on; grid on
% %     chi_handle = graph_y_yhat_yd(t, chi, chi_hat, chi_c, '$\chi$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\chi$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     xlabel('Time (s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\chi$', '$\hat{\chi}$', '$\chi^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     %=== Figure 5: Angular Rates ===
% %     figure(5), clf
% % 
% %     subplot(3,1,1)
% %     hold on; grid on
% %     p_handle = graph_y_yhat_yd(t, p, p_hat, p_c, '$p$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$p$ (rad/s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$p$', '$\hat{p}$', '$p^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,2)
% %     hold on; grid on
% %     q_handle = graph_y_yhat_yd(t, q, q_hat, q_c, '$q$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$q$ (rad/s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$q$', '$\hat{q}$', '$q^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(3,1,3)
% %     hold on; grid on
% %     r_handle = graph_y_yhat_yd(t, r, r_hat, r_c, '$r$', []);
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$r$ (rad/s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     xlabel('Time (s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$r$', '$\hat{r}$', '$r^c$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     %=== Figure 6: Control Inputs ===
% %     figure(6), clf
% % 
% %     subplot(4,1,1)
% %     hold on; grid on
% %     delta_e_handle = graph_y(t, delta_e, [], 'b');
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\delta_e$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\delta_e$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(4,1,2)
% %     hold on; grid on
% %     delta_a_handle = graph_y(t, delta_a, [], 'b');
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\delta_a$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\delta_a$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(4,1,3)
% %     hold on; grid on
% %     delta_r_handle = graph_y(t, delta_r, [], 'b');
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\delta_r$ (rad)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\delta_r$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% %     subplot(4,1,4)
% %     hold on; grid on
% %     delta_t_handle = graph_y(t, delta_t, [], 'b');
% %     set(gca, 'FontSize', 22, 'TickLabelInterpreter', 'latex')
% %     ylabel('$\delta_t$', 'Interpreter', 'latex', 'FontSize', 22)
% %     xlabel('Time (s)', 'Interpreter', 'latex', 'FontSize', 22)
% %     legend('$\delta_t$', 'Interpreter', 'latex', 'FontSize', 18, 'Location', 'best')
% % 
% % else
% %     graph_y_yhat_yd(t, pn,    pn_hat,    pn_c,    '$p_n$',    pn_handle);
% %     graph_y_yhat_yd(t, pe,    pe_hat,    pe_c,    '$p_e$',    pe_handle);
% %     graph_y_yhat_yd(t, h,     h_hat,     h_c,     '$h$',      h_handle);
% %     graph_y_yhat_yd(t, Va,    Va_hat,    Va_c,    '$V_a$',    Va_handle);
% %     graph_y_yhat_yd(t, alpha, alpha_hat, alpha_c, '$\alpha$', alpha_handle);
% %     graph_y_yhat_yd(t, beta,  beta_hat,  beta_c,  '$\beta$',  beta_handle);
% %     graph_y_yhat_yd(t, phi,   phi_hat,   phi_c,   '$\phi$',   phi_handle);
% %     graph_y_yhat_yd(t, theta, theta_hat, theta_c, '$\theta$', theta_handle);
% %     graph_y_yhat_yd(t, chi,   chi_hat,   chi_c,   '$\chi$',   chi_handle);
% %     graph_y_yhat_yd(t, p,     p_hat,     p_c,     '$p$',      p_handle);
% %     graph_y_yhat_yd(t, q,     q_hat,     q_c,     '$q$',      q_handle);
% %     graph_y_yhat_yd(t, r,     r_hat,     r_c,     '$r$',      r_handle);
% %     graph_y(t, delta_e, delta_e_handle);
% %     graph_y(t, delta_a, delta_a_handle);
% %     graph_y(t, delta_r, delta_r_handle);
% %     graph_y(t, delta_t, delta_t_handle);
% % end

if t==0

    %=== Figure 2: Position ===
    figure(2), clf

    subplot(3,1,1)
    hold on; grid on
    pn_handle = graph_y(t, pn, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$p_n$ (m)','Interpreter','latex','FontSize',17)
    %legend('$p_n$','Interpreter','latex','FontSize',17)

    subplot(3,1,2)
    hold on; grid on
    pe_handle = graph_y(t, pe, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$p_e$ (m)','Interpreter','latex','FontSize',17)
    %legend('$p_e$','Interpreter','latex','FontSize',17)

    subplot(3,1,3)
    hold on; grid on
    h_handle = graph_y(t, h, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$h$ (m)','Interpreter','latex','FontSize',17)
    xlabel('Time (s)','Interpreter','latex','FontSize',17)
    %legend('$h$','Interpreter','latex','FontSize',17)


    %=== Figure 3: Air Data ===
    figure(3), clf

    subplot(3,1,1)
    hold on; grid on
    Va_handle = graph_y(t, Va, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$V_a$ (m/s)','Interpreter','latex','FontSize',17)
    %legend('$V_a$','Interpreter','latex','FontSize',17)

    subplot(3,1,2)
    hold on; grid on
    alpha_handle = graph_y(t, alpha, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$\alpha$ (rad)','Interpreter','latex','FontSize',17)
    %legend('$\alpha$','Interpreter','latex','FontSize',17)

    subplot(3,1,3)
    hold on; grid on
    beta_handle = graph_y(t, beta, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$\beta$ (rad)','Interpreter','latex','FontSize',17)
    xlabel('Time (s)','Interpreter','latex','FontSize',17)
    %legend('$\beta$','Interpreter','latex','FontSize',17)


    %=== Figure 4: Euler Angles ===
    figure(4), clf

    subplot(3,1,1)
    hold on; grid on
    phi_handle = graph_y(t, phi, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$\phi$ (rad)','Interpreter','latex','FontSize',17)
    %legend('$\phi$','Interpreter','latex','FontSize',17)

    subplot(3,1,2)
    hold on; grid on
    theta_handle = graph_y(t, theta, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$\theta$ (rad)','Interpreter','latex','FontSize',17)
    %legend('$\theta$','Interpreter','latex','FontSize',17)

    subplot(3,1,3)
    hold on; grid on
    chi_handle = graph_y(t, chi, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$\chi$ (rad)','Interpreter','latex','FontSize',17)
    xlabel('Time (s)','Interpreter','latex','FontSize',17)
    %legend('$\chi$','Interpreter','latex','FontSize',17)


    %=== Figure 5: Angular Rates ===
    figure(5), clf

    subplot(3,1,1)
    hold on; grid on
    p_handle = graph_y(t, p, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$p$ (rad/s)','Interpreter','latex','FontSize',17)
    %legend('$p$','Interpreter','latex','FontSize',17)

    subplot(3,1,2)
    hold on; grid on
    q_handle = graph_y(t, q, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$q$ (rad/s)','Interpreter','latex','FontSize',17)
    %legend('$q$','Interpreter','latex','FontSize',17)

    subplot(3,1,3)
    hold on; grid on
    r_handle = graph_y(t, r, [], 'b');
    set(gca,'FontSize',17,'TickLabelInterpreter','latex')
    ylabel('$r$ (rad/s)','Interpreter','latex','FontSize',17)
    xlabel('Time (s)','Interpreter','latex','FontSize',17)
    %legend('$r$','Interpreter','latex','FontSize',17)

else
    graph_y(t, pn, pn_handle);
    graph_y(t, pe, pe_handle);
    graph_y(t, h, h_handle);
    graph_y(t, Va, Va_handle);
    graph_y(t, alpha, alpha_handle);
    graph_y(t, beta, beta_handle);
    graph_y(t, phi, phi_handle);
    graph_y(t, theta, theta_handle);
    graph_y(t, chi, chi_handle);
    graph_y(t, p, p_handle);
    graph_y(t, q, q_handle);
    graph_y(t, r, r_handle);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% graph y with lable mylabel
function handle = graph_y(t, y, handle, color)
  
  if isempty(handle),
    handle    = plot(t,y,color);
  else
    set(handle,'Xdata',[get(handle,'Xdata'),t]);
    set(handle,'Ydata',[get(handle,'Ydata'),y]);
    drawnow
  end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% graph y and yd with lable mylabel
function handle = graph_y_yd(t, y, yd, lab, handle)
  
  if isempty(handle),
    handle(1)    = plot(t,y,'b');
    handle(2)    = plot(t,yd,'g--');
    ylabel(lab)
    set(get(gca, 'YLabel'),'Rotation',0.0);
  else
    set(handle(1),'Xdata',[get(handle(1),'Xdata'),t]);
    set(handle(1),'Ydata',[get(handle(1),'Ydata'),y]);
    set(handle(2),'Xdata',[get(handle(2),'Xdata'),t]);
    set(handle(2),'Ydata',[get(handle(2),'Ydata'),yd]);
    %drawnow
  end




%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% plot the variable y in blue, its estimated value yhat in green, and its 
% desired value yd in red, lab is the label on the graph
function handle = graph_y_yhat_yd(t, y, yhat, yd, lab, handle)
  
  if isempty(handle),
    handle(1)   = plot(t,y,'b');
    handle(2)   = plot(t,yhat,'g--');
    handle(3)   = plot(t,yd,'r-.');
    ylabel(lab)
    set(get(gca,'YLabel'),'Rotation',0.0);
  else
    set(handle(1),'Xdata',[get(handle(1),'Xdata'),t]);
    set(handle(1),'Ydata',[get(handle(1),'Ydata'),y]);
    set(handle(2),'Xdata',[get(handle(2),'Xdata'),t]);
    set(handle(2),'Ydata',[get(handle(2),'Ydata'),yhat]);
    set(handle(3),'Xdata',[get(handle(3),'Xdata'),t]);
    set(handle(3),'Ydata',[get(handle(3),'Ydata'),yd]);     
    %drawnow
  end

%
%=============================================================================
% sat
% saturates the input between high and low
%=============================================================================
%
function out=sat(in, low, high)

  if in < low,
      out = low;
  elseif in > high,
      out = high;
  else
      out = in;
  end

% end sat