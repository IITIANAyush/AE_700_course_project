function drawAircraft(uu)

    % process inputs to function
    pn       = uu(1);        % inertial North position     
    pe       = uu(2);        % inertial East position
    pd       = uu(3);           
    u        = uu(4);       
    v        = uu(5);       
    w        = uu(6);       
    phi      = uu(7);        % roll angle         
    theta    = uu(8);        % pitch angle     
    psi      = uu(9);        % yaw angle     
    p        = uu(10);       % roll rate
    q        = uu(11);       % pitch rate     
    r        = uu(12);       % yaw rate    
    t        = uu(13);       % time

    % define persistent variables 
    persistent spacecraft_handle;
    persistent Vertices
    persistent Faces
    persistent facecolors
    
    % first time function is called, initialize plot and persistent vars
    if t==0
        figure(1), clf
        [Vertices, Faces, facecolors] = defineAircraftBody;
        spacecraft_handle = drawAircraftBody(Vertices,Faces,facecolors,...
                                               pn,pe,pd,phi,theta,psi,...
                                               [],'normal');
        title('Aircraft')
        xlabel('East')
        ylabel('North')
        zlabel('-Down')
        view(32,47)  % set the view angle for figure
        % axis([-10,10,-10,10,-10,10]);
        axis equal
        hold on
        
    % at every other time step, redraw base and rod
    else 
        drawAircraftBody(Vertices,Faces,facecolors,...
                           pn,pe,pd,phi,theta,psi,...
                           spacecraft_handle);
    end
end

  
%=======================================================================
% drawSpacecraft
% return handle if 3rd argument is empty, otherwise use 3rd arg as handle
%=======================================================================
function handle = drawAircraftBody(V,F,patchcolors,...
                                     pn,pe,pd,phi,theta,psi,...
                                     handle,mode)
  V = rotate(V', phi, theta, psi)';  % rotate spacecraft
  V = translate(V', pn, pe, pd)';    % translate spacecraft
  % transform vertices from NED to XYZ (for matlab rendering)
  R = [...
      0, 1, 0;...
      1, 0, 0;...
      0, 0, -1;...
      ];
  V = V*R;
  
  if isempty(handle)
  handle = patch('Vertices', V, 'Faces', F,...
                 'FaceVertexCData',patchcolors,...
                 'FaceColor','flat',...
                 'EraseMode', mode);
  else
    set(handle,'Vertices',V,'Faces',F);
    drawnow
  end
end

%%%%%%%%%%%%%%%%%%%%%%%
function XYZ=rotate(XYZ,phi,theta,psi)
  % define rotation matrix
  R_roll = [...
          1, 0, 0;...
          0, cos(phi), -sin(phi);...
          0, sin(phi), cos(phi)];
  R_pitch = [...
          cos(theta), 0, sin(theta);...
          0, 1, 0;...
          -sin(theta), 0, cos(theta)];
  R_yaw = [...
          cos(psi), -sin(psi), 0;...
          sin(psi), cos(psi), 0;...
          0, 0, 1];
  R = R_roll*R_pitch*R_yaw;
  % rotate vertices
  XYZ = R*XYZ;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% translate vertices by pn, pe, pd
function XYZ = translate(XYZ,pn,pe,pd)
  XYZ = XYZ + repmat([pn;pe;pd],1,size(XYZ,2));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% % define spacecraft vertices and faces
% function [V,F,colors] = defineAircraftBody()
% 
% % Specifications for animation of aircraft
% fuse_l1 = 2;
% fuse_l2 = 1;
% fuse_l3 = 4;
% 
% fuse_w = 1;
% fuse_h = 1;
% 
% wing_w = 6;
% wing_l = 1.5;
% 
% tail_h = 1.5;
% tailwing_w = 3;
% tailwing_l = 1;
% 
% % Define the Aircraft vertices (physical location of vertices in body frame w.r.t. CG)
% V = [
% 
%  % Nose
%   fuse_l1                0                  0;                      % point 1
% 
%  % Fuselage
%   fuse_l2                fuse_w/2          -fuse_h/2;               % point 2
%   fuse_l2               -fuse_w/2          -fuse_h/2;               % point 3
%   fuse_l2               -fuse_w/2           fuse_h/2;               % point 4
%   fuse_l2                fuse_w/2           fuse_h/2;               % point 5
%  -fuse_l3                0                  0;                      % point 6 
% 
%  % Wing
%   0                      wing_w/2           0;                      % point 7
%  -wing_l                 wing_w/2           0;                      % point 8
%  -wing_l                -wing_w/2           0;                      % point 9
%   0                     -wing_w/2           0;                      % point 10
% 
%  % Horizontal tail
%  -(fuse_l3-tailwing_l)   tailwing_w/2       0;                      % point 11
%  -fuse_l3                tailwing_w/2       0;                      % point 12
%  -fuse_l3               -tailwing_w/2       0;                      % point 13
%  -(fuse_l3-tailwing_l)  -tailwing_w/2       0;                      % point 14
% 
%  % Vertical tail
%  -fuse_l3                0                 -tail_h;                 % point 15
%  -(fuse_l3-tailwing_l)   0                  0;                      % point 16
% 
% ];
%
% % define faces as a list of vertices numbered above
% F = [
% 
% % Fuselage nose faces
% 1 2 3 NaN;
% 1 3 4 NaN;
% 1 4 5 NaN;
% 1 5 2 NaN;
% 
% % Fuselage rear faces
% 2 3 6 NaN;
% 3 4 6 NaN;
% 4 5 6 NaN;
% 2 5 6 NaN;
% 
% % Wing surface face
% 7 8 9 10;
% 
% % Horizontal tail face
% 11 12 13 14;
% 
% % Vertical tail face
% 6 15 16 NaN;
% 
% ];
% 
% % define colors for each face
% red    = [1 0 0];
% green  = [0 1 0];
% blue   = [0 0 1];
% yellow = [1 1 0];
% cyan   = [0 1 1];
% 
% colors = [
% red
% red
% red
% red
% green
% green
% green
% green
% blue
% yellow
% cyan
% ];


function [V,F,colors] = defineAircraftBody()
    % Specifications of Pioneer UAV for animation
    
    L = 4.3;                            % length of aircraft        [m]
    W = 5.151;                          % wingspan                  [m]
    H = 1.006;                          % height of aircraft        [m]
    
    fuse_l      = (2/3)*L;              % fuselage length
    fuse_l1     = (2/3)*fuse_l;         % cg to vertical datum
    fuse_l2     = (5/9)*fuse_l;         % cg to front fuselage location
    fuse_l3     = (1/3)*fuse_l;         % cg to rear fuselage
    fuse_w      = W/12;                 % width of fuselage
    fuse_h      = (1/3)*H;              % fuselage height
    wing_w      = W;                    % wingspan
    wing_l      = (1/5)*fuse_l;         % width of wing
    tailwing_w  = W/3;                  % length of horizontal tail
    tailwing_l  = (2/3)*wing_l;         % width of horizontal tail
    tail_h      = (2/3)*H;              % hight of twin-boom H-tail
    tail_h_up   = 0.7 * tail_h;         % portion above H-tail 
    tail_h_down = 0.3 * tail_h;         % portion below H-tail
    prop_size   = tailwing_w/2;         % size of properller
    boom_length = (2/3)*fuse_l;         % tail boom length
    boom_w      = fuse_w/6;             % boom rod width
    boom_h      = fuse_h/6;             % boom rod height
    
% Define the Aircraft vertices (physical location of vertices in body frame w.r.t. CG)
V = [
        % nose
           fuse_l1                            0                            0;               % point 1
        % fuselage front
           fuse_l2                            fuse_w/2                    -fuse_h/2;        % point 2
           fuse_l2                           -fuse_w/2                    -fuse_h/2;        % point 3
           fuse_l2                           -fuse_w/2                     fuse_h/2;        % point 4
           fuse_l2                            fuse_w/2                     fuse_h/2;        % point 5
        % fuselage rear
          -fuse_l3/2                          fuse_w/2                    -fuse_h/2;        % point 6
          -fuse_l3/2                         -fuse_w/2                    -fuse_h/2;        % point 7
          -fuse_l3/2                         -fuse_w/2                     fuse_h/2;        % point 8
          -fuse_l3/2                          fuse_w/2                     fuse_h/2;        % point 9
        % rear fuselage tip
          -fuse_l3                            0                            0;               % point 10
        % wing
          wing_l/3                            wing_w/2                     0;               % point 11
          (wing_l/3-wing_l)                   wing_w/2                     0;               % point 12
          (wing_l/3-wing_l)                  -wing_w/2                     0;               % point 13
          wing_l/3                           -wing_w/2                     0;               % point 14
        % left boom (rod)
          0                                   (tailwing_w/4-boom_w/2)     -boom_h/2;        % point 15
          0                                   (tailwing_w/4+boom_w/2)     -boom_h/2;        % point 16
          0                                   (tailwing_w/4+boom_w/2)      boom_h/2;        % point 17
          0                                   (tailwing_w/4-boom_w/2)      boom_h/2;        % point 18
         -boom_length                         (tailwing_w/4-boom_w/2)     -boom_h/2;        % point 19
         -boom_length                         (tailwing_w/4+boom_w/2)     -boom_h/2;        % point 20
         -boom_length                         (tailwing_w/4+boom_w/2)      boom_h/2;        % point 21
         -boom_length                         (tailwing_w/4-boom_w/2)      boom_h/2;        % point 22
        % right boom (rod)
          0                                   (-tailwing_w/4-boom_w/2)    -boom_h/2;        % point 23
          0                                   (-tailwing_w/4+boom_w/2)    -boom_h/2;        % point 24
          0                                   (-tailwing_w/4+boom_w/2)     boom_h/2;        % point 25
          0                                   (-tailwing_w/4-boom_w/2)     boom_h/2;        % point 26
         -boom_length                         (-tailwing_w/4-boom_w/2)    -boom_h/2;        % point 27
         -boom_length                         (-tailwing_w/4+boom_w/2)    -boom_h/2;        % point 28
         -boom_length                         (-tailwing_w/4+boom_w/2)     boom_h/2;        % point 29
         -boom_length                         (-tailwing_w/4-boom_w/2)     boom_h/2;        % point 30
        % horizontal tail
          (-boom_length+wing_l/3)             tailwing_w/2                 0;               % point 31
          (-boom_length+wing_l/3)            -tailwing_w/2                 0;               % point 32
          (-boom_length+wing_l/3-tailwing_l) -tailwing_w/2                 0;               % point 33
          (-boom_length+wing_l/3-tailwing_l)  tailwing_w/2                 0;               % point 34
        % left vertical tail
          (-boom_length+wing_l/3)             tailwing_w/2                -tail_h_up;       % point 35
          (-boom_length+wing_l/3)             tailwing_w/2                 tail_h_down;     % point 36
          (-boom_length+wing_l/3-tailwing_l)  tailwing_w/2                 tail_h_down;     % point 37
          (-boom_length+wing_l/3-tailwing_l)  tailwing_w/2                -tail_h_up;       % point 38
        % right vertical tail
          (-boom_length+wing_l/3)            -tailwing_w/2                -tail_h_up;       % point 39
          (-boom_length+wing_l/3)            -tailwing_w/2                 tail_h_down;     % point 40
          (-boom_length+wing_l/3-tailwing_l) -tailwing_w/2                 tail_h_down;     % point 41
          (-boom_length+wing_l/3-tailwing_l) -tailwing_w/2                -tail_h_up;       % point 42
        % propeller - pusher configuration
          -fuse_l3                            0                           -prop_size/2;     % point 43
          -fuse_l3                            0                            prop_size/2;     % point 44
          -fuse_l3                           -prop_size/2                  0;               % point 45
          -fuse_l3                            prop_size/2                  0;               % point 46
    ];   

% define faces as a list of vertices numbered above
F = [
        % nose
        1 2 3 NaN;                % face 1
        1 3 4 NaN;                % face 2
        1 4 5 NaN;                % face 3
        1 5 2 NaN;                % face 4
        % fuselage sides
        2 3 7 6;                  % face 5
        3 4 8 7;                  % face 6
        4 5 9 8;                  % face 7
        5 2 6 9;                  % face 8
        % rear fuselage tip
        6 7 10 NaN;               % face 9
        7 8 10 NaN;               % face 10
        8 9 10 NaN;               % face 11
        9 6 10 NaN;               % face 12
        % wing
        11 12 13 14;              % face 13
        % left boom (rod)
        15 16 17 18;              % face 14
        19 20 21 22;              % face 15
        15 16 20 19;              % face 16
        16 17 21 20;              % face 17
        17 18 22 21;              % face 18
        18 15 19 22;              % face 19
        % right boom (rod)
        23 24 25 26;              % face 20
        27 28 29 30;              % face 21
        23 24 28 27;              % face 22
        24 25 29 28;              % face 23
        25 26 30 29;              % face 24
        26 23 27 30;              % face 25
        % horizontal tail
        31 32 33 34;              % face 26
        % vertical tails
        35 36 37 38;              % face 27
        39 40 41 42;              % face 28
        % propeller
        43 44 NaN NaN;            % face 29
        45 46 NaN NaN;            % face 30
    ];
    
% define colors for each face
    red    = [1 0 0];
    green  = [0 1 0];
    blue   = [0 0 1];
    yellow = [1 1 0];
    cyan   = [0 1 1];
    black  = [0 0 0];
    gray   = [0.7 0.7 0.7];
    dgray  = [0.5 0.5 0.5];
colors = [
            % nose (1-4)
            red;
            red;
            red;
            red;
            % front fuselage (5-8)
            gray;
            gray;
            gray;
            gray;
            % rear fuselage (9-12)
            dgray;
            dgray;
            dgray;
            dgray;
            % wing (13)
            blue;
            % left boom (14-19)
            black;
            black;
            black;
            black;
            black;
            black;
            % right boom (20-25)
            black;
            black;
            black;
            black;
            black;
            black;
            % horizontal tail (26)
            yellow;
            % vertical tails (27-28)
            green;
            green; 
            % propeller (29-30)
            cyan;
            cyan;
        ];
end