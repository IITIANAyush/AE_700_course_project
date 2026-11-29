% x_trim is the trimmed state,
% u_trim is the trimmed input
  
% Linearize Simulink model at trimmed conditions
[A_full, B_full, C_full, D_full] = linmod('mavsim_trim', x_trim, u_trim);

% longitudinal states: [u, w, q, theta]
long_states        = [4 6 11 8];                       % u, w, q, theta
long_inputs        = [1 4];                            % delta_e, delta_t

% lateral states: [v, p, r, phi, psi]
lat_states         = [5 10 12 7 9];                    % v, p, r, phi, psi
lat_inputs         = [2 3];                            % delta_a, delta_r

% Assuming output y: [Va; alpha; beta]
long_outputs       = [1 2];                            % Va, alpha
lat_outputs        = [3];                              % beta

% longitudinal system
A_long             = A_full(long_states, long_states);
B_long             = B_full(long_states, long_inputs);
C_long             = C_full(long_outputs, long_states);
D_long             = D_full(long_outputs, long_inputs);

% lateral system
A_lat              = A_full(lat_states, lat_states);
B_lat              = B_full(lat_states, lat_inputs);
C_lat              = C_full(lat_outputs, lat_states);
D_lat              = D_full(lat_outputs, lat_inputs);

% Controllability
Co_long = ctrb(A_long, B_long);
rank_Co_long = rank(Co_long);
Co_lat  = ctrb(A_lat, B_lat);
rank_Co_lat = rank(Co_lat);

% Observability
Ob_long = obsv(A_long, C_long);
rank_Ob_long = rank(Ob_long);
Ob_lat  = obsv(A_lat, C_lat);
rank_Ob_lat = rank(Ob_lat);

% Display
disp('Longitudinal controllability rank:')
disp(rank_Co_long)
disp('Longitudinal observability rank:')
disp(rank_Ob_long)
disp('Lateral controllability rank:')
disp(rank_Co_lat)
disp('Lateral observability rank:')
disp(rank_Ob_lat)

if rank_Co_long == size(A_long,1)
    disp('Longitudinal system is fully controllable')
else
    disp('Longitudinal system is NOT fully controllable')
end

if rank_Ob_long == size(A_long,1)
    disp('Longitudinal system is fully observable')
else
    disp('Longitudinal system is NOT fully observable')
end

if rank_Co_lat == size(A_lat,1)
    disp('Lateral system is fully controllable')
else
    disp('Lateral system is NOT fully controllable')
end

if rank_Ob_lat == size(A_lat,1)
    disp('Lateral system is fully observable')
else
    disp('Lateral system is NOT fully observable')
end

fprintf('rank(ctrb(A_long,B_long)) = %d\n', rank(ctrb(A_long,B_long)));
fprintf('rank(obsv(A_long,C_long)) = %d\n', rank(obsv(A_long,C_long)));

fprintf('rank(ctrb(A_lat,B_lat)) = %d\n', rank(ctrb(A_lat,B_lat)));
fprintf('rank(obsv(A_lat,C_lat)) = %d\n', rank(obsv(A_lat,C_lat)));