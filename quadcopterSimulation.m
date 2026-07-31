% =========================================================================
% --- DRONE PHYSICAL PARAMETERS ---
% Build: EX1103-8000KV + 65mm bi-blade + TuneRC Iris F118E V3 + 3S 11.1V
% AUW: 136.86g measured | Wheelbase: 118mm (F118E V3 spec)
% =========================================================================

% --- Mass & gravity ---
m         = 0.13686;     % kg  (AUW 136.86g, measured on scale)
g         = 9.81;        % m/s^2

% --- Frame geometry (TuneRC Iris F118E V3) ---
wheelbase = 0.118;       % m
L         = wheelbase / (2*sqrt(2));  % = 0.04172 m arm length

% --- Moments of inertia ---
m_motor  = 0.0037;   % kg per motor
m_prop   = 0.0005;   % kg per prop
m_tip    = m_motor + m_prop;  % 4.2g per tip
m_frame  = 0.0094;   % kg (9.4g)

Ixx = 2*m_tip*L^2 + (1/12)*m_frame*(wheelbase/sqrt(2))^2;
Iyy = Ixx;
Izz = 4*m_tip*L^2 + (1/6) *m_frame*(wheelbase/sqrt(2))^2;

fprintf('=== DRONE PARAMETERS ===\n');
fprintf('  Mass (AUW):  %.5f kg (%.2f g)\n', m, m*1000);
fprintf('  Wheelbase:   %.0f mm\n', wheelbase*1000);
fprintf('  Arm length:  %.2f mm\n', L*1000);
fprintf('  Ixx: %.7f kg*m^2\n', Ixx);
fprintf('  Iyy: %.7f kg*m^2\n', Iyy);
fprintf('  Izz: %.7f kg*m^2\n', Izz);

% =========================================================================
% --- MOTOR & PROPELLER MODEL ---
% =========================================================================
KV        = 8000;            % RPM/V
V_batt    = 11.1;            % V  (3S nominal)
I0        = 0.20;            % A  (no-load current)
KV_rads   = KV * 2*pi/60;   % rad/s/V
omega_max = KV_rads * V_batt; % rad/s (no-load at 11.1V)
tau_motor = 0.015;           % s  (ESC+motor first-order lag)
alpha_motor = 0;             % computed after dt is set (below)
omega_sq_lag = [0; 0; 0; 0];

P_iron = V_batt * I0;
motor_T_N   = [0.36101,0.66021,0.89565,1.09087,1.25862,1.36457];
motor_omega = [3076.5, 4533.3, 5478.7, 6486.1, 7292.1, 9299.1];
motor_kT    = [3.8143e-08,3.2126e-08,2.9839e-08,2.5930e-08,2.3670e-08,1.5780e-08];
motor_kD    = [3.0497e-10,2.1446e-10,1.8899e-10,1.5458e-10,1.3741e-10,7.7301e-11];

T_hover_each = m*g/4;
kT = interp1(motor_T_N, motor_kT, T_hover_each, 'linear', 'extrap');
kD = interp1(motor_T_N, motor_kD, T_hover_each, 'linear', 'extrap');
omega_hover = interp1(motor_T_N, motor_omega, T_hover_each, 'linear', 'extrap');

La = L / sqrt(2);

A = [ kT,      kT,      kT,      kT;
      kT*La,  -kT*La,   kT*La,  -kT*La;
     -kT*La,  -kT*La,   kT*La,   kT*La;
     -kD,      kD,      kD,     -kD  ];

Mixer = inv(A);

fprintf('\n=== MOTOR MODEL (EX1103-8000KV, 65mm bi-blade, 3S) ===\n');
fprintf('  KV:          %g RPM/V\n',  KV);
fprintf('  omega_max:   %.1f rad/s  (%g RPM, no-load)\n', omega_max, KV*V_batt);
fprintf('  kT (hover):  %.4e N/(rad/s)^2\n', kT);
fprintf('  kD (hover):  %.4e N*m/(rad/s)^2\n', kD);
fprintf('  omega_hover: %.1f rad/s  (%.0f RPM,  %.1f%% throttle)\n', ...
        omega_hover, omega_hover*60/(2*pi), omega_hover/omega_max*100);
fprintf('  TWR (max):   %.2f:1\n', 4*139.1/136.86);

t  = 0;
dt = 0.01;   % 10 ms control loop (100 Hz)
alpha_motor = dt / (tau_motor + dt);  % motor lag filter coeff (~0.40)

% =========================================================================
% --- LIMITS & FILTERS
% =========================================================================
angle_limit           = deg2rad(45);
angular_vel_limit     = deg2rad(1080);
max_angle_pos_control = deg2rad(20);
command_limit_pos     = 4.1157;   % N    (T_max - T_hover, physical headroom)
command_limit_att     = 0.1946;   % N*m  (2*kT*La*omega_max^2)
integral_limit        = 5;
T_max                 = 4 * 1.36457;   % N  (4 motors x max thrust)
u_z_max               = T_max - m*g;   % N  (headroom above hover)

% =========================================================================
% --- MPU-9250 (GY-91) ACCURATE IMU MODEL ---
% =========================================================================

% --- GYROSCOPE ---
gyro_fs_deg  = 2000;
gyro_fs_rad  = deg2rad(gyro_fs_deg);
gyro_NSD_deg  = 0.01;
gyro_NSD_rad  = deg2rad(gyro_NSD_deg);
gyro_BW_hz   = 92;
gyro_ODR_hz  = 1000;
decimation   = gyro_ODR_hz * dt;
gyro_noise_std = gyro_NSD_rad * sqrt(gyro_BW_hz / decimation);

gyro_initial_bias_std = deg2rad(5);
gyro_initial_bias     = gyro_initial_bias_std * (2*rand(3,1) - 1);

gyro_temp_coeff_deg   = 0.24;
gyro_dTemp_dt         = 0.1;
gyro_drift_rate_std   = deg2rad(gyro_temp_coeff_deg * gyro_dTemp_dt);
gyro_drift_rate       = gyro_drift_rate_std;

gyro_cross_axis_frac = 0.02;
gyro_cross = eye(3) + gyro_cross_axis_frac * (2*rand(3,3) - 1);
gyro_cross = gyro_cross ./ sum(gyro_cross, 2);

gyro_bias = gyro_initial_bias;

fprintf('\nGyro model (MPU-9250, FS=+/-2000 deg/s):\n');
fprintf('  NSD         = %.4f deg/s/sqrt(Hz)\n', gyro_NSD_deg);
fprintf('  BW (DLPF=2) = %g Hz\n', gyro_BW_hz);
fprintf('  sigma/step  = %.4e rad/s  (dt=%.3fs)\n', gyro_noise_std, dt);
fprintf('  init bias   = [%.3f, %.3f, %.3f] deg/s\n', ...
        rad2deg(gyro_initial_bias(1)), rad2deg(gyro_initial_bias(2)), rad2deg(gyro_initial_bias(3)));

% --- ACCELEROMETER ---
accel_fs_g   = 8;
accel_NSD_g  = 300e-6;
accel_NSD_ms2 = accel_NSD_g * 9.81;
accel_BW_hz  = 94;
accel_ODR_hz  = 1000;
accel_decimation = accel_ODR_hz * dt;
accel_noise_std = accel_NSD_ms2 * sqrt(accel_BW_hz / accel_decimation);

accel_bias_xy_mg = 60;
accel_bias_z_mg  = 80;
accel_bias = [(2*rand-1) * accel_bias_xy_mg * 9.81e-3;
              (2*rand-1) * accel_bias_xy_mg * 9.81e-3;
              (2*rand-1) * accel_bias_z_mg  * 9.81e-3];

accel_temp_coeff_ms2 = 1.5e-3 * 9.81;
accel_drift_rate_std  = accel_temp_coeff_ms2 * gyro_dTemp_dt;
accel_bias_running = accel_bias;

accel_cross_axis_frac = 0.02;
accel_cross = eye(3) + accel_cross_axis_frac * (2*rand(3,3) - 1);
accel_cross = accel_cross ./ sum(accel_cross, 2);

fprintf('\nAccel model (MPU-9250, FS=+/-8g):\n');
fprintf('  NSD         = %g ug/sqrt(Hz)\n', accel_NSD_g*1e6);
fprintf('  BW (DLPF=2) = %g Hz\n', accel_BW_hz);
fprintf('  sigma/step  = %.4e m/s^2  (dt=%.3fs)\n', accel_noise_std, dt);
fprintf('  init bias   = [%.1f, %.1f, %.1f] mg\n', ...
        accel_bias(1)/9.81*1e3, accel_bias(2)/9.81*1e3, accel_bias(3)/9.81*1e3);

% --- COMPLEMENTARY FILTER ---
cf_fc_hz = 0.32;
cf_tau   = 1 / (2 * pi * cf_fc_hz);
alpha_cf = cf_tau / (cf_tau + dt);
phi_cf   = 0;
theta_cf = 0;

fprintf('\nComplementary Filter:\n');
fprintf('  fc        = %.3f Hz\n', cf_fc_hz);
fprintf('  tau       = %.3f s\n',  cf_tau);
fprintf('  alpha_cf  = %.4f\n',    alpha_cf);

% =========================================================================
% --- PID GAINS ---
% =========================================================================
sim_data = struct();
sim_data.Kp_pos = 0.6000;
sim_data.Ki_pos = 0.0500;
sim_data.Kd_pos = 0.1890;
sim_data.Kp_ass = 0.0030;
sim_data.Ki_ass = 0.0030;
sim_data.Kd_ass = 0.000149;

sim_data.z_ref = 2;

% =========================================================================
% --- FEEDFORWARD CONFIGURATION ---
% =========================================================================

USE_FEEDFORWARD = false;  % false = PID only | true = PID + Feedforward
Kff_z = 0.10;
z_ref_prev = 0.01;

if USE_FEEDFORWARD
    fprintf('\n=== FEEDFORWARD: ENABLED  (Kff_z = %.3f N/(m/s)) ===\n', Kff_z);
else
    fprintf('\n=== FEEDFORWARD: DISABLED  (PID only) ===\n');
end

% =========================================================================
% --- ZIEGLER-NICHOLS AUTO-TUNER ---
% =========================================================================

zn_tune_enable = false;
zn_tune_mode   = 'position';

if zn_tune_enable
    fprintf('\n=== ZIEGLER-NICHOLS AUTO-TUNER ===\n');
    fprintf('Mode: %s\n\n', zn_tune_mode);

    zn_dt       = dt;
    zn_t_max    = 40.0;
    zn_window   = 10.0;
    zn_found    = false;
    zn_Ku       = 0;
    zn_Tu       = 0;

    if strcmp(zn_tune_mode, 'position')
        fprintf('Sweeping Kp_pos (Ki=0, Kd=0)...\n');
        fprintf('%8s %14s %10s %12s\n', 'Kp', 'Oscillating', 'Tu (s)', 'Amp (m)');
        fprintf('%s\n', repmat('-',1,50));

        for zn_Kp = 0.5 : 0.25 : 20.0
            zn_z=0.01; zn_vz=0.0; zn_z_hist=[]; zn_t_hist=[];

            for zn_i = 1 : round(zn_t_max/zn_dt)
                zn_t_now = zn_i * zn_dt;
                zn_ez    = sim_data.z_ref - zn_z;
                zn_uz    = max(min(zn_Kp*zn_ez, u_z_max), -u_z_max);
                zn_T     = max(min(zn_uz + m*g, T_max), 0);
                zn_az    = zn_T/m - g;
                zn_vz    = zn_vz + zn_az*zn_dt;
                zn_z     = max(zn_z + zn_vz*zn_dt, 0);
                zn_z_hist(end+1) = zn_z;
                zn_t_hist(end+1) = zn_t_now;
            end

            zn_mask  = zn_t_hist >= (zn_t_max - zn_window);
            zn_sig   = zn_z_hist(zn_mask) - sim_data.z_ref;
            zn_cross = find(zn_sig(1:end-1).*zn_sig(2:end) < 0);

            if length(zn_cross) >= 6
                zn_half_periods = diff(zn_t_hist(zn_mask(1)+zn_cross-1));
                zn_cv = std(zn_half_periods) / mean(zn_half_periods);
                zn_amp = max(abs(zn_sig));
                zn_amp_first = max(abs(zn_sig(1:floor(end/2))));
                zn_amp_last  = max(abs(zn_sig(floor(end/2):end)));
                zn_sustained = (zn_cv < 0.3) && (zn_amp_last > 0.5*zn_amp_first);

                if zn_sustained && ~zn_found
                    zn_Tu_est = 2 * mean(zn_half_periods);
                    fprintf('%8.2f %14s %10.3f %12.4f  <-- Ku found!\n', ...
                            zn_Kp, 'YES ***', zn_Tu_est, zn_amp);
                    zn_found = true;
                    zn_Ku    = zn_Kp;
                    zn_Tu    = zn_Tu_est;
                    break;
                else
                    fprintf('%8.2f %14s %10.3f %12.4f\n', ...
                            zn_Kp, 'no', 2*mean(zn_half_periods), zn_amp);
                end
            else
                fprintf('%8.2f %14s\n', zn_Kp, 'no (no oscillation)');
            end
        end

        if zn_found
            zn_Kp_zn  = 0.6  * zn_Ku;
            zn_Ki_zn  = 2.0  * zn_Kp_zn / zn_Tu;
            zn_Kd_zn  = zn_Kp_zn * zn_Tu / 8.0;
            zn_Kp_con = 0.4  * zn_Ku;
            zn_Ki_con = 0.05;
            zn_Kd_con = zn_Kp_con * zn_Tu / 8.0;

            fprintf('\n--- ZN POSITION RESULTS ---\n');
            fprintf('  Ku = %.4f,  Tu = %.4f s\n', zn_Ku, zn_Tu);
            fprintf('  Standard ZN  (25%% overshoot): Kp=%.4f  Ki=%.4f  Kd=%.4f\n', ...
                    zn_Kp_zn, zn_Ki_zn, zn_Kd_zn);
            fprintf('  Conservative (drone-safe):    Kp=%.4f  Ki=%.4f  Kd=%.4f\n', ...
                    zn_Kp_con, zn_Ki_con, zn_Kd_con);
            fprintf('\n  Recommended: use Conservative values.\n');
            fprintf('  To apply: update Kp_pos, Ki_pos, Kd_pos above.\n\n');
        else
            fprintf('  Ku not found in sweep range. Increase sweep limit.\n');
        end

    elseif strcmp(zn_tune_mode, 'attitude')
        fprintf('Sweeping Kp_att (Ki=0, Kd=0), 5 deg step input...\n');
        fprintf('%10s %14s %10s %12s\n', 'Kp_att', 'Oscillating', 'Tu (s)', 'Amp (deg)');
        fprintf('%s\n', repmat('-',1,52));

        zn_phi_d = deg2rad(5);

        for zn_Kp = 0.001 : 0.001 : 0.3
            zn_phi=0; zn_p=0; zn_p_filt=0;
            zn_phi_hist=[]; zn_t_hist=[];

            for zn_i = 1 : round(zn_t_max/zn_dt)
                zn_t_now = zn_i * zn_dt;
                zn_ephi  = zn_phi_d - zn_phi;
                zn_tau   = max(min(zn_Kp*zn_ephi, command_limit_att), -command_limit_att);
                zn_pdot  = max(min(zn_tau/Ixx, deg2rad(1080)/zn_dt), -deg2rad(1080)/zn_dt);
                zn_p     = max(min(zn_p + zn_pdot*zn_dt, deg2rad(1080)), -deg2rad(1080));
                zn_p_filt= 0.95*zn_p_filt + 0.05*zn_p;
                zn_phi   = max(min(zn_phi + zn_p*zn_dt, deg2rad(45)), -deg2rad(45));
                zn_phi_hist(end+1) = zn_phi;
                zn_t_hist(end+1)   = zn_t_now;
            end

            zn_mask  = zn_t_hist >= (zn_t_max - zn_window);
            zn_sig   = zn_phi_hist(zn_mask) - zn_phi_d;
            zn_cross = find(zn_sig(1:end-1).*zn_sig(2:end) < 0);

            if length(zn_cross) >= 6
                zn_half_periods = diff(zn_t_hist(zn_mask(1)+zn_cross-1));
                zn_cv  = std(zn_half_periods) / mean(zn_half_periods);
                zn_amp = max(abs(zn_sig));
                zn_amp_first = max(abs(zn_sig(1:floor(end/2))));
                zn_amp_last  = max(abs(zn_sig(floor(end/2):end)));
                zn_sustained = (zn_cv < 0.3) && (zn_amp_last > 0.5*zn_amp_first);

                if zn_sustained && ~zn_found
                    zn_Tu_est = 2 * mean(zn_half_periods);
                    fprintf('%10.4f %14s %10.4f %12.2f  <-- Ku found!\n', ...
                            zn_Kp, 'YES ***', zn_Tu_est, rad2deg(zn_amp));
                    zn_found = true;
                    zn_Ku    = zn_Kp;
                    zn_Tu    = zn_Tu_est;
                    break;
                end
            end
        end

        if zn_found
            zn_Kp_zn  = 0.6  * zn_Ku;
            zn_Ki_zn  = 2.0  * zn_Kp_zn / zn_Tu;
            zn_Kd_zn  = zn_Kp_zn * zn_Tu / 8.0;
            zn_Kp_con = 0.4  * zn_Ku;
            zn_Ki_con = 0.003;
            zn_Kd_con = zn_Kp_con * zn_Tu / 8.0;

            fprintf('\n--- ZN ATTITUDE RESULTS ---\n');
            fprintf('  Ku = %.5f,  Tu = %.5f s\n', zn_Ku, zn_Tu);
            fprintf('  Standard ZN:     Kp=%.6f  Ki=%.6f  Kd=%.6f\n', ...
                    zn_Kp_zn, zn_Ki_zn, zn_Kd_zn);
            fprintf('  Conservative:    Kp=%.6f  Ki=%.6f  Kd=%.6f\n', ...
                    zn_Kp_con, zn_Ki_con, zn_Kd_con);
            fprintf('\n  Recommended: use Conservative values.\n');
            fprintf('  To apply: update Kp_ass, Ki_ass, Kd_ass above.\n\n');
        else
            fprintf('  Ku not found. Increase sweep limit.\n');
        end
    end

    fprintf('=== TUNER COMPLETE. Set zn_tune_enable=false to run simulation. ===\n\n');
end

% =========================================================================
% --- PERFORMANCE TEST PLAN ---
%
% TEST_ID = 'A'  Step response (no wind)
% TEST_ID = 'B'  Single controlled gust
% TEST_ID = 'C'  Sustained wind (integral/steady-state test)
% TEST_ID = ''   Normal interactive mode
% =========================================================================

TEST_ID = 'A';

tA_z_start    = 0.5;
tA_z_target   = 2.0;
tA_step_time  = 5.0;
tA_run_time   = 60.0;

tB_z_target   = 2.0;
tB_settle_time = 10.0;
tB_gust_speed  = 5.0;
tB_gust_dir    = 90;
tB_gust_dur    = 3.0;
tB_run_time    = 60.0;

tC_z_target    = 2.0;
tC_settle_time = 10.0;
tC_wind_speed  = 5.0;
tC_wind_dir    = 90;
tC_wind_dur    = 20.0;
tC_run_time    = 60.0;

% Initial z value (matches state variable initialisation below)
z_initial = 0.01;

% =========================================================================
% Default controlled_gusts defined BEFORE the test preset block
% =========================================================================
WIND_MODE = 3;   % 1=none, 2=controlled, 3=random

controlled_gusts = [
    5.0,  3.0,  5.0,   90;
   12.0,  4.0,  8.0,  180;
   20.0,  2.0,  3.0,   45;
];

% Apply test preset (may override controlled_gusts and WIND_MODE)
if strcmp(TEST_ID,'A')
    WIND_MODE_override = 1;
    test_run_time      = tA_run_time;
    fprintf('\n=== TEST PLAN: TEST A — Step Response (no wind) ===\n');
    fprintf('  Step: z=%.1fm -> z=%.1fm at t=%.1fs\n', tA_z_start, tA_z_target, tA_step_time);
    fprintf('  Run duration: %.0fs\n\n', tA_run_time);
elseif strcmp(TEST_ID,'B')
    WIND_MODE_override = 2;
    test_run_time      = tB_run_time;
    controlled_gusts   = [tB_settle_time, tB_gust_dur, tB_gust_speed, tB_gust_dir];
    fprintf('\n=== TEST PLAN: TEST B — Single Gust Disturbance ===\n');
    fprintf('  Gust: %.1f km/h @ %.0fdeg for %.1fs, fires at t=%.1fs\n', ...
            tB_gust_speed, tB_gust_dir, tB_gust_dur, tB_settle_time);
    fprintf('  Run duration: %.0fs\n\n', tB_run_time);
elseif strcmp(TEST_ID,'C')
    WIND_MODE_override = 2;
    test_run_time      = tC_run_time;
    controlled_gusts   = [tC_settle_time, tC_wind_dur, tC_wind_speed, tC_wind_dir];
    fprintf('\n=== TEST PLAN: TEST C — Sustained Wind (integral test) ===\n');
    fprintf('  Wind: %.1f km/h @ %.0fdeg for %.1fs, starts at t=%.1fs\n', ...
            tC_wind_speed, tC_wind_dir, tC_wind_dur, tC_settle_time);
    fprintf('  Run duration: %.0fs\n\n', tC_run_time);
else
    WIND_MODE_override = -1;
    test_run_time      = Inf;
end

if WIND_MODE_override >= 0
    WIND_MODE = WIND_MODE_override;
end
fprintf('Wind test mode: %d', WIND_MODE);
if     WIND_MODE == 1, fprintf(' (no wind)\n');
elseif WIND_MODE == 2, fprintf(' (controlled -- %d gusts defined)\n', size(controlled_gusts,1));
elseif WIND_MODE == 3, fprintf(' (random)\n');
end

% --- State Variables ---
x = 0; y = 0; z = z_initial;
vx = 0; vy = 0; vz = 0;
phi = 0; theta = 0; psi = 0;
p = 0; q = 0; r = 0;

sim_data.x_ref = 0;
sim_data.y_ref = 0;
sim_data.z_ref = 2;
psi_ref = 0;

% --- Aerodynamic drag ---
rho_air         = 1.225;
Cd_drone        = 1.0;
A_frontal       = 0.118 * 0.020;
wind_drag_coeff = 0.5 * rho_air * Cd_drone * A_frontal;
wind_torque_coeff_roll  = wind_drag_coeff * L;
wind_torque_coeff_pitch = wind_drag_coeff * L;
wind_torque_coeff_yaw   = wind_drag_coeff * L * 1.5;

% --- Wind state ---
wind_active    = false;
wind_start     = 0;
wind_duration  = 0;
wind_speed_kmh = 0;
wind_direction = 0;
controlled_gust_index = 1;
next_wind_time = rand * (4 - 2) + 2;

% --- PID state ---
integral_pos = [0; 0; 0];
integral_ass = [0; 0; 0];
last_integral_reset = 0;
integral_reset_interval = Inf;
tau = [0; 0; 0];
sim_data.p_filt = 0;
sim_data.q_filt = 0;
sim_data.r_filt = 0;
sim_data.alpha_d = 0.95;

% --- Plot data vectors ---
t_vec = [];
P_pos_vec = []; I_pos_vec = []; D_pos_vec = [];
P_ass_vec = []; I_ass_vec = []; D_ass_vec = [];
ex_vec = []; ey_vec = []; ez_vec = [];
ephi_vec = []; etheta_vec = []; epsi_vec = [];
phi_true_vec  = [];
phi_gyro_vec  = [];
phi_accel_vec = [];
phi_cf_vec    = [];
omega1_vec = []; omega2_vec = []; omega3_vec = []; omega4_vec = [];
uff_vec = [];

% --- Full-history buffers ---
fh_t      = [];
fh_z      = [];
fh_ez     = [];
fh_phi    = [];
fh_theta  = [];
fh_psi    = [];
fh_ephi   = [];
fh_etheta = [];
fh_epsi   = [];
fh_uff    = [];

% =========================================================================
% --- FIGURE SETUP ---
% =========================================================================

fig_drone = figure('Position', [50, 100, 600, 600], 'Name', 'Quadrotor Simulation');
h_drone  = plot3(0, 0, 0, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
hold on;
h_arm1   = plot3([0 0], [0 0], [0 0], 'b-', 'LineWidth', 2);
h_arm2   = plot3([0 0], [0 0], [0 0], 'b-', 'LineWidth', 2);
h_target = plot3(sim_data.x_ref, sim_data.y_ref, sim_data.z_ref, 'g*', 'MarkerSize', 10);
h_wind_arrow = quiver3(0, 0, 0, 0, 0, 0, 'k-', 'LineWidth', 2, 'MaxHeadSize', 0.5);
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
if USE_FEEDFORWARD
    title('Quadrotor Simulation  [PID + FEEDFORWARD]');
else
    title('Quadrotor Simulation  [PID ONLY]');
end
grid on; axis([-1 1 -1 1 0 5]);
h_wind_label = text(-0.8, -0.8, 0, 'Wind: 0 km/h, Direction: 0 deg', 'FontSize', 10, 'Color', 'k');

fig_pid = figure('Position', [680, 100, 600, 600], 'Name', 'PID Term Plots');
T_window = 10;
subplot(3,2,1); h_P_pos = plot(NaN,NaN,'r-','LineWidth',2); xlabel('Time (s)'); ylabel('P_pos'); title('Proportional (pos)'); grid on;
subplot(3,2,3); h_I_pos = plot(NaN,NaN,'g-','LineWidth',2); xlabel('Time (s)'); ylabel('I_pos'); title('Integral (pos)'); grid on;
subplot(3,2,5); h_D_pos = plot(NaN,NaN,'b-','LineWidth',2); xlabel('Time (s)'); ylabel('D_pos'); title('Derivative (pos)'); grid on;
subplot(3,2,2); h_P_ass = plot(NaN,NaN,'r-','LineWidth',2); xlabel('Time (s)'); ylabel('P_att'); title('Proportional (att)'); grid on;
subplot(3,2,4); h_I_ass = plot(NaN,NaN,'g-','LineWidth',2); xlabel('Time (s)'); ylabel('I_att'); title('Integral (att)'); grid on;
subplot(3,2,6); h_D_ass = plot(NaN,NaN,'b-','LineWidth',2); xlabel('Time (s)'); ylabel('D_att'); title('Derivative (att)'); grid on;

fig_error = figure('Position', [1310, 100, 600, 600], 'Name', 'Error Plots');
subplot(3,2,1); h_ex     = plot(NaN,NaN,'r-','LineWidth',1.5); xlabel('Time (s)'); ylabel('e_x (m)');      title('Position Error X'); grid on;
subplot(3,2,3); h_ey     = plot(NaN,NaN,'g-','LineWidth',1.5); xlabel('Time (s)'); ylabel('e_y (m)');      title('Position Error Y'); grid on;
subplot(3,2,5); h_ez     = plot(NaN,NaN,'b-','LineWidth',1.5); xlabel('Time (s)'); ylabel('e_z (m)');      title('Position Error Z'); grid on;
subplot(3,2,2); h_ephi   = plot(NaN,NaN,'r-','LineWidth',1.5); xlabel('Time (s)'); ylabel('e_\phi (rad)'); title('Roll Error (\phi)'); grid on;
subplot(3,2,4); h_etheta = plot(NaN,NaN,'g-','LineWidth',1.5); xlabel('Time (s)'); ylabel('e_\theta (rad)');title('Pitch Error (\theta)'); grid on;
subplot(3,2,6); h_epsi   = plot(NaN,NaN,'b-','LineWidth',1.5); xlabel('Time (s)'); ylabel('e_\psi (rad)'); title('Yaw Error (\psi)'); grid on;

fig_imu = figure('Position', [50, 750, 900, 300], 'Name', 'IMU + Complementary Filter - Roll (phi)');
subplot(1,3,1);
h_phi_gyro  = plot(NaN,NaN,'b-','LineWidth',1.5); hold on;
h_phi_true1 = plot(NaN,NaN,'k--','LineWidth',1);
xlabel('Time (s)'); ylabel('phi (rad)'); title('Gyroscope (drift over time)');
legend('Gyro estimate','True angle','Location','best'); grid on;

subplot(1,3,2);
h_phi_accel = plot(NaN,NaN,'r-','LineWidth',1.5); hold on;
h_phi_true2 = plot(NaN,NaN,'k--','LineWidth',1);
xlabel('Time (s)'); ylabel('phi (rad)'); title('Accelerometer (noisy)');
legend('Accel estimate','True angle','Location','best'); grid on;

subplot(1,3,3);
h_phi_cf    = plot(NaN,NaN,'g-','LineWidth',2); hold on;
h_phi_true3 = plot(NaN,NaN,'k--','LineWidth',1);
xlabel('Time (s)'); ylabel('phi (rad)');
title(sprintf('Complementary Filter (\\alpha=%.2f)', alpha_cf));
legend('CF estimate','True angle','Location','best'); grid on;

phi_gyro_integrated = 0;

fig_motors = figure('Position', [980, 750, 700, 300], 'Name', 'Motor Speeds (rad/s)');
subplot(2,2,1); h_om1 = plot(NaN,NaN,'r-','LineWidth',1.5); hold on;
yline(omega_max,'k--','\omega_{max}','LabelHorizontalAlignment','left');
xlabel('t (s)'); ylabel('\omega_1 (rad/s)'); title('M1 - Front-Left (CCW)'); grid on;
subplot(2,2,2); h_om2 = plot(NaN,NaN,'b-','LineWidth',1.5); hold on;
yline(omega_max,'k--','\omega_{max}','LabelHorizontalAlignment','left');
xlabel('t (s)'); ylabel('\omega_2 (rad/s)'); title('M2 - Front-Right (CW)'); grid on;
subplot(2,2,3); h_om3 = plot(NaN,NaN,'m-','LineWidth',1.5); hold on;
yline(omega_max,'k--','\omega_{max}','LabelHorizontalAlignment','left');
xlabel('t (s)'); ylabel('\omega_3 (rad/s)'); title('M3 - Rear-Left (CW)'); grid on;
subplot(2,2,4); h_om4 = plot(NaN,NaN,'g-','LineWidth',1.5); hold on;
yline(omega_max,'k--','\omega_{max}','LabelHorizontalAlignment','left');
xlabel('t (s)'); ylabel('\omega_4 (rad/s)'); title('M4 - Rear-Right (CCW)'); grid on;

% --- Sliders ---
sim_data.text_kp_pos = uicontrol('Parent',fig_drone,'Style','text','Position',[50,70,120,20],'String',sprintf('Kp_pos: %.1f',sim_data.Kp_pos));
uicontrol('Parent',fig_drone,'Style','slider','Position',[50,50,120,20],'Min',0,'Max',2.0,'Value',sim_data.Kp_pos,'Callback',@(src,~)quadcopter_pid_ui_callbacks('updateKpPos',src,fig_drone));
sim_data.text_ki_pos = uicontrol('Parent',fig_drone,'Style','text','Position',[180,70,120,20],'String',sprintf('Ki_pos: %.3f',sim_data.Ki_pos));
uicontrol('Parent',fig_drone,'Style','slider','Position',[180,50,120,20],'Min',0,'Max',0.5,'Value',sim_data.Ki_pos,'Callback',@(src,~)quadcopter_pid_ui_callbacks('updateKiPos',src,fig_drone));
sim_data.text_kd_pos = uicontrol('Parent',fig_drone,'Style','text','Position',[310,70,120,20],'String',sprintf('Kd_pos: %.3f',sim_data.Kd_pos));
uicontrol('Parent',fig_drone,'Style','slider','Position',[310,50,120,20],'Min',0,'Max',1.0,'Value',sim_data.Kd_pos,'Callback',@(src,~)quadcopter_pid_ui_callbacks('updateKdPos',src,fig_drone));
sim_data.text_kp_ass = uicontrol('Parent',fig_drone,'Style','text','Position',[50,30,120,20],'String',sprintf('Kp_att: %.4f',sim_data.Kp_ass));
uicontrol('Parent',fig_drone,'Style','slider','Position',[50,10,120,20],'Min',0,'Max',0.02,'Value',sim_data.Kp_ass,'Callback',@(src,~)quadcopter_pid_ui_callbacks('updateKpAss',src,fig_drone));
sim_data.text_ki_ass = uicontrol('Parent',fig_drone,'Style','text','Position',[180,30,120,20],'String',sprintf('Ki_att: %.4f',sim_data.Ki_ass));
uicontrol('Parent',fig_drone,'Style','slider','Position',[180,10,120,20],'Min',0,'Max',0.02,'Value',sim_data.Ki_ass,'Callback',@(src,~)quadcopter_pid_ui_callbacks('updateKiAss',src,fig_drone));
sim_data.text_kd_ass = uicontrol('Parent',fig_drone,'Style','text','Position',[310,30,120,20],'String',sprintf('Kd_att: %.5f',sim_data.Kd_ass));
uicontrol('Parent',fig_drone,'Style','slider','Position',[310,10,120,20],'Min',0,'Max',0.001,'Value',sim_data.Kd_ass,'Callback',@(src,~)quadcopter_pid_ui_callbacks('updateKdAss',src,fig_drone));

set(fig_drone, 'UserData', sim_data);

% =========================================================================
% --- MAIN SIMULATION LOOP ---
% =========================================================================
while ishandle(fig_drone) && ishandle(fig_pid) && ishandle(fig_error) && ishandle(fig_imu) && ishandle(fig_motors)

    current_sim_data = get(fig_drone, 'UserData');
    t = t + dt;

    x_ref = current_sim_data.x_ref;
    y_ref = current_sim_data.y_ref;
    z_ref = current_sim_data.z_ref;

    % --- Setpoint sequencer ---
    if strcmp(TEST_ID,'A')
        if t < tA_step_time
            current_sim_data.z_ref = tA_z_start;
        else
            current_sim_data.z_ref = tA_z_target;
        end
        set(fig_drone,'UserData',current_sim_data);
    elseif strcmp(TEST_ID,'B') || strcmp(TEST_ID,'C')
        if strcmp(TEST_ID,'B')
            current_sim_data.z_ref = tB_z_target;
        else
            current_sim_data.z_ref = tC_z_target;
        end
        set(fig_drone,'UserData',current_sim_data);
    end

    x_ref = current_sim_data.x_ref;
    y_ref = current_sim_data.y_ref;
    z_ref = current_sim_data.z_ref;

    % Auto-stop
    if t >= test_run_time
        fprintf('\n[TEST PLAN] Run time %.0fs reached. Stopping simulation.\n', test_run_time);
        try, close(fig_drone);  end
        try, close(fig_pid);    end
        try, close(fig_error);  end
        try, close(fig_imu);    end
        try, close(fig_motors); end
        break;
    end

    % Integral reset (disabled by default)
    if t - last_integral_reset >= integral_reset_interval
        integral_pos = [0;0;0];
        integral_ass = [0;0;0];
        last_integral_reset = t;
    end

    % --- Wind ---
    tau_wind_rot = [0;0;0];
    F_wind       = [0;0;0];

    if WIND_MODE == 1
        wind_active = false;
        set(h_wind_label,'String','Wind: OFF (test mode 1)');

    elseif WIND_MODE == 2
        if ~wind_active && controlled_gust_index <= size(controlled_gusts,1)
            gust = controlled_gusts(controlled_gust_index,:);
            if t >= gust(1)
                wind_active    = true;
                wind_start     = t;
                wind_duration  = gust(2);
                wind_speed_kmh = gust(3);
                wind_direction = gust(4);
                fprintf('\n[MODE 2] Gust %d: %.1f km/h @ %.0fdeg for %.1fs (t=%.2fs)\n', ...
                        controlled_gust_index, wind_speed_kmh, wind_direction, wind_duration, t);
                set(h_wind_label,'String',sprintf('Wind: %.1f km/h @ %.0f deg (controlled)', ...
                    wind_speed_kmh, wind_direction));
            end
        end
        if wind_active && (t - wind_start) >= wind_duration
            wind_active = false;
            controlled_gust_index = controlled_gust_index + 1;
            set(h_wind_label,'String','Wind: 0 km/h (between gusts)');
            if controlled_gust_index > size(controlled_gusts,1)
                fprintf('[MODE 2] All controlled gusts complete.\n');
            end
        end

    elseif WIND_MODE == 3
        if ~wind_active && t >= next_wind_time
            wind_active    = true;
            wind_start     = t;
            wind_duration  = rand*(5-2)+2;
            wind_speed_kmh = rand*(5-2)+2;
            wind_direction = rand*360;
            fprintf('\n[MODE 3] Random gust: %.1f km/h @ %.0fdeg for %.1fs (t=%.2fs)\n', ...
                    wind_speed_kmh, wind_direction, wind_duration, t);
            set(h_wind_label,'String',sprintf('Wind: %.1f km/h @ %.0fdeg (random)', ...
                wind_speed_kmh, wind_direction));
        elseif wind_active && (t - wind_start) >= wind_duration
            wind_active = false;
            set(h_wind_label,'String','Wind: 0 km/h');
            next_wind_time = t + rand*(4-2)+2;
        end
    end

    if wind_active
        wind_speed_ms = wind_speed_kmh * 0.2778;
        F_drag_mag    = wind_drag_coeff * wind_speed_ms^2;
        F_wind = [F_drag_mag*cosd(wind_direction); F_drag_mag*sind(wind_direction); 0];
        tau_wind_rot(1) = wind_torque_coeff_roll  * wind_speed_ms^2 * sind(wind_direction);
        tau_wind_rot(2) = wind_torque_coeff_pitch * wind_speed_ms^2 * cosd(wind_direction);
        tau_wind_rot(3) = wind_torque_coeff_yaw   * wind_speed_ms^2 * (rand-0.5)*2;
    end

    % =====================================================================
    % --- POSITION PID ---
    % =====================================================================
    e_pos        = [x_ref-x; y_ref-y; z_ref-z];
    integral_pos = integral_pos + e_pos*dt;
    integral_pos = max(min(integral_pos,integral_limit),-integral_limit);
    d_pos        = [vx;vy;vz];

    P_pos = current_sim_data.Kp_pos * e_pos;
    I_pos = current_sim_data.Ki_pos * integral_pos;
    D_pos = current_sim_data.Kd_pos * (-d_pos);

    u_pos = P_pos + I_pos + D_pos;
    u_pos = max(min(u_pos,command_limit_pos),-command_limit_pos);

    phi_d   = atan2(-u_pos(2), g*m);
    theta_d = atan2( u_pos(1), g*m);
    phi_d   = max(min(phi_d,   max_angle_pos_control),-max_angle_pos_control);
    theta_d = max(min(theta_d, max_angle_pos_control),-max_angle_pos_control);
    psi_d   = psi_ref;

    % =====================================================================
    % --- FEEDFORWARD TERM (altitude only) ---
    % =====================================================================
    z_ref_dot = (z_ref - z_ref_prev) / dt;
    z_ref_prev = z_ref;

    if USE_FEEDFORWARD
        u_ff_z = Kff_z * z_ref_dot;
    else
        u_ff_z = 0;
    end
    u_ff_z = max(min(u_ff_z, command_limit_pos), -command_limit_pos);

    % --- Rotational Dynamics ---
    total_torques = tau + tau_wind_rot;

    p_dot = (total_torques(1) + (Iyy-Izz)*q*r) / Ixx;
    q_dot = (total_torques(2) + (Izz-Ixx)*p*r) / Iyy;
    r_dot = (total_torques(3) + (Ixx-Iyy)*p*q) / Izz;

    p_dot = max(min(p_dot,angular_vel_limit/dt),-angular_vel_limit/dt);
    q_dot = max(min(q_dot,angular_vel_limit/dt),-angular_vel_limit/dt);
    r_dot = max(min(r_dot,angular_vel_limit/dt),-angular_vel_limit/dt);

    p = p + p_dot*dt;
    q = q + q_dot*dt;
    r = r + r_dot*dt;

    p = max(min(p,angular_vel_limit),-angular_vel_limit);
    q = max(min(q,angular_vel_limit),-angular_vel_limit);
    r = max(min(r,angular_vel_limit),-angular_vel_limit);

    current_sim_data.p_filt = current_sim_data.alpha_d*current_sim_data.p_filt + (1-current_sim_data.alpha_d)*p;
    current_sim_data.q_filt = current_sim_data.alpha_d*current_sim_data.q_filt + (1-current_sim_data.alpha_d)*q;
    current_sim_data.r_filt = current_sim_data.alpha_d*current_sim_data.r_filt + (1-current_sim_data.alpha_d)*r;
    set(fig_drone,'UserData',current_sim_data);

    % =====================================================================
    % --- THRUST COMMAND ---
    % =====================================================================
    T_desired = u_pos(3) + m*g + u_ff_z;
    T_desired = max(T_desired, 0);

    % --- Motor Mixer ---
    wrench_desired     = [T_desired; tau(1); tau(2); tau(3)];
    omega_sq_commanded = Mixer * wrench_desired;
    omega_sq_commanded = max(0, min(omega_sq_commanded, omega_max^2));

    omega_sq_lag     = (1-alpha_motor)*omega_sq_lag + alpha_motor*omega_sq_commanded;
    omega_sq_clamped = max(0, min(omega_sq_lag, omega_max^2));
    omega_motors     = sqrt(omega_sq_clamped);

    wrench_actual = A * omega_sq_clamped;
    T_actual      = wrench_actual(1);
    tau_actual    = wrench_actual(2:4);
    tau           = tau_actual;

    % --- Rotation matrix ---
    R = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi)+sin(phi)*sin(psi);
         cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi);
         -sin(theta),         sin(phi)*cos(theta),                            cos(phi)*cos(theta)];

    % --- Translational Dynamics ---
    acc = (R * [0;0;T_actual] + F_wind) / m - [0;0;g];

    vx = vx + acc(1)*dt;
    vy = vy + acc(2)*dt;
    vz = vz + acc(3)*dt;

    x = x + vx*dt;
    y = y + vy*dt;
    z = z + vz*dt;
    z = max(z, 0);

    % --- Euler angles ---
    omega_to_eulerrate = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
                          0, cos(phi),            -sin(phi);
                          0, sin(phi)/cos(theta),  cos(phi)/cos(theta)];
    euler_rates = omega_to_eulerrate * [p;q;r];

    phi   = phi   + euler_rates(1)*dt;
    theta = theta + euler_rates(2)*dt;
    psi   = psi   + euler_rates(3)*dt;

    phi   = max(min(phi,  angle_limit),-angle_limit);
    theta = max(min(theta,angle_limit),-angle_limit);
    psi   = atan2(sin(psi), cos(psi));

    % =====================================================================
    % --- IMU ---
    % =====================================================================
    R_imu = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi)+sin(phi)*sin(psi);
             cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi);
             -sin(theta),         sin(phi)*cos(theta),                            cos(phi)*cos(theta)];

    omega_true   = [p; q; r];
    omega_coupled = gyro_cross * omega_true;
    gyro_bias    = gyro_bias + gyro_drift_rate * sqrt(dt) * randn(3,1);
    gyro_bias    = max(min(gyro_bias, gyro_fs_rad), -gyro_fs_rad);
    gyro_noise   = gyro_noise_std * randn(3,1);
    gyro_meas    = omega_coupled + gyro_bias + gyro_noise;
    gyro_meas    = max(min(gyro_meas, gyro_fs_rad), -gyro_fs_rad);

    gyro_p = gyro_meas(1);
    gyro_q = gyro_meas(2);
    gyro_r = gyro_meas(3);

    g_body  = R_imu' * [0; 0; g];
    a_true  = g_body + R_imu' * acc;
    a_coupled = accel_cross * a_true;
    accel_bias_running = accel_bias_running + accel_drift_rate_std * sqrt(dt) * randn(3,1);
    accel_bias_running = max(min(accel_bias_running, accel_fs_g*9.81), -accel_fs_g*9.81);
    accel_noise  = accel_noise_std * randn(3,1);
    accel_meas   = a_coupled + accel_bias_running + accel_noise;
    accel_meas   = max(min(accel_meas, accel_fs_g*9.81), -accel_fs_g*9.81);

    accel_x = accel_meas(1);
    accel_y = accel_meas(2);
    accel_z = accel_meas(3);

    phi_accel   = atan2(accel_y, accel_z);
    theta_accel = atan2(-accel_x, sqrt(accel_y^2 + accel_z^2));

    accel_magnitude = norm(accel_meas);
    accel_threshold = 0.3 * 9.81;
    if abs(accel_magnitude - 9.81) < accel_threshold
        alpha_effective = alpha_cf;
    else
        alpha_effective = 1.0;
    end

    phi_cf   = alpha_effective * (phi_cf   + gyro_p*dt) + (1-alpha_effective) * phi_accel;
    theta_cf = alpha_effective * (theta_cf + gyro_q*dt) + (1-alpha_effective) * theta_accel;

    phi_gyro_integrated = phi_gyro_integrated + gyro_p*dt;

    % =====================================================================
    % --- ATTITUDE PID ---
    % =====================================================================
    e_ass    = [phi_d - phi_cf; theta_d - theta_cf; psi_d - psi];
    e_ass(3) = atan2(sin(e_ass(3)), cos(e_ass(3)));

    integral_ass = integral_ass + e_ass*dt;
    integral_ass = max(min(integral_ass,integral_limit),-integral_limit);
    d_ass = [current_sim_data.p_filt; current_sim_data.q_filt; current_sim_data.r_filt];

    P_ass = current_sim_data.Kp_ass * e_ass;
    I_ass = current_sim_data.Ki_ass * integral_ass;
    D_ass = current_sim_data.Kd_ass * (-d_ass);

    tau = P_ass + I_ass + D_ass;
    tau = max(min(tau,command_limit_att),-command_limit_att);

    % --- Store plot data ---
    t_vec     = [t_vec, t];
    P_pos_vec = [P_pos_vec, P_pos(3)]; I_pos_vec = [I_pos_vec, I_pos(3)]; D_pos_vec = [D_pos_vec, D_pos(3)];
    P_ass_vec = [P_ass_vec, P_ass(1)]; I_ass_vec = [I_ass_vec, I_ass(1)]; D_ass_vec = [D_ass_vec, D_ass(1)];
    ex_vec    = [ex_vec,    e_pos(1)]; ey_vec    = [ey_vec,    e_pos(2)]; ez_vec    = [ez_vec,    e_pos(3)];
    ephi_vec  = [ephi_vec,  e_ass(1)]; etheta_vec= [etheta_vec,e_ass(2)]; epsi_vec  = [epsi_vec,  e_ass(3)];
    phi_true_vec  = [phi_true_vec,  phi];
    phi_gyro_vec  = [phi_gyro_vec,  phi_gyro_integrated];
    phi_accel_vec = [phi_accel_vec, phi_accel];
    phi_cf_vec    = [phi_cf_vec,    phi_cf];
    omega1_vec = [omega1_vec, omega_motors(1)];
    omega2_vec = [omega2_vec, omega_motors(2)];
    omega3_vec = [omega3_vec, omega_motors(3)];
    omega4_vec = [omega4_vec, omega_motors(4)];
    uff_vec    = [uff_vec,    u_ff_z];

    % --- Full-history log ---
    fh_t      = [fh_t,      t];
    fh_z      = [fh_z,      z];
    fh_ez     = [fh_ez,     e_pos(3)];
    fh_phi    = [fh_phi,    phi];
    fh_theta  = [fh_theta,  theta];
    fh_psi    = [fh_psi,    psi];
    fh_ephi   = [fh_ephi,   e_ass(1)];
    fh_etheta = [fh_etheta, e_ass(2)];
    fh_epsi   = [fh_epsi,   e_ass(3)];
    fh_uff    = [fh_uff,    u_ff_z];

    % Sliding time window
    idx = t_vec >= (t - T_window);
    t_vec     = t_vec(idx);
    P_pos_vec = P_pos_vec(idx); I_pos_vec = I_pos_vec(idx); D_pos_vec = D_pos_vec(idx);
    P_ass_vec = P_ass_vec(idx); I_ass_vec = I_ass_vec(idx); D_ass_vec = D_ass_vec(idx);
    ex_vec    = ex_vec(idx);    ey_vec    = ey_vec(idx);    ez_vec    = ez_vec(idx);
    ephi_vec  = ephi_vec(idx);  etheta_vec= etheta_vec(idx);epsi_vec  = epsi_vec(idx);
    phi_true_vec  = phi_true_vec(idx);  phi_gyro_vec  = phi_gyro_vec(idx);
    phi_accel_vec = phi_accel_vec(idx); phi_cf_vec    = phi_cf_vec(idx);
    omega1_vec = omega1_vec(idx); omega2_vec = omega2_vec(idx);
    omega3_vec = omega3_vec(idx); omega4_vec = omega4_vec(idx);
    uff_vec    = uff_vec(idx);

    % --- Update PID plots ---
    set(h_P_pos,'XData',t_vec,'YData',P_pos_vec); set(h_I_pos,'XData',t_vec,'YData',I_pos_vec); set(h_D_pos,'XData',t_vec,'YData',D_pos_vec);
    set(h_P_ass,'XData',t_vec,'YData',P_ass_vec); set(h_I_ass,'XData',t_vec,'YData',I_ass_vec); set(h_D_ass,'XData',t_vec,'YData',D_ass_vec);
    for h = [h_P_pos,h_I_pos,h_D_pos,h_P_ass,h_I_ass,h_D_ass]
        set(get(h,'Parent'),'XLim',[max(0,t-T_window), max(t,T_window)]);
    end

    graph_limit_pid = 50;
    if ~isempty(P_pos_vec)
        mins = [max(min(P_pos_vec),-graph_limit_pid), max(min(I_pos_vec),-graph_limit_pid), max(min(D_pos_vec),-graph_limit_pid), ...
                max(min(P_ass_vec),-graph_limit_pid), max(min(I_ass_vec),-graph_limit_pid), max(min(D_ass_vec),-graph_limit_pid)];
        maxs = [min(max(P_pos_vec), graph_limit_pid), min(max(I_pos_vec), graph_limit_pid), min(max(D_pos_vec), graph_limit_pid), ...
                min(max(P_ass_vec), graph_limit_pid), min(max(I_ass_vec), graph_limit_pid), min(max(D_ass_vec), graph_limit_pid)];
        hs   = [h_P_pos, h_I_pos, h_D_pos, h_P_ass, h_I_ass, h_D_ass];
        pads = [1,1,1,0.1,0.1,0.1];
        for k = 1:6
            lo = mins(k); hi = maxs(k);
            if lo >= hi, lo = hi - 0.1; end
            set(get(hs(k),'Parent'),'YLim',[lo-pads(k), hi+pads(k)]);
        end
    end

    % --- Update error plots ---
    set(h_ex,'XData',t_vec,'YData',ex_vec);     set(h_ey,'XData',t_vec,'YData',ey_vec);     set(h_ez,'XData',t_vec,'YData',ez_vec);
    set(h_ephi,'XData',t_vec,'YData',ephi_vec); set(h_etheta,'XData',t_vec,'YData',etheta_vec); set(h_epsi,'XData',t_vec,'YData',epsi_vec);
    for h = [h_ex,h_ey,h_ez,h_ephi,h_etheta,h_epsi]
        set(get(h,'Parent'),'XLim',[max(0,t-T_window), max(t,T_window)]);
    end

    % --- Update IMU plots ---
    set(h_phi_gyro, 'XData',t_vec,'YData',phi_gyro_vec);
    set(h_phi_true1,'XData',t_vec,'YData',phi_true_vec);
    set(h_phi_accel,'XData',t_vec,'YData',phi_accel_vec);
    set(h_phi_true2,'XData',t_vec,'YData',phi_true_vec);
    set(h_phi_cf,   'XData',t_vec,'YData',phi_cf_vec);
    set(h_phi_true3,'XData',t_vec,'YData',phi_true_vec);
    xlim_imu = [max(0,t-T_window), max(t,T_window)];
    set(get(h_phi_gyro, 'Parent'),'XLim',xlim_imu);
    set(get(h_phi_accel,'Parent'),'XLim',xlim_imu);
    set(get(h_phi_cf,   'Parent'),'XLim',xlim_imu);

    % --- Update motor speed plots ---
    xlim_mot = [max(0,t-T_window), max(t,T_window)];
    ylim_mot = [0, omega_max*1.05];
    set(h_om1,'XData',t_vec,'YData',omega1_vec); set(get(h_om1,'Parent'),'XLim',xlim_mot,'YLim',ylim_mot);
    set(h_om2,'XData',t_vec,'YData',omega2_vec); set(get(h_om2,'Parent'),'XLim',xlim_mot,'YLim',ylim_mot);
    set(h_om3,'XData',t_vec,'YData',omega3_vec); set(get(h_om3,'Parent'),'XLim',xlim_mot,'YLim',ylim_mot);
    set(h_om4,'XData',t_vec,'YData',omega4_vec); set(get(h_om4,'Parent'),'XLim',xlim_mot,'YLim',ylim_mot);

    % --- Drone animation ---
    arm1_rotated = R * [L;0;0];
    arm2_rotated = R * [0;L;0];
    set(h_drone,'XData',x,'YData',y,'ZData',z);
    set(h_arm1,'XData',[x-arm1_rotated(1) x+arm1_rotated(1)],'YData',[y-arm1_rotated(2) y+arm1_rotated(2)],'ZData',[z-arm1_rotated(3) z+arm1_rotated(3)]);
    set(h_arm2,'XData',[x-arm2_rotated(1) x+arm2_rotated(1)],'YData',[y-arm2_rotated(2) y+arm2_rotated(2)],'ZData',[z-arm2_rotated(3) z+arm2_rotated(3)]);
    set(h_target,'XData',x_ref,'YData',y_ref,'ZData',z_ref);

    if wind_active
        arrow_scale = wind_speed_kmh / 8;
        set(h_wind_arrow,'XData',x,'YData',y,'ZData',z,'UData',arrow_scale*cosd(wind_direction),'VData',arrow_scale*sind(wind_direction),'WData',0,'Visible','on');
    else
        set(h_wind_arrow,'Visible','off');
    end

    drawnow limitrate;
end

% =========================================================================
% --- POST-RUN METRIC COMPUTATION ---
% =========================================================================
fprintf('\n[POST-RUN] TEST_ID="%s"  fh_t length=%d\n', TEST_ID, length(fh_t));

if ~isempty(TEST_ID) && ~isempty(fh_t)

    band_pct = 0.05;

    % =====================================================================
    % --- TEST A: Step Response ---
    % =====================================================================
    if strcmp(TEST_ID, 'A')

        idx_step = fh_t >= tA_step_time;
        t_seg    = fh_t(idx_step) - tA_step_time;
        z_seg    = fh_z(idx_step);

        M = step_response_metrics(t_seg, z_seg, tA_z_start, tA_z_target, band_pct);

        if USE_FEEDFORWARD
            title_str = sprintf('Step Response: %.1f\\rightarrow%.1fm  [PID + FF,  Kff\\_z=%.2f]', ...
                tA_z_start, tA_z_target, Kff_z);
        else
            title_str = sprintf('Step Response: %.1f\\rightarrow%.1fm  [PID Only]', ...
                tA_z_start, tA_z_target);
        end

        draw_step_response_figure( ...
            'System: T — Step Response', ...
            [150, 250, 850, 500], ...
            t_seg, z_seg, tA_z_start, tA_z_target, M, ...
            title_str, 'Time (seconds)', '');

    % =====================================================================
    % --- TEST B: Gust Disturbance ---
    % =====================================================================
    elseif strcmp(TEST_ID, 'B')

        % --- (1) Initial step response figure (t=0 to gust onset) ---
        idx_climb = fh_t <= tB_settle_time;
        t_climb   = fh_t(idx_climb);
        z_climb   = fh_z(idx_climb);

        M_step = step_response_metrics(t_climb, z_climb, z_initial, tB_z_target, band_pct);

        if USE_FEEDFORWARD
            title_step = sprintf('Step Response (pre-gust): %.2f\\rightarrow%.1fm  [PID + FF,  Kff\\_z=%.2f]', ...
                z_initial, tB_z_target, Kff_z);
        else
            title_step = sprintf('Step Response (pre-gust): %.2f\\rightarrow%.1fm  [PID Only]', ...
                z_initial, tB_z_target);
        end

        draw_step_response_figure( ...
            'System: T — Step Response (Test B, pre-gust)', ...
            [150, 750, 850, 450], ...
            t_climb, z_climb, z_initial, tB_z_target, M_step, ...
            title_step, 'Time (seconds)', ...
            sprintf('Note: gust fires at t=%.1fs (not shown in this window)', tB_settle_time));

        % --- (2) Gust disturbance figure ---
        gust_t0 = tB_settle_time;
        gust_t1 = tB_settle_time + tB_gust_dur;
        t_rel   = fh_t - gust_t0;

        figure('Position', [150, 250, 850, 550], ...
            'Name', 'System: T — Gust Response', 'Color', 'w');

        idx_gust      = fh_t >= gust_t0 & fh_t <= gust_t1 + 10;
        orig_idx_gust = find(idx_gust);
        ez_gust  = fh_ez(orig_idx_gust);
        t_gust   = t_rel(orig_idx_gust);

        idx_after     = fh_t >= gust_t1;
        ez_after      = fh_ez(idx_after);
        t_after       = t_rel(idx_after);
        outside_after = find(abs(ez_after) > 0.05);
        if isempty(outside_after)
            recovery_time = 0;
        elseif outside_after(end)+1 > length(t_after)
            recovery_time = NaN;
        else
            recovery_time = t_after(outside_after(end)+1);
        end

        subplot(2,1,1);
        h_z = plot(t_rel, fh_z, 'b-', 'LineWidth', 2); hold on; grid on;
        h_tgt  = plot([min(t_rel) max(t_rel)], [tB_z_target tB_z_target], 'k--', 'LineWidth', 1.5);
        h_band = plot([min(t_rel) max(t_rel)], [tB_z_target+0.05 tB_z_target+0.05], 'r--', 'LineWidth', 0.8);
        plot([min(t_rel) max(t_rel)], [tB_z_target-0.05 tB_z_target-0.05], 'r--', 'LineWidth', 0.8);
        fill([min(t_rel) max(t_rel) max(t_rel) min(t_rel)], ...
             [tB_z_target+0.05 tB_z_target+0.05 tB_z_target-0.05 tB_z_target-0.05], ...
             [0.85 0.85 0.95], 'EdgeColor', 'none', 'FaceAlpha', 0.35);
        yl_z = [min(fh_z)-0.1 max(fh_z)+0.3];
        h_gust_region = patch([0 tB_gust_dur tB_gust_dur 0], ...
              [yl_z(1) yl_z(1) yl_z(2) yl_z(2)], ...
              [1 0.9 0.9], 'FaceAlpha', 0.3, 'EdgeColor', 'none');

        max_dev  = max(abs(ez_gust));
        [~, i_dev] = max(abs(ez_gust));
        i_dev_orig = orig_idx_gust(i_dev);

        if ~isempty(i_dev_orig)
            text(t_gust(i_dev) + 0.5, fh_z(i_dev_orig), ...
                {sprintf('System: T'), ...
                 sprintf('Max deviation: %.4f m', max_dev), ...
                 sprintf('Recovery time (seconds): %.3f', recovery_time)}, ...
                'FontSize', 9, 'FontName', 'FixedWidth', ...
                'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], ...
                'Margin', 5, 'VerticalAlignment', 'bottom');
        end
        legend([h_z, h_tgt, h_band, h_gust_region], ...
            {'z(t)', 'Target', '\pm0.05m band', 'Gust region'}, 'Location', 'best', 'FontSize', 9);
        ylabel('Altitude (m)', 'FontSize', 11);
        title(sprintf('Gust Response: %.1f km/h @ %.0f deg for %.1fs', ...
            tB_gust_speed, tB_gust_dir, tB_gust_dur), 'FontSize', 13);
        ylim(yl_z);

        subplot(2,1,2);
        h_roll = plot(t_rel, rad2deg(fh_phi), 'r-', 'LineWidth', 1.5); hold on; grid on;
        h_gust_region2 = patch([0 tB_gust_dur tB_gust_dur 0], [-50 -50 50 50], ...
              [1 0.9 0.9], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
        h_zero = plot([min(t_rel) max(t_rel)], [0 0], 'k--', 'LineWidth', 0.8);
        max_roll_gust = rad2deg(max(abs(fh_phi(orig_idx_gust))));
        text(t_gust(1) + 0.5, max(rad2deg(fh_phi(orig_idx_gust)))*0.8, ...
            {sprintf('System: T'), sprintf('Max roll: %.2f deg', max_roll_gust)}, ...
            'FontSize', 9, 'FontName', 'FixedWidth', ...
            'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], 'Margin', 5);
        legend([h_roll, h_gust_region2, h_zero], ...
            {'Roll \phi(t)', 'Gust region', 'Zero'}, 'Location', 'best', 'FontSize', 9);
        xlabel('Time relative to gust onset (seconds)', 'FontSize', 11);
        ylabel('Roll (deg)', 'FontSize', 11);

    % =====================================================================
    % --- TEST C: Sustained Wind ---
    % =====================================================================
    elseif strcmp(TEST_ID, 'C')

        % --- (1) Initial step response figure (t=0 to wind onset) ---
        idx_climb = fh_t <= tC_settle_time;
        t_climb   = fh_t(idx_climb);
        z_climb   = fh_z(idx_climb);

        M_step = step_response_metrics(t_climb, z_climb, z_initial, tC_z_target, band_pct);

        if USE_FEEDFORWARD
            title_step = sprintf('Step Response (pre-wind): %.2f\\rightarrow%.1fm  [PID + FF,  Kff\\_z=%.2f]', ...
                z_initial, tC_z_target, Kff_z);
        else
            title_step = sprintf('Step Response (pre-wind): %.2f\\rightarrow%.1fm  [PID Only]', ...
                z_initial, tC_z_target);
        end

        draw_step_response_figure( ...
            'System: T — Step Response (Test C, pre-wind)', ...
            [150, 750, 850, 450], ...
            t_climb, z_climb, z_initial, tC_z_target, M_step, ...
            title_step, 'Time (seconds)', ...
            sprintf('Note: sustained wind starts at t=%.1fs (not shown in this window)', tC_settle_time));

        % --- (2) Wind disturbance figure ---
        wind_t0 = tC_settle_time;
        wind_t1 = tC_settle_time + tC_wind_dur;

        figure('Position', [150, 250, 850, 550], ...
            'Name', 'System: T — Wind Response', 'Color', 'w');

        subplot(2,1,1);
        h_z = plot(fh_t, fh_z, 'b-', 'LineWidth', 2); hold on; grid on;
        h_tgt  = plot([min(fh_t) max(fh_t)], [tC_z_target tC_z_target], 'k--', 'LineWidth', 1.5);
        h_band = plot([min(fh_t) max(fh_t)], [tC_z_target+0.05 tC_z_target+0.05], 'r--', 'LineWidth', 0.8);
        plot([min(fh_t) max(fh_t)], [tC_z_target-0.05 tC_z_target-0.05], 'r--', 'LineWidth', 0.8);
        fill([min(fh_t) max(fh_t) max(fh_t) min(fh_t)], ...
             [tC_z_target+0.05 tC_z_target+0.05 tC_z_target-0.05 tC_z_target-0.05], ...
             [0.85 0.85 0.95], 'EdgeColor', 'none', 'FaceAlpha', 0.35);
        yl_z = [min(fh_z)-0.1 max(fh_z)+0.3];
        h_wind_region = patch([wind_t0 wind_t1 wind_t1 wind_t0], ...
              [yl_z(1) yl_z(1) yl_z(2) yl_z(2)], ...
              [1 0.9 0.9], 'FaceAlpha', 0.3, 'EdgeColor', 'none');

        idx_wind = find(fh_t >= wind_t0 & fh_t <= wind_t1);
        max_dev  = max(abs(fh_ez(idx_wind)));
        idx_ss_w = fh_t >= (wind_t1-5) & fh_t <= wind_t1;
        ss_during = mean(fh_ez(idx_ss_w));

        text(wind_t0 + 1, max(fh_z(idx_wind)), ...
            {sprintf('System: T'), ...
             sprintf('Max deviation: %.4f m', max_dev), ...
             sprintf('SS error (wind): %.4f m', ss_during)}, ...
            'FontSize', 9, 'FontName', 'FixedWidth', ...
            'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], ...
            'Margin', 5, 'VerticalAlignment', 'bottom');
        legend([h_z, h_tgt, h_band, h_wind_region], ...
            {'z(t)', 'Target', '\pm0.05m band', 'Wind region'}, 'Location', 'best', 'FontSize', 9);
        ylabel('Altitude (m)', 'FontSize', 11);
        title(sprintf('Sustained Wind: %.1f km/h @ %.0f deg for %.1fs', ...
            tC_wind_speed, tC_wind_dir, tC_wind_dur), 'FontSize', 13);
        ylim(yl_z);

        subplot(2,1,2);
        h_roll = plot(fh_t, rad2deg(fh_phi), 'r-', 'LineWidth', 1.5); hold on; grid on;
        h_wind_region2 = patch([wind_t0 wind_t1 wind_t1 wind_t0], [-50 -50 50 50], ...
              [1 0.9 0.9], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
        h_zero = plot([min(fh_t) max(fh_t)], [0 0], 'k--', 'LineWidth', 0.8);
        max_roll_w = rad2deg(max(abs(fh_phi(idx_wind))));
        text(wind_t0 + 1, max(rad2deg(fh_phi(idx_wind)))*0.8, ...
            {sprintf('System: T'), sprintf('Max roll: %.2f deg', max_roll_w)}, ...
            'FontSize', 9, 'FontName', 'FixedWidth', ...
            'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], 'Margin', 5);
        legend([h_roll, h_wind_region2, h_zero], ...
            {'Roll \phi(t)', 'Wind region', 'Zero'}, 'Location', 'best', 'FontSize', 9);
        xlabel('Time (seconds)', 'FontSize', 11);
        ylabel('Roll (deg)', 'FontSize', 11);
    end

    % =====================================================================
    % --- PRINTED METRICS ---
    % =====================================================================
    fprintf('\n');
    fprintf('=========================================================\n');
    if USE_FEEDFORWARD
        fprintf('  PERFORMANCE METRICS — Test %s  [PID + FF, Kff_z=%.2f]\n', TEST_ID, Kff_z);
    else
        fprintf('  PERFORMANCE METRICS — Test %s  [PID ONLY]\n', TEST_ID);
    end
    fprintf('=========================================================\n');

    % =====================================================================
    % TEST A METRICS
    % =====================================================================
    if strcmp(TEST_ID,'A')
        idx_step  = fh_t >= tA_step_time;
        t_step    = fh_t(idx_step) - tA_step_time;
        z_step    = fh_z(idx_step);
        ez_step   = fh_ez(idx_step);

        M = step_response_metrics(t_step, z_step, tA_z_start, tA_z_target, band_pct);

        idx_ss   = fh_t >= (fh_t(end) - 5.0);
        ss_error = mean(fh_ez(idx_ss));

        max_roll  = rad2deg(max(abs(fh_phi)));
        max_pitch = rad2deg(max(abs(fh_theta)));

        peak_ff   = max(abs(fh_uff));
        energy_ff = sum(fh_uff.^2) * dt;

        fprintf('\n  POSITION LOOP — step %.1fm -> %.1fm\n', tA_z_start, tA_z_target);
        fprintf('  %-32s %8.3f s\n',   'Rise time (10%%-90%%):', M.rise_time);
        fprintf('  %-32s %8.3f m  (%5.1f%%)\n', 'Overshoot:', M.overshoot_m, M.overshoot_pct);
        fprintf('  %-32s %8.3f s\n',   'Settling time (+-5%% band):', M.settle_time);
        fprintf('  %-32s %8.4f m\n',   'Steady-state error (last 5s):', ss_error);
        fprintf('\n  ATTITUDE LOOP (during step)\n');
        fprintf('  %-32s %8.2f deg\n', 'Max roll excursion:', max_roll);
        fprintf('  %-32s %8.2f deg\n', 'Max pitch excursion:', max_pitch);
        fprintf('\n  FEEDFORWARD\n');
        fprintf('  %-32s %8s\n',       'FF enabled:', mat2str(USE_FEEDFORWARD));
        fprintf('  %-32s %8.4f N\n',   'Peak FF thrust (u_ff_z):', peak_ff);
        fprintf('  %-32s %8.4f N^2*s\n','FF energy:', energy_ff);

    % =====================================================================
    % TEST B METRICS
    % =====================================================================
    elseif strcmp(TEST_ID,'B')
        gust_t0 = tB_settle_time;
        gust_t1 = tB_settle_time + tB_gust_dur;

        % --- Initial step metrics (t=0 -> gust onset) ---
        idx_climb = fh_t <= tB_settle_time;
        t_climb   = fh_t(idx_climb);
        z_climb   = fh_z(idx_climb);

        M_step = step_response_metrics(t_climb, z_climb, z_initial, tB_z_target, band_pct);

        idx_ss_pre  = fh_t >= (gust_t0 - 3.0) & fh_t < gust_t0;
        ss_pre      = mean(fh_ez(idx_ss_pre));

        % --- Gust disturbance metrics ---
        idx_gust      = fh_t >= gust_t0 & fh_t <= gust_t1 + 10;
        orig_idx_gust = find(idx_gust);
        t_gust_rel    = fh_t(orig_idx_gust) - gust_t0;
        ez_gust       = fh_ez(orig_idx_gust);

        max_dev_z      = max(abs(ez_gust));
        max_roll_gust  = rad2deg(max(abs(fh_phi(orig_idx_gust))));
        max_pitch_gust = rad2deg(max(abs(fh_theta(orig_idx_gust))));

        recover_band  = 0.05;
        idx_after     = fh_t >= gust_t1;
        t_after       = fh_t(idx_after) - gust_t1;
        ez_after      = fh_ez(idx_after);
        outside_after = find(abs(ez_after) > recover_band);
        if isempty(outside_after)
            recovery_time = 0;
        elseif outside_after(end) + 1 > length(t_after)
            recovery_time = NaN;
        else
            recovery_time = t_after(outside_after(end) + 1);
        end

        fprintf('\n  INITIAL STEP — %.2fm -> %.1fm (before gust)\n', z_initial, tB_z_target);
        fprintf('  %-32s %8.3f s\n',   'Rise time (10%%-90%%):', M_step.rise_time);
        fprintf('  %-32s %8.3f m  (%5.1f%%)\n', 'Overshoot:', M_step.overshoot_m, M_step.overshoot_pct);
        fprintf('  %-32s %8.3f s\n',   'Settling time (+-5%% band):', M_step.settle_time);
        fprintf('  %-32s %8.4f m\n',   'Steady-state error (pre-gust 3s):', ss_pre);
        fprintf('\n  DISTURBANCE — Gust %.1f km/h @ %.0fdeg for %.1fs\n', ...
                tB_gust_speed, tB_gust_dir, tB_gust_dur);
        fprintf('  %-32s %8.4f m\n',   'Max z deviation during gust:', max_dev_z);
        fprintf('  %-32s %8.3f s\n',   'Recovery time (to +-0.05m):', recovery_time);
        fprintf('\n  ATTITUDE (during gust)\n');
        fprintf('  %-32s %8.2f deg\n', 'Max roll excursion:', max_roll_gust);
        fprintf('  %-32s %8.2f deg\n', 'Max pitch excursion:', max_pitch_gust);

    % =====================================================================
    % TEST C METRICS
    % =====================================================================
    elseif strcmp(TEST_ID,'C')
        wind_t0 = tC_settle_time;
        wind_t1 = tC_settle_time + tC_wind_dur;

        % --- Initial step metrics (t=0 -> wind onset) ---
        idx_climb = fh_t <= tC_settle_time;
        t_climb   = fh_t(idx_climb);
        z_climb   = fh_z(idx_climb);

        M_step = step_response_metrics(t_climb, z_climb, z_initial, tC_z_target, band_pct);

        idx_ss_pre = fh_t >= (wind_t0 - 3.0) & fh_t < wind_t0;
        ss_pre     = mean(fh_ez(idx_ss_pre));

        % --- Wind disturbance metrics ---
        idx_ss_wind = fh_t >= (wind_t1 - 5.0) & fh_t <= wind_t1;
        if any(idx_ss_wind)
            ss_during = mean(fh_ez(idx_ss_wind));
        else
            ss_during = NaN;
        end

        idx_wind  = fh_t >= wind_t0 & fh_t <= wind_t1;
        max_dev   = max(abs(fh_ez(idx_wind)));
        ez_wind   = fh_ez(idx_wind);
        ez_trend  = ez_wind(end) - ez_wind(1);

        idx_after  = fh_t > wind_t1;
        if any(idx_after)
            t_after    = fh_t(idx_after) - wind_t1;
            ez_after   = fh_ez(idx_after);
            recover_band  = 0.05;
            outside_after = find(abs(ez_after) > recover_band);
            if isempty(outside_after)
                recovery_time = 0;
            elseif outside_after(end) + 1 > length(t_after)
                recovery_time = NaN;
            else
                recovery_time = t_after(outside_after(end) + 1);
            end
        else
            recovery_time = NaN;
        end

        max_roll_w  = rad2deg(max(abs(fh_phi(idx_wind))));
        max_pitch_w = rad2deg(max(abs(fh_theta(idx_wind))));

        fprintf('\n  INITIAL STEP — %.2fm -> %.1fm (before wind)\n', z_initial, tC_z_target);
        fprintf('  %-34s %8.3f s\n',   'Rise time (10%%-90%%):', M_step.rise_time);
        fprintf('  %-34s %8.3f m  (%5.1f%%)\n', 'Overshoot:', M_step.overshoot_m, M_step.overshoot_pct);
        fprintf('  %-34s %8.3f s\n',   'Settling time (+-5%% band):', M_step.settle_time);
        fprintf('  %-34s %8.4f m\n',   'Steady-state error (pre-wind 3s):', ss_pre);
        fprintf('\n  DISTURBANCE — Sustained wind %.1f km/h @ %.0fdeg for %.1fs\n', ...
                tC_wind_speed, tC_wind_dir, tC_wind_dur);
        fprintf('  %-34s %8.4f m\n',   'Max z deviation during wind:', max_dev);
        fprintf('  %-34s %8.4f m\n',   'Steady-state z error (last 5s of wind):', ss_during);
        fprintf('  %-34s %8.4f m\n',   'Error trend over wind period:', ez_trend);
        fprintf('    (negative = Ki correcting; near zero = not correcting)\n');
        fprintf('  %-34s %8.3f s\n',   'Post-wind recovery time:', recovery_time);
        fprintf('\n  ATTITUDE (during wind)\n');
        fprintf('  %-34s %8.2f deg\n', 'Max roll excursion:', max_roll_w);
        fprintf('  %-34s %8.2f deg\n', 'Max pitch excursion:', max_pitch_w);
    end

    fprintf('=========================================================\n\n');

else
    if isempty(TEST_ID)
        fprintf('[POST-RUN] No test active (TEST_ID is empty).\n');
    else
        fprintf('[POST-RUN] No data recorded. Check that all five figure windows opened.\n');
    end
end

% =========================================================================
% --- LOCAL FUNCTIONS  (must appear after all script code in MATLAB)
% =========================================================================

function M = step_response_metrics(t_seg, z_seg, z_from, z_to, band_pct)
% Computes rise time, overshoot, settling time for a step segment.
    step_size = z_to - z_from;
    band      = band_pct * abs(step_size);

    z10 = z_from + 0.10 * step_size;
    z90 = z_from + 0.90 * step_size;
    i10 = find(z_seg >= z10, 1, 'first');
    i90 = find(z_seg >= z90, 1, 'first');
    if ~isempty(i10) && ~isempty(i90)
        rise_time = t_seg(i90) - t_seg(i10);
    else
        rise_time = NaN;
    end

    [z_peak, i_peak] = max(z_seg);
    t_peak        = t_seg(i_peak);
    overshoot_m   = max(0, z_peak - z_to);
    overshoot_pct = 100 * overshoot_m / abs(step_size);

    ez_seg = z_seg - z_to;
    settled = abs(ez_seg) <= band;
    outside = find(~settled);
    if isempty(outside)
        settle_time = 0;
    elseif outside(end) + 1 > length(t_seg)
        settle_time = NaN;
    else
        settle_time = t_seg(outside(end) + 1);
    end

    M.rise_time    = rise_time;
    M.overshoot_m  = overshoot_m;
    M.overshoot_pct= overshoot_pct;
    M.settle_time  = settle_time;
    M.z_peak       = z_peak;
    M.t_peak       = t_peak;
    M.i10          = i10;
    M.i90          = i90;
    M.z10          = z10;
    M.z90          = z90;
    M.band         = band;
    M.step_size    = step_size;
end

function draw_step_response_figure(fig_name, fig_pos, t_seg, z_seg, ...
                                   z_from, z_to, M, title_str, x_label, note_str)
% Draws a step response figure consistent with Test A's style.
    figure('Position', fig_pos, 'Name', fig_name, 'Color', 'w');

    h_resp = plot(t_seg, z_seg, 'b-', 'LineWidth', 2); hold on;
    plot([0 max(t_seg)], [z_to z_to],           'k--', 'LineWidth', 1.5);
    h_ub   = plot([0 max(t_seg)], [z_to+M.band z_to+M.band], 'r--', 'LineWidth', 0.8);
             plot([0 max(t_seg)], [z_to-M.band z_to-M.band], 'r--', 'LineWidth', 0.8);
    fill([0 max(t_seg) max(t_seg) 0], ...
         [z_to+M.band z_to+M.band z_to-M.band z_to-M.band], ...
         [0.85 0.85 0.95], 'EdgeColor', 'none', 'FaceAlpha', 0.35);

    z_ref_line = z_from + (t_seg >= 0) * M.step_size;
    h_step_ref = plot(t_seg, z_ref_line, 'g-.', 'LineWidth', 1.2);

    grid on; box on;

    % Peak marker
    plot(M.t_peak, M.z_peak, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    plot([M.t_peak M.t_peak], [z_to M.z_peak], 'r:', 'LineWidth', 1);

    % Rise time markers
    if ~isnan(M.rise_time) && ~isempty(M.i10) && ~isempty(M.i90)
        plot([t_seg(M.i10) t_seg(M.i90)], [M.z10 M.z10], 'k-', 'LineWidth', 1.2);
        plot(t_seg(M.i10), M.z10, 'k>', 'MarkerSize', 5, 'MarkerFaceColor', 'k');
        plot(t_seg(M.i90), M.z90, 'k<', 'MarkerSize', 5, 'MarkerFaceColor', 'k');
    end

    % Settle marker
    if ~isnan(M.settle_time) && M.settle_time > 0
        i_settle = find(t_seg >= M.settle_time, 1, 'first');
        if ~isempty(i_settle)
            plot(M.settle_time, z_seg(i_settle), 'ms', 'MarkerSize', 7, 'MarkerFaceColor', 'm');
        end
    end

    % Annotation: overshoot
    text(M.t_peak + max(t_seg)*0.03, M.z_peak, ...
        {sprintf('System: T'), ...
         sprintf('Peak amplitude: %.3f', M.z_peak), ...
         sprintf('Overshoot (%%): %.1f', M.overshoot_pct), ...
         sprintf('At time (seconds): %.3f', M.t_peak)}, ...
        'FontSize', 9, 'FontName', 'FixedWidth', ...
        'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], ...
        'Margin', 5, 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');

    % Annotation: rise time
    if ~isnan(M.rise_time) && ~isempty(M.i90)
        text(t_seg(M.i90) + max(t_seg)*0.03, M.z90, ...
            {sprintf('System: T'), ...
             sprintf('Rise time (seconds): %.3f', M.rise_time)}, ...
            'FontSize', 9, 'FontName', 'FixedWidth', ...
            'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], ...
            'Margin', 5, 'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
    end

    % Annotation: settling time
    if ~isnan(M.settle_time) && M.settle_time > 0
        text(M.settle_time + max(t_seg)*0.03, z_to - M.band, ...
            {sprintf('System: T'), ...
             sprintf('Settling time (seconds): %.3f', M.settle_time)}, ...
            'FontSize', 9, 'FontName', 'FixedWidth', ...
            'BackgroundColor', [1 1 0.85], 'EdgeColor', [0.4 0.4 0.4], ...
            'Margin', 5, 'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
    end

    % Extra note (e.g. disturbance warning)
    if ~isempty(note_str)
        text(max(t_seg)*0.02, z_from + M.step_size*0.08, note_str, ...
            'FontSize', 8, 'Color', [0.5 0 0], 'FontName', 'FixedWidth', ...
            'BackgroundColor', [1 0.93 0.93], 'EdgeColor', [0.7 0.3 0.3], 'Margin', 4);
    end

    xlabel(x_label, 'FontSize', 12);
    ylabel('Amplitude', 'FontSize', 12);
    title(title_str, 'FontSize', 13);
    legend([h_resp, ...
            findobj(gca,'LineStyle','--','Color','k'), ...
            h_ub, h_step_ref], ...
        {'Response z(t)', 'Target', '\pm5% band', 'Step command'}, ...
        'Location', 'southeast', 'FontSize', 9);
    xlim([0, max(t_seg)]);
    ylim([z_from - 0.2, M.z_peak + 0.4]);
end

