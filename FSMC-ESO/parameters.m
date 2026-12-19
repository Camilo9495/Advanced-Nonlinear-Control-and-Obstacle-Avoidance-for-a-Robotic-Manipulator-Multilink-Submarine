function P = parameters()
%% PARAMETERS - System and controller parameters aligned with Chapter 6 and Chapter 5.

    %% Simulation
    P.Ts    = 5e-4;
    P.t_end = 10;
    P.n     = 4;

    %% Mechanical architecture
    P.L      = [0.1000; 0.3120; 0.3064; 0.3542];
    P.R_ws   = 1.0726;
    P.g      = 9.81;

    P.q_min = [-pi;   -2.0; -2.5; -2.5];
    P.q_max = [ pi;    2.0;  2.5;  2.5];

    P.m       = [0.8845; 1.4460; 2.3910; 2.6963];
    P.m_total = sum(P.m);

    P.V_disp  = [6.61e-4; 1.11e-3; 1.88e-3; 2.12e-3];
    P.m_disp  = 1000 * P.V_disp;

    P.I_rigid = [0.00338; 0.05110; 0.07886; 0.10996];
    P.I_added = [0.00628; 0.05089; 0.09111; 0.11636];
    P.I_total = P.I_rigid + P.I_added;

    %% Hydrodynamics
    P.rho     = 1000;
    P.D_drag  = [0.1549; 0.0800; 0.1100; 0.1000];
    P.Cd      = [1.00; 0.90; 0.90; 0.90];
    P.Ca      = [1.00; 0.40; 0.43; 0.37];
    P.cd_drag = [0.00194; 0.08528; 0.10908; 0.17710];

    %% Buoyancy
    P.F_b = [-2.19; -3.26; -5.05; -5.65];

    %% Torque limits per joint
    P.tau_max = [10.6; 19.3; 8.5; 2.5];

    %% Controller gains
    P.k1    = [30; 30; 60; 80];
    P.k2    = [ 2;  2;  3;  5];
    P.gamma = 0.5;
    P.phi_s = 0.01;

    %% Baselines
    P.k1_stw  = [10; 10; 20; 25];
    P.k2_stw  = [80; 80; 150; 200];
    P.phi_stw = 0.01;
    P.phi_bl  = 0.05;

    %% Adaptive slope
    P.lambda0    = [18; 18; 25; 30];
    P.lambda_min = [ 8;  8; 12; 15];
    P.lambda_max = [80; 35; 40; 40];

    %% ESO bandwidth
    P.wo = 15;

    %% Initial conditions
    P.q0  = zeros(P.n, 1);
    P.qd0 = zeros(P.n, 1);

    %% Measurement
    P.encoder_bits   = 14;
    P.q_range        = 2*pi;
    P.vel_filter_tau = 1e-2;

    %% Model mismatch
    P.uncertainty_factor = 0.8;

    %% Ocean current (Part F only; disabled in Parts A-E and G)
    P.current_enabled   = false;
    P.current_window    = [4, 5];
    P.current_magnitude = [0; 1; -1; 0];

    %% Disturbance profile
    P.dist_amp_pre    = 4.0;
    P.dist_dc_step    = 7.0;
    P.dist_freq       = 1.0;
    P.dist_noise_std  = 0.5;
    P.t_step          = 5.0;
    P.apply_step      = false;

    %% Filters
    P.sd_filter_tau = 0.02;
    P.alpha_lambda  = 0.1;

    %% Monte Carlo
    P.n_seeds = 20;
end
