% Advanced BMS Control Simulation with Fault Injection
% For 600km Range EV with 4WD, Gearbox, and eCVT Integration
% Author: Frank Ouma
% Date: August 03, 2025
% Uses ECM, adds controls

clear; clc; close all;

%% Section 1: Parameter Initialization (Extended from Lesson 1)
% Battery Params
NomCap = 100; % Ah
NomV = 400; % V
R0 = 0.01; % Ohm
R1 = 0.005; R2 = 0.01;
C1 = 1000; C2 = 5000;
Tau1 = R1*C1; Tau2 = R2*C2;
SoC_vec = 0:0.1:1;
OCV_vec = 3.2 + 0.8*SoC_vec + 0.2*SoC_vec.^2 - 0.1*SoC_vec.^3;
OCV_func = @(SoC) interp1(SoC_vec, OCV_vec, SoC, 'spline') * (NomV / 3.7);

% Thermal Params
T_amb = 25; % C
Alpha_T = 0.005;
h_conv = 10; % W/m^2K
A_pack = 2; % m^2
mC = 1000; % J/K (pack thermal capacity)

% Control Params
T_ref = 30; % Target temp (C)
u_max = 100; % Max cooling effort (e.g., fan PWM %)
MPC_horizon = 10; % Steps
w1 = 1; w2 = 0.1; % MPC weights (temp error vs control effort)

% Balancing: Assume 4 parallel groups, initial imbalance
NumGroups = 4;
SoC_groups_init = [0.98, 0.99, 1.00, 1.01]; % Imbalanced SoCs
Bal_eff = 0.9; % Balancing efficiency

% Fault Params
Fault_time = 1800; % s, inject overcurrent
Fault_mag = 1.5; % Multiplier for current spike

% Sim Settings
dt = 1; % s
t_end = 3600; % s
t = 0:dt:t_end;
N = length(t);

%% Section 2: Generate Load Profile (WLTP-like, with Gearbox/eCVT)
% Advanced: WLTP velocity profile approximation, convert to power/current
% Velocity (m/s): Urban-highway mix
v = 15 + 10*sin(2*pi*t/600) + 20*(t>1200 & t<2400) + 30*exp(-((t-3000)/200).^2); % m/s

% Power demand: P = F*v, F = m*a + drag + roll + grade
m_veh = 2000; % kg
CdA = 0.6; % m^2
rho = 1.2; % kg/m^3
Cr = 0.01;
g = 9.81;
grade = 0.05*sin(2*pi*t/1800); % Hill grade
a = [0, diff(v)/dt]; % Acceleration - fixed to use forward difference with initial a=0

Drag = 0.5*CdA*rho*v.^2;
Roll = Cr*m_veh*g;
Grade = m_veh*g*sin(grade);
F_tot = m_veh*a + Drag + Roll + Grade;
P_dem = F_tot .* v; % W, positive discharge

% 4WD Torque Vectoring: Split 60/40 front/rear, affects pack load uniformity
Split_front = 0.6 + 0.1*sin(2*pi*t/300); % Dynamic split
P_front = Split_front .* P_dem;
P_rear = (1 - Split_front) .* P_dem;

% Gearbox/eCVT: Efficiency based on ratio (low for accel, high for cruise)
gear_ratio = 1 + (v > 20); % 1=low, 2=high
eCVT_ratio = 5 + 10*(v/ max(v)); % Variable 5-15
eta_gear = 0.95 + 0.03*(gear_ratio-1);
eta_eCVT = 0.98 - 0.01*(eCVT_ratio/15);
eta_trans = eta_gear .* eta_eCVT;

% Battery Current: I = P / V_nom / eta_trans (avg for pack)
I = P_dem ./ (NomV .* eta_trans); % A, positive discharge
I(I<0) = I(I<0) * 1.05; % Regen inefficiency

% Clip and add noise
I = max(min(I, 3*NomCap), -3*NomCap) + 5*randn(N,1);

%% Section 3: BMS State Simulation with Controls
% States: SoC (avg), V_RC1, V_RC2, T, SoH, SoC_groups (4xN)
x = zeros(3+1+1+NumGroups, N); % SoC, VRC1, VRC2, T, SoH, groups
x(1:3,1) = [mean(SoC_groups_init); 0; 0];
x(4,1) = T_amb;
x(5,1) = 1;
x(6:end,1) = SoC_groups_init';

% Preallocate
V_t = zeros(N,1);
u_control = zeros(N,1); % Cooling control
bal_transfer = zeros(NumGroups, N); % Energy transfer for balancing
fault_detected = false(N,1);

for k = 2:N
    SoC_k = x(1,k-1);
    V_RC1_k = x(2,k-1);
    V_RC2_k = x(3,k-1);
    T_k = x(4,k-1);
    SoH_k = x(5,k-1);
    SoC_groups_k = x(6:end,k-1);
    
    % Adjust params with T and SoH
    R0_adj = R0 * (1 + Alpha_T*(T_k - 25)) / SoH_k;
    R1_adj = R1 * (1 + Alpha_T*(T_k - 25)) / SoH_k;
    R2_adj = R2 * (1 + Alpha_T*(T_k - 25)) / SoH_k;
    
    % Fault Injection: Overcurrent at Fault_time
    I_k = I(k-1);
    if abs(t(k-1) - Fault_time) < dt/2
        I_k = I_k * Fault_mag;
    end
    
    % Fault Detection: Model-based residual
    V_ocv = OCV_func(SoC_k);
    V_est = V_ocv - I_k * R0_adj - V_RC1_k - V_RC2_k;
    V_meas_sim = V_est + 0.01*randn; % Simulated measurement
    residual = abs(V_meas_sim - V_est);
    thresh = 0.05 + 0.001*abs(I_k); % Adaptive threshold
    if residual > thresh
        fault_detected(k) = true;
        % Safety Response: Limit current
        I_k = min(max(I_k, -NomCap), NomCap);
    end
    
    % ECM Update
    dV_RC1 = -V_RC1_k / Tau1 + I_k / C1;
    dV_RC2 = -V_RC2_k / Tau2 + I_k / C2;
    V_RC1_new = V_RC1_k + dt * dV_RC1;
    V_RC2_new = V_RC2_k + dt * dV_RC2;
    
    dSoC = -I_k * dt / (3600 * NomCap * SoH_k);
    SoC_new = SoC_k + 0.98 * dSoC;
    
    % SoH Update
    dSoH = -0.0001 * abs(dSoC);
    SoH_new = SoH_k + dSoH;
    
    % Thermal Model with MPC Control
    Q_gen = I_k^2 * R0_adj + (V_RC1_k^2 / R1_adj) + (V_RC2_k^2 / R2_adj);
    % MPC: Predict over horizon, optimize u
    T_pred = zeros(MPC_horizon,1);
    T_pred(1) = T_k;
    u_opt = zeros(MPC_horizon,1);
    for h=1:MPC_horizon
        if h==1
            u_opt(h) = u_control(max(k-1,1)); % Initial guess
        end
        dT_pred = (Q_gen - u_opt(h) * h_conv * A_pack * (T_pred(h) - T_amb)) / mC;
        if h < MPC_horizon
            T_pred(h+1) = T_pred(h) + dt * dT_pred;
        end
    end
    % Optimize: Quadprog for min J = sum (w1*(T-Tref)^2 + w2*u^2)
    H = 2 * (w1 * eye(MPC_horizon) + w2 * eye(MPC_horizon));
    f = -2 * w1 * T_ref * ones(MPC_horizon,1);
    Aineq = []; bineq = [];
    lb = zeros(MPC_horizon,1);
    ub = u_max * ones(MPC_horizon,1);
    u_opt = quadprog(H, f, Aineq, bineq, [], [], lb, ub);
    u_control(k) = u_opt(1); % Apply first control
    
    % Apply thermal update with control
    Q_cool = u_control(k) * h_conv * A_pack * (T_k - T_amb);
    dT = (Q_gen - Q_cool) / mC;
    T_new = T_k + dt * dT;
    
    % Cell Balancing: Optimize energy transfer
    % Min sum |transfer| s.t. SoC_groups equal after
    Cap_group = NomCap / NumGroups;
    V_groups = OCV_func(SoC_groups_k); % Approx voltage per group
    Delta_SoC = SoC_groups_k - mean(SoC_groups_k);
    transfer = -Delta_SoC * Cap_group * NomV / Bal_eff; % Energy to transfer (J)
    bal_transfer(:,k) = transfer;
    SoC_groups_new = SoC_groups_k - transfer / (Cap_group * NomV) + dSoC; % Update with global + bal
    
    % Update states
    x(1,k) = mean(SoC_groups_new);
    x(2,k) = V_RC1_new;
    x(3,k) = V_RC2_new;
    x(4,k) = T_new;
    x(5,k) = SoH_new;
    x(6:end,k) = SoC_groups_new;
    
    % Voltage
    V_t(k) = V_ocv - I_k * R0_adj - V_RC1_new - V_RC2_new;
end

%% Section 4: Energy Optimization Extension
% Predictive: Estimate range extension from controls
Energy_used_noctrl = trapz(t, I .* V_t) / 3600; % Wh, approx
Eff_ctrl = mean(eta_trans) * (1 - 0.01*(mean(abs(x(4,:)) - T_ref)/10)); % Efficiency penalty from temp
Energy_used_ctrl = Energy_used_noctrl / Eff_ctrl;
Range_ext = (Energy_used_noctrl - Energy_used_ctrl) / (100000 / 600); % km extension (assume 167 Wh/km)

%% Section 5: Results Visualization and Analysis
% SoC Groups Balancing
figure(1);
plot(t/3600, x(6:end,:)', 'LineWidth', 2);
xlabel('Time (hours)'); ylabel('Group SoC');
title('Cell Group Balancing');
grid on;

% Temperature and Control
figure(2);
yyaxis left; plot(t/3600, x(4,:), 'g-', 'LineWidth', 2); ylabel('Temperature (C)');
yyaxis right; plot(t/3600, u_control, 'b--', 'LineWidth', 2); ylabel('Cooling Control (%)');
xlabel('Time (hours)');
title('Thermal Management with MPC');
grid on;

% Fault Detection
figure(3);
plot(t/3600, I, 'k-', t/3600, fault_detected* max(I), 'r*');
xlabel('Time (hours)'); ylabel('Current (A) / Fault Flags');
title('Fault Detection During Drive Cycle');
grid on;

% Detailed Analysis
Imbalance_RMS = sqrt(mean((x(6:end,:) - mean(x(6:end,:))).^2));
fprintf('Average Group Imbalance RMS: %.4f\n', mean(Imbalance_RMS));
Temp_dev = mean(abs(x(4,:) - T_ref));
fprintf('Average Temp Deviation: %.2f C\n', Temp_dev);
Num_faults = sum(fault_detected);
fprintf('Faults Detected: %d\n', Num_faults);
fprintf('Estimated Range Extension from Controls: %.2f km\n', Range_ext);

% Integration Note: In EV, send fault to CAN for eCVT downshift; optimize balancing during regen (code ext: if I<0, boost Bal_eff)
% Error Handling: If quadprog fails (no toolbox), use fmincon(H/2 * u'^2 + f'u, with bounds)