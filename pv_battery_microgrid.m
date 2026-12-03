%% Standalone Solar PV + Bidirectional Battery DC Microgrid (400 V DC Bus)
% Author: Ayushi Shukla
% Description: Models a Solar PV array with Perturb & Observe (P&O) MPPT boost 
%              converter and a bidirectional buck-boost battery storage controller 
%              regulating a 400 V DC microgrid bus under irradiance & load steps.

clear; clc; close all;

%% 1. Simulation & Microgrid Parameters
dt = 5e-5;                      % Time step (50 us)
T  = 1.2;                       % Total simulation time (1.2 s)
t  = 0:dt:T;
N  = length(t);

V_dc_ref = 400.0;               % Desired DC Bus Voltage (400 V)
C_dc = 4700e-6;            % DC Bus Capacitor (2200 uF)
V_bat    = 240.0;               % Nominal Li-Ion Battery Bank Voltage (240 V)
L_bat    = 2.5e-3;              % Bidirectional Converter Inductance (2.5 mH)
R_bat    = 0.05;                % Battery + Inductor ESR (Ohm)

%% 2. Dynamic Environmental & Load Profiles
% Solar Irradiance (W/m^2): 1000 -> drops to 500 at t=0.4s (cloud) -> 900 at t=0.8s
G = 1000 * ones(1, N);
G(t >= 0.4 & t < 0.8) = 500;
G(t >= 0.8) = 900;

% DC Load Power Demand (W): 3000 W -> steps up to 5500 W at t=0.6s
P_load = 3000 * ones(1, N);
P_load(t >= 0.6) = 5500;

%% 3. PV Array & MPPT Parameters (Rated ~5.2 kW at 1000 W/m^2)
V_oc_ref = 220;                 % PV Open-Circuit Voltage (V)
I_sc_ref = 28;                  % PV Short-Circuit Current (A)
V_pv     = 175;                 % Initial PV operating voltage (V)
V_pv_prev = V_pv;
P_pv_prev = 0;
dV_mppt   = 0.8;                % MPPT perturbation step (V)
mppt_div  = 40;                 % Run MPPT every 2 ms (40 * 50 us)

%% 4. Dual-Loop PI Controller Gains for DC Bus Voltage Regulation (Critically Damped)
% Outer Loop: DC Bus Voltage -> Reference Battery Current
Kp_v = 0.85;  Ki_v = 12.0;
% Inner Loop: Battery Current -> Duty Cycle
Kp_i = 0.15;  Ki_i = 1.2;
int_v = 0; int_i = 0;

%% 5. State Variables & History Arrays
V_dc  = 400.0;                  % Initial DC bus voltage (V)
I_bat = 0.0;                    % Battery current (>0 = discharging, <0 = charging)
SoC   = 70.0;                   % Initial Battery State of Charge (%)
Q_bat = 20 * 3600;              % Battery capacity (20 Ah in Coulombs)

V_dc_hist  = zeros(1, N);
P_pv_hist  = zeros(1, N);
P_bat_hist = zeros(1, N);
I_bat_hist = zeros(1, N);
SoC_hist   = zeros(1, N);

%% 6. Main Time-Domain Simulation Loop
for k = 1:N
    Gk = G(k);
    Pl = P_load(k);
    
    % --- A. Nonlinear Solar PV Characteristic I-V Model ---
    I_sc = I_sc_ref * (Gk / 1000);
    V_oc = V_oc_ref * (1 + 0.04 * log(max(Gk, 10) / 1000));
    % Single-diode approximation curve
    I_pv = max(0, I_sc * (1 - exp((V_pv - V_oc) / (0.08 * V_oc))));
    P_pv = V_pv * I_pv;
    
    % --- B. Perturb & Observe (P&O) MPPT Algorithm (runs every 2 ms) ---
    if mod(k, mppt_div) == 0
        dP = P_pv - P_pv_prev;
        dV = V_pv - V_pv_prev;
        if dP > 0
            if dV > 0, V_pv = V_pv + dV_mppt; else, V_pv = V_pv - dV_mppt; end
        else
            if dV > 0, V_pv = V_pv - dV_mppt; else, V_pv = V_pv + dV_mppt; end
        end
        V_pv = max(min(V_pv, V_oc - 2), 60);
        V_pv_prev = V_pv;
        P_pv_prev = P_pv;
    end
    
    % --- C. Bidirectional Converter Dual-Loop PI Control (400 V Regulation) ---
    e_v   = V_dc_ref - V_dc;
    int_v = max(min(int_v + e_v * dt, 30), -30);
    I_bat_ref = Kp_v * e_v + Ki_v * int_v;      % Desired battery current
    I_bat_ref = max(min(I_bat_ref, 25), -25);   % Limit charge/discharge to +/- 25 A
    
    e_i   = I_bat_ref - I_bat;
    int_i = max(min(int_i + e_i * dt, 50), -50);
    
    % Averaged Bidirectional Converter Duty Cycle (Boost mode when discharging)
    d_bat = (V_dc - V_bat + Kp_i * e_i + Ki_i * int_i) / V_dc;
    d_bat = max(min(d_bat, 0.90), 0.10);
    
    % Battery Inductor Current Dynamics: L * dI_bat/dt = V_bat - (1 - d)*V_dc - I_bat*R
    dI_bat = (V_bat - (1 - d_bat) * V_dc - I_bat * R_bat) / L_bat;
    I_bat  = I_bat + dI_bat * dt;
    
    % --- D. DC Bus Power Balance & Capacitor Voltage Dynamics ---
    P_bat  = V_bat * I_bat;                     % >0 discharging, <0 charging
    I_load = Pl / max(V_dc, 100);
    I_pv_dc  = (0.96 * P_pv) / max(V_dc, 100);  % Boost converter (96% efficiency)
    I_bat_dc = (0.96 * P_bat) / max(V_dc, 100); % Bidirectional converter
    
    dV_dc = (I_pv_dc + I_bat_dc - I_load) / C_dc;
    V_dc  = V_dc + dV_dc * dt;
    
    % Update Battery State of Charge (Coulomb Counting)
    SoC = SoC - (I_bat * dt / Q_bat) * 100;
    
    % Store History
    V_dc_hist(k)  = V_dc;
    P_pv_hist(k)  = P_pv;
    P_bat_hist(k) = P_bat;
    I_bat_hist(k) = I_bat;
    SoC_hist(k)   = SoC;
end

%% 7. Print Key Microgrid Performance Metrics
max_dev = max(abs(V_dc_hist - V_dc_ref));
v_ripple_pct = (max_dev / V_dc_ref) * 100;
fprintf('=== Solar PV + Battery DC Microgrid Performance ===\n');
fprintf('DC Bus Reference Voltage : %.1f V\n', V_dc_ref);
fprintf('Max Transient Deviation  : %.2f V (%.2f%%)\n', max_dev, v_ripple_pct);
fprintf('PV Power at 1000 W/m^2   : %.2f kW\n', mean(P_pv_hist(t > 0.2 & t < 0.38))/1000);
fprintf('PV Power at 500 W/m^2    : %.2f kW\n', mean(P_pv_hist(t > 0.5 & t < 0.58))/1000);

%% 8. Generate Publication-Grade White-Background Plots
fig = figure('Color', 'w', 'Position', [100 100 1000 680]);


subplot(2,2,1);
plot(t, G, 'Color', [0.85 0.45 0.0], 'LineWidth', 1.8);
title('Solar Irradiance Profile (Cloud Shading at t = 0.4 s)', 'Color', 'k');
ylabel('Irradiance (W/m^2)', 'Color', 'k'); grid on;
ylim([300 1150]);
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

subplot(2,2,2);
plot(t, P_pv_hist/1000, 'b-', 'LineWidth', 1.6); hold on;
plot(t, P_load/1000, 'k--', 'LineWidth', 1.6);
plot(t, P_bat_hist/1000, 'r-', 'LineWidth', 1.5);
yline(0, 'k:', 'LineWidth', 1);
title('Microgrid Power Balance (PV, Load & Battery)', 'Color', 'k');
ylabel('Power (kW)', 'Color', 'k');
legend('PV MPPT Power', 'Load Demand', 'Battery Power (+Disch / -Chg)', 'Location', 'best');
grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

subplot(2,2,3);
plot(t, V_dc_hist, 'b-', 'LineWidth', 1.6); hold on;
yline(400, 'r--', '400 V Reference', 'LineWidth', 1.4);
title('DC Bus Voltage Regulation (400 V Nominal)', 'Color', 'k');
xlabel('Time (s)', 'Color', 'k'); ylabel('DC Bus Voltage (V)', 'Color', 'k');
ylim([390 410]); grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

subplot(2,2,4);
plot(t, I_bat_hist, 'm-', 'LineWidth', 1.6); hold on;
yline(0, 'k--', 'LineWidth', 1.2);
title('Bidirectional Battery Current (+Discharge / -Charge)', 'Color', 'k');
xlabel('Time (s)', 'Color', 'k'); ylabel('Battery Current (A)', 'Color', 'k');
grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

exportgraphics(fig, 'pv_battery_microgrid.png', 'Resolution', 300);
