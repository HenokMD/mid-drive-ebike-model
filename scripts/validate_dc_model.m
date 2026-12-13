%% Project paths
scriptDir  = fileparts(matlab.desktop.editor.getActiveFilename);
projectDir = fileparts(scriptDir);
dataDir    = fullfile(projectDir, 'data', 'on_road_tests');
%%
dataPath = fullfile(dataDir, 'flat_road_test');
data_cea = readtable(dataPath);

% Experimental Data
time_cea = data_cea.Temps_s_;

% Pedal Torque
torque_pedal = data_cea.Couple_Pedale;
torque_pedal = movmean(torque_pedal, 10);

% Bike longitudinal speed
speed_motor = data_cea.Vitesse_Motor;
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = data_cea.Sensor_Angle_Y___;
alpha_rad = deg2rad(pitch_deg);
alpha_rad = movmean(alpha_rad, 20);

% Angular speeds
omega_wheel = 1./(data_cea.Tachy_1_Te_s_/1000)*2*pi;
%omega_crank = 1./(data_cea.Tachy_2_Te_ms_/1000)*2*pi;

omega_wheel(data_cea.Tachy_1_Te_s_ == 0) = 0;
%omega_crank(data_cea.Tachy_2_Te_ms_ == 0) = 0;
omega_crank = (data_cea.UARTmoteurRAW_3)*(pi/30); % UARTmoteurRAW_3 is crank speed in rpm

omega_motor = GR_m*omega_crank;
r_w = 0.3;
%
V_bike_kmh_exp = data_cea.Vitesse_Motor;
V_bike_mps_exp = omega_wheel.*r_w;
V_bike_exp_2 = V_bike_mps_exp.*3.6;

% Voltage and Current
Current_exp = movmean(data_cea.IVT_I_A_, 12);
raw_bat_voltage = data_cea.IVT_U1_V_;
Voltage_exp = 42.0 - (max(raw_bat_voltage) - raw_bat_voltage);
Voltage_exp = movmean(Voltage_exp, 15);

Power_bat = Voltage_exp.*Current_exp;
Torque_m = Power_bat./(omega_crank); % motor torque at the crank
Torque_m(~isfinite(Torque_m)) = 0; 
Power_in = Power_bat + (torque_pedal.*omega_crank);

Power_pedal = torque_pedal.*omega_crank;

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad]; % to Simulink ('From Workspace')
sim_torque_pedal = [time_cea, torque_pedal]; % 
sim_omega_crank = [time_cea, omega_crank];
sim_bike_speed = [time_cea, V_bike_kmh_exp./3.6]; 
sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];
sim_power_bat = [time_cea, Power_bat];
sim_torque_motor = [time_cea, Torque_m];

assist_level = data_cea.Assist_Level;
sim_assist_level = [time_cea, assist_level];
%% 

% Simulation Data Loading - Multiphysics Model
t_sim = out.multiphysics_dc.Time; 
V_bike_mps_sim = out.multiphysics_dc.Data(:, 9); 

speed_exp = out.exp_sim_speed.Data(:, 1);
speed_sim = out.exp_sim_speed.Data(:, 2);
omega_wheel_sim = out.multiphysics_dc.Data(:, 7);
omega_motor_sim = out.multiphysics_dc.Data(:, 12);
i_bat_sim = out.multiphysics_dc.Data(:, 10);
i_dc_sim = out.multiphysics_dc.Data(:, 3);
V_bat_sim = out.multiphysics_dc.Data(:, 2);
V_dc_sim = out.multiphysics_dc.Data(:, 11);
T_wheel_sim = out.multiphysics_dc.Data(:, 5);

Power_mot = V_dc_sim.*i_dc_sim;
Power_w = T_wheel_sim.*omega_wheel_sim;


%% Plots

% Inclination
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, alpha_rad, 'm-', 'LineWidth',1.5);
ylabel('Inclination (rad)')
xlabel('Time(s)')
xlim([0 max(time_cea)])
grid on

% Crank speed
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, omega_crank, 'Color', [0.8 0.2 1], 'LineWidth',1.5)
ylabel('Speed (rad/s)')
xlabel('Time(s)')
xlim([0 max(time_cea)])
grid on

% Gear ratio (Crank speed vs Wheel Speed)

figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, V_bike_mps_exp./r_w, 'r-', 'LineWidth',1.5);hold on
plot(time_cea, omega_crank, 'b-', 'LineWidth',1.5)
ylabel('Speed (m/s)')
xlabel('Time(s)')
legend('Speed _{wheel}', 'Speed _{crank}', 'Location','best')
xlim([0 max(time_cea)])
grid on


% Velocity comparision b/n simulated speed and experimental speed (measured from Tacky sensors)
%figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea,V_bike_kmh_exp./3.6, 'r-', 'LineWidth',1.5);hold on
plot(t_sim, V_bike_mps_sim, 'b-', 'LineWidth',1.5)
xlabel('Time(s)')
ylabel('$v_{\mathrm{bike}}$ (m/s)', 'Interpreter', 'latex')
legend('$v_{bike, exp}$', '$v_{bike, sim}$', ...
    'Interpreter', 'latex', 'Location', 'best')
xlim([0 max(time_cea)])
grid on
ax = gca;
ax.Position = [0.09 0.17 0.88 0.76];

% Battery Current: simulation vs experiment
%figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, Current_exp, 'Color', [0.7 0.65 1], 'LineWidth',1.5); hold on
plot(t_sim, i_bat_sim, 'Color', [0.85 0.33 0.10], 'LineWidth',1.5, 'LineStyle', ':')
ylabel('Current (A)')
xlabel('Time(s)')
legend('$I_{bat,exp}$', '$I_{bat,sim}$', ...
    'Interpreter', 'latex', 'Location', 'best')
xlim([0 max(time_cea)])
grid on
ax = gca;
ax.Position = [0.09 0.17 0.88 0.76];

% Battery Voltage exp vs simulation
%figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, Voltage_exp, 'Color', [0.2 0.5 0.4], 'LineWidth',1.5); hold on
plot(t_sim, V_bat_sim, 'Color', [0.8 0.2 0.5], 'LineWidth',1.5, 'LineStyle', ':')
ylabel('Voltage (V)')
xlabel('Time(s)')
legend('$V_{bat,exp}$', '$V_{bat,sim}$', ...
    'Interpreter', 'latex', 'Location', 'best')
xlim([0 max(time_cea)])
grid on
ytickformat('%.0f')
ax = gca;
ax.Position = [0.09 0.17 0.88 0.76];

% Battery current vs motor current; simulation
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(t_sim, i_dc_sim, 'Color', [1 0.65 0], 'LineWidth',1.5); hold on
plot(t_sim, i_bat_sim, 'Color', [0.5 1 0.7], 'LineWidth',1.5)
ylabel('Curreent (A)')
xlabel('Time(s)')
legend('I _{mot}', 'I _{bat}', 'Location','best')
xlim([0 max(time_cea)])
grid on

% Battery Voltage vs motor voltage; simulation
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(t_sim, V_bat_sim, 'Color', [0.7 0.5 1], 'LineWidth',1.5); hold on
plot(t_sim, V_dc_sim, 'Color', [0.7 0.5 0.2], 'LineWidth',1.5)
ylabel('Voltage (V)')
xlabel('Time(s)')
legend('V _{bat}', 'V _{dc}', 'Location','best')
xlim([0 max(time_cea)])
grid on

% Battery Power vs Motor Power
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, Power_bat, 'm-', 'LineWidth',1.5); hold on
plot(t_sim, Power_mot, 'Color', [0.5 0.5 0.2], 'LineWidth',1.5); hold on
ylabel('Power (W)')
xlabel('Time(s)')
legend('P _{bat}', 'P _{mot}', 'Location','best')
xlim([0 max(time_cea)])
grid on

% motor efficiency
Power_mot_i = interp1(t_sim, Power_mot, time_cea, 'linear', 'extrap');
ratio_1 = Power_mot_i ./ Power_bat;

figure('Color','w', 'Position', [10 10 1200 400])
plot(time_cea, min(ratio_1, 1), 'LineWidth', 1.5)
xlabel('Time (s)')
ylabel('P_{bat} / P_{mot}')
xlim([0 max(time_cea)])
grid on

% Motor Power vs Mechanical Power
Power_pedal_i = interp1(time_cea, Power_pedal, t_sim, "linear", "extrap");

figure('Color', 'w', 'Position', [10 10 1200 400])
plot(t_sim, Power_mot + Power_pedal_i, 'Color', [0.5 0.5 0.2], 'LineWidth',1.5); hold on
plot(t_sim, Power_w, 'Color', [1 0.2 0.5], 'LineWidth',1.5)
ylabel('Power (W)')
xlabel('Time(s)')
legend('P _{mot}', 'P _{mech}', 'Location','best')
xlim([0 max(time_cea)])
grid on

% mechanical efficiency
ratio_2 = Power_w./(Power_mot + Power_pedal_i);
figure('Color','w', 'Position', [10 10 1200 400])
plot(t_sim, min(ratio_2, 1), 'LineWidth', 1.5)
xlabel('Time (s)')
ylabel('P_{wheel} / P_{mot + pedal}')
xlim([0 max(time_cea)])
grid on

% Pedal Torque
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, torque_pedal, 'Color', [0.8 0.2 1], 'LineWidth',1.5)
ylabel('Human Torque (Nm)')
xlabel('Time(s)')
xlim([0 max(time_cea)])
grid on

% Velocity 
figure('Color', 'w', 'Position', [10 10 1200 400])
plot(time_cea, V_bike_mps_exp, 'r-', 'LineWidth',1.5);hold on
xlabel('Time(s)')
ylabel('v_{bike} (m/s)')
xlim([0 max(time_cea)])
grid on

%%
time_cea   = time_cea(:);
Current_exp = Current_exp(:);
Voltage_exp = Voltage_exp(:);

t_sim      = t_sim(:);
i_bat_sim  = i_bat_sim(:);
V_bat_sim  = V_bat_sim(:);

% Interpolate simulation results at experimental time points
i_bat_sim_interp = interp1(t_sim, i_bat_sim, time_cea);
V_bat_sim_interp = interp1(t_sim, V_bat_sim, time_cea);

% Calculate RMSE
RMSE_current = sqrt(mean( ...
    (Current_exp - i_bat_sim_interp).^2));

RMSE_voltage = sqrt(mean( ...
    (Voltage_exp - V_bat_sim_interp).^2));

fprintf('Battery Current RMSE: %.3f A\n', RMSE_current);
fprintf('Battery Voltage RMSE: %.3f V\n', RMSE_voltage);

%%
% Experimental velocity
v_exp = V_bike_kmh_exp ./ 3.6;

% Interpolate simulation at experimental time points
v_sim_interp = interp1(t_sim, V_bike_mps_sim, time_cea, 'linear');

% Error
error = v_sim_interp - v_exp;

% Performance metrics
RMSE = sqrt(mean(error.^2));
MAE = mean(abs(error));

SS_res = sum(error.^2);
SS_tot = sum((v_exp - mean(v_exp)).^2);
R2 = 1 - SS_res/SS_tot;

MaxError = max(abs(error));

% Display results
fprintf('RMSE = %.4f m/s\n', RMSE);
fprintf('MAE  = %.4f m/s\n', MAE);
fprintf('R^2  = %.4f\n', R2);
fprintf('Maximum absolute error = %.4f m/s\n', MaxError);

% Plot
figure('Color','w','Position',[10 10 1200 400])

plot(time_cea, v_exp, 'r-', 'LineWidth',1.5);
hold on
plot(t_sim, V_bike_mps_sim, 'b-', 'LineWidth',1.5);

xlabel('Time (s)')
ylabel('$v_{\mathrm{bike}}$ (m/s)', 'Interpreter','latex')
legend('$v_{\mathrm{exp}}$', '$v_{\mathrm{sim}}$', ...
       'Interpreter','latex', 'Location','best')

xlim([0 max(time_cea)])
grid on
box on