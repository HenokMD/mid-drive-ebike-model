%% Project paths
scriptDir  = fileparts(matlab.desktop.editor.getActiveFilename);
projectDir = fileparts(scriptDir);
dataDir    = fullfile(projectDir, 'data', 'on_road_tests');
%% Load test data
% Run sections from 'load_ebike_dataset.m' :- 
% 'assist_cycle_1.xlsx', 'assist_cycle_2.xlsx', 'assist_cycle_3.xlsx'

% For example
% "ebike_dataset_1" 
dataPath = fullfile(dataDir, 'assist_cycle_1.xlsx');
data_cea = readtable(dataPath);
 
time_cea = data_cea.Temps_s_;

% Pedal Torque
torque_pedal = data_cea.Couple_Pedale;
torque_pedal = movmean(torque_pedal, 2);

%Assist Level
assist_level = data_cea.Assist_Level;

% Bike longitudinal speed
speed_motor = data_cea.Vitesse_Motor;
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = data_cea.Sensor_Angle_Y____;
alpha_rad = deg2rad(pitch_deg);
alpha_rad = movmean(alpha_rad, 20);

% Angular speeds
omega_wheel = 1./(data_cea.Tachy_1_Te_s_/1000)*2*pi;
omega_crank = data_cea.UARTmoteurRAW_3.*(pi/30);

omega_wheel(data_cea.Tachy_1_Te_s_ == 0) = 0;
omega_crank(data_cea.UARTmoteurRAW_3 == 0) = 0.1;

omega_crank = movmean(omega_crank, 5);
omega_motor = 36.*omega_crank;
%
V_bike_kmh_exp = data_cea.Vitesse_Motor;
V_bike_mps_exp = omega_wheel.*r_wheel;
V_bike_exp_2 = V_bike_mps_exp.*3.6;

speed_crank = (data_cea.UARTmoteurRAW_3.*r_w)*(pi/30); % UARTmoteurRAW_3 is crank speed in rpm
GR_exp = V_bike_mps_exp./(speed_crank);

% Voltage and Current
Current_exp = data_cea.IVT_I_A_;
Current_exp = movmean(Current_exp, 10);
raw_bat_voltage = data_cea.IVT_U1_V_;
Voltage_exp = 42.0 - (max(raw_bat_voltage) - raw_bat_voltage);
Voltage_exp = movmean(Voltage_exp, 10);

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad]; 
sim_torque_pedal = [time_cea, torque_pedal]; 
sim_bike_speed = [time_cea, V_bike_mps_exp]; 

sim_omega_crank = [time_cea, omega_crank];
sim_omega_motor = [time_cea, omega_motor];

sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];

sim_assist_level = [time_cea, assist_level];

%% Run simulink model
modelName = 'ebike_assist_law_identification';
modelPath = fullfile(projectDir, 'models', [modelName '.slx']);

open_system(modelPath);  % Open Simulink window

out = sim(modelName);    % Run simulation

%% Load simulation data
% Load data from simulation
t_sim = out.MotorAssist_Torque.Time; 
T_assist_ref = out.MotorAssist_Torque.Data(:, 1);
T_assist_exp = out.MotorAssist_Torque.Data(:, 2);
Assist_Level = out.MotorAssist_Torque.Data(:, 3);

%% Plots for Motor Assist Law
% Assist level 
subplot(4,1,1)  % Top subplot
plot(t_sim, Assist_Level, 'Color', [0.2 0.6 0.3], 'LineWidth', 1.5)
ylabel('Level')
xlim([0 max(t_sim)])
ylim([0.5 3.5]) 
yticks([1 2 3])
grid on
set(gca, 'XTickLabel', [])

% Reference Torque 
subplot(4,1,2:4)  
plot(t_sim, T_assist_ref, 'Color', [0.10 0.25 0.45], 'LineWidth',1.5); hold on
plot(t_sim, T_assist_exp, 'Color', [0.85 0.40 0.05], 'LineWidth',1.75, 'LineStyle', ':')
ylabel('$T_{m}$ (N.m)', 'Interpreter', 'latex')
xlabel('Time(s)')  
legend('$T_{m, assist}$', '$T_{m, exp}$', ...
    'Interpreter', 'latex', 'Location', 'best')
xlim([0 max(t_sim)])  
grid on

%% Calculate RMSE
RMSE = sqrt(mean((T_assist_ref - T_assist_exp).^2));


