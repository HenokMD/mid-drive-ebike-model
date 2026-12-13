
% Bike Dynamic Parameter Identification Under Passive Motor Torque (T_h, T_m  = 0)

%% Project paths
scriptDir  = fileparts(matlab.desktop.editor.getActiveFilename);
projectDir = fileparts(scriptDir);
dataDir    = fullfile(projectDir, 'data', 'on_road_tests');
%%
dataPath = fullfile(dataDir, 'coastdown_flat_road.xlsx');
data_cea = readtable(dataPath);

time_cea = data_cea.Var1;

% Pedal Torque
torque_pedal = data_cea.Var28;
torque_pedal = movmean(torque_pedal, 10);

% inclination 
pitch_deg = data_cea.Var16;
alpha_rad = deg2rad(pitch_deg);

% angular speed
omega_wheel = 1./(data_cea.Var18/1000)*2*pi;
omega_wheel(data_cea.Var18 == 0) = 0;

omega_crank = data_cea.Var29;
% 
GR_exp = omega_crank./omega_wheel;

sim_gear_ratio = [time_cea, GR_exp];    % to Simulink ('From Workspace')

% Bike Longitudinal speed
V_bike_kmh_exp = data_cea.Var30;
V_bike_mps_exp = omega_wheel.*r_w;

speed_crank = (data_cea.Var23)*(pi/30); % UARTmoteurRAW_3 is crank speed in rpm
GR = V_bike_mps_exp./speed_crank;

sim_bike_speed = [time_cea, V_bike_mps_exp];

% Bike acceleration (m/s^2) : from acceleraometer sensor
acc_x = movmean(data_cea.Var12, 15); 
sim_acceleration = [time_cea, acc_x];   % to Simulink ('From Workspace')

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad];         % to Simulink ('From Workspace')
sim_torque_pedal = [time_cea, torque_pedal];     % to Simulink ('From Workspace')
sim_bike_speed = [time_cea, V_bike_mps_exp];

%% Run simulink model
modelName = 'ebike_coastdown_parameter_identification';
modelPath = fullfile(projectDir, 'models', [modelName '.slx']);

open_system(modelPath);  % Open Simulink window

out = sim(modelName);    % Run simulation

%% Simulation Data Loading
t_sim = out.exp_sim_speed.Time; 
speed_exp = out.exp_sim_speed.Data(:, 1);
speed_sim = out.exp_sim_speed.Data(:, 2);

RMSE_speed = sqrt(mean((speed_exp - speed_sim).^2));

fprintf('Speed RMSE = %.4f m/s\n', RMSE_speed);

NRMSE_speed = RMSE_speed / max(speed_exp) * 100;

fprintf('Speed NRMSE = %.2f %%\n', NRMSE_speed);

%% Plot
plot(t_sim, speed_exp, 'Color', [1 0.4 0], 'LineWidth', 1.5);
hold on
plot(t_sim, speed_sim, 'Color', [0 0.5 1], 'LineWidth', 1.5);

xlabel('Time (s)')
ylabel('$v_{\mathrm{bike}}$ (m/s)', 'Interpreter', 'latex')

legend('$v_{exp}$', '$v_{sim}$', ...
    'Interpreter', 'latex', 'Location', 'best');

xlim([0 max(time_cea)])
grid on

% Adjust axes position to reduce unnecessary margins
ax = gca;
ax.Position = [0.09 0.17 0.88 0.76];

%% Optional: 42 s <= t <= 70 s   Cost-down section only

dataPath = fullfile(dataDir, 'coastdown_flat_road.xlsx');
data_all = readtable(dataPath);

t_start = 42;  t_end = 72;
idx = data_all.Var1 >= t_start & data_all.Var1 <= t_end;
data_cea = data_all(idx, :);







