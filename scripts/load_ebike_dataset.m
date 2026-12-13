%% Project paths
scriptDir  = fileparts(matlab.desktop.editor.getActiveFilename);
projectDir = fileparts(scriptDir);
dataDir    = fullfile(projectDir, 'data', 'on_road_tests');

%% 1) Data Loading For Bike Dynamic Parameter Identification Under Passive Motor Torque (T_m  = 0)

dataPath = fullfile(dataDir, 'coastdown_flat_road.xlsx');
data_cea = readtable(dataPath);

 
time_cea = data_cea.Var1;

% Pedal Torque
torque_pedal = data_cea.Var28;
torque_pedal = movmean(torque_pedal, 10);

% Bike and motor longitudinal speed
speed_motor = data_cea.Var30;   %  Vitesse_Motor 
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = data_cea.Var16;
alpha_rad = deg2rad(pitch_deg);

% Voltage and Current
Current_exp = data_cea.Var3;
raw_bat_voltage = data_cea.Var2;
Voltage_exp = 42.0 - (max(raw_bat_voltage) - raw_bat_voltage);

% angular speed
omega_wheel = 1./(data_cea.Var18/1000)*2*pi;
omega_wheel(data_cea.Var18 == 0) = 0;

% omega_crank = 1./(data_cea.Var19/1000)*2*pi;
% omega_crank(data_cea.Var19 == 0) = 0;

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
sim_torque_motor = [time_cea, zeros(size(time_cea))];     % to Simulink ('From Workspace')



%% 2) Data Loading For Bike and Motor Dynamic Parameters Identification Under Active Motor Torque (T_m  ≠ 0)

dataPath = fullfile(dataDir, 'quick_test_road.xlsx');
data_cea = readtable(dataPath);

 
time_cea = data_cea.Temps_s_;
time_cea = str2double(time_cea);

% Pedal Torque
torque_pedal = data_cea.Couple_Pedale;
torque_pedal = str2double(torque_pedal);
torque_pedal = movmean(torque_pedal, 2);

% Motor Torque Torque
torque_motor = data_cea.Couple_Moteur;
torque_motor = str2double(torque_motor);
torque_motor = movmean(torque_motor, 2);
% Assist Level 
assist_level = data_cea.Assist_Level;

% Bike longitudinal speed
speed_motor = data_cea.Vitesse_Motor;
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = str2double(data_cea.Sensor_Angle_Y____);
alpha_rad = deg2rad(pitch_deg);

% Angular speeds
omega_wheel = 1./(data_cea.Tachy_1_Te_s_/1000)*2*pi;
omega_crank = 1./(data_cea.Tachy_2_Te_ms_/1000)*2*pi;

omega_wheel(data_cea.Tachy_1_Te_s_ == 0) = 0;
omega_crank(data_cea.Tachy_2_Te_ms_ == 0) = 0;
r_wheel = 0.3;
omega_motor = 36.*omega_crank;
%
V_bike_kmh_exp = str2double(data_cea.Vitesse_Motor);
V_bike_mps_exp = omega_wheel.*r_wheel;
V_bike_exp_2 = V_bike_mps_exp.*3.6;

speed_crank = (data_cea.UARTmoteurRAW_3.*r_w)*(pi/30); % UARTmoteurRAW_3 is crank speed in rpm
GR_exp = V_bike_mps_exp./(speed_crank); 

% Voltage and Current
Current_exp = str2double(data_cea.IVT_I_A_);
raw_bat_voltage = str2double(data_cea.IVT_U1_V_);
Voltage_exp = 42.0 - (max(raw_bat_voltage) - raw_bat_voltage);

% Motor Torque Torque
Power_bat = Voltage_exp.*Current_exp;
omega_crank = max(omega_crank, 0.1);
Torque_m = min((Power_bat./(omega_crank)), 80); % motor torque at the crank
Torque_m(~isfinite(Torque_m)) = 0;             % replace NaN and Inf with zero

% Acceleration
acc_x = str2double(data_cea.Sensor_Acc_X_m_s___) ;
acc_x = movmean(acc_x, 15);
speed_x = cumtrapz(time_cea, acc_x);

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad]; 
sim_torque_pedal = [time_cea, torque_pedal]; 
sim_bike_speed = [time_cea, V_bike_mps_exp]; 

sim_omega_crank = [time_cea, omega_crank];
sim_omega_motor = [time_cea, omega_motor];

sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];

sim_acceleration = [time_cea, acc_x];   
sim_torque_motor = [time_cea, Torque_m];
sim_assist_level = [time_cea, assist_level];


%% 3) "ebike_dataset_1" --- Used for motor assistance law identification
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
r_wheel = 0.3;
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

Power_bat = Voltage_exp.*Current_exp;
omega_crank = max(omega_crank, 0.1);
Torque_m = Power_bat./(omega_crank); % motor torque at the crank
Torque_m(~isfinite(Torque_m)) = 0;             % replace NaN and Inf with zero

motor_torque = K_t.*Current_exp*GR_m;   % motor torque at the crank

% Acceleration sensor
acc_x = data_cea.Sensor_Acc_X_m_s___ ;
acc_x = movmean(acc_x, 15);
speed_x = cumtrapz(time_cea, acc_x);

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad]; 
sim_torque_pedal = [time_cea, torque_pedal]; 
sim_bike_speed = [time_cea, V_bike_mps_exp]; 

sim_omega_crank = [time_cea, omega_crank];
sim_omega_motor = [time_cea, omega_motor];

sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];

sim_acceleration = [time_cea, acc_x];   
sim_torque_motor = [time_cea, Torque_m];
sim_assist_level = [time_cea, assist_level];

%% Dataset 10  --- Used for motor assistance law identification
dataPath = fullfile(dataDir, 'assist_cycle_2.xlsx');
data_cea = readtable(dataPath);

 
time_cea = data_cea.Var1;

% Pedal Torque
torque_pedal = data_cea.Var31;
torque_pedal = movmean(torque_pedal, 5);

% Bike and motor longitudinal speed
speed_motor = data_cea.Var33;   %  Vitesse_Motor 
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = data_cea.Var15;
alpha_rad = deg2rad(pitch_deg);

% angular speed in rad/s
omega_crank = movmean(data_cea.Var32*(pi/30), 20);
omega_wheel = movmean(speed_motor./(3.6*0.3), 20);
omega_motor = movmean(data_cea.Var20*(pi/30), 20);  % data_cea.Var20 is rpm
% 
GR_exp = omega_crank./omega_wheel;

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad];         % to Simulink ('From Workspace')

% Voltage and Current
Current_exp = data_cea.Var3;
Current_exp = movmean(Current_exp, 20);
Voltage_exp = data_cea.Var2;
Voltage_exp = movmean(Voltage_exp, 20);

Power_bat = Voltage_exp.*Current_exp;

Torque_m = Power_bat./(omega_motor); % motor torque
Torque_m(~isfinite(Torque_m)) = 0;
Torque_m_c = 36*Torque_m;  % Motor torque at the crank 

sim_gear_ratio = [time_cea, GR_exp];    % to Simulink ('From Workspace')

% Bike Longitudinal speed
V_bike_kmh_exp = data_cea.Var33;
V_bike_mps_exp = V_bike_kmh_exp./3.6;
V_bike_exp_2 = V_bike_kmh_exp;

% Assist Level

assist_level = data_cea.Var34;

sim_assist_level = [time_cea, assist_level];

sim_bike_speed = [time_cea, V_bike_mps_exp];

sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];
sim_torque_pedal = [time_cea, torque_pedal];  
sim_omega_crank = [time_cea, omega_crank];
sim_torque_motor = [time_cea, Torque_m_c];
sim_omega_motor = [time_cea, omega_motor];

%% Dataset 11 --- Used for motor assistance law identification
dataPath = fullfile(dataDir, 'assist_cycle_3.xlsx');
data_cea = readtable(dataPath);

time_cea = data_cea.Temps_s_;

% Pedal Torque
torque_pedal = data_cea.Couple_Pedale;
torque_pedal = movmean(torque_pedal, 5);

% Bike and motor longitudinal speed
speed_motor = data_cea.Vitesse_Motor;   %  Vitesse_Motor 
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = data_cea.Sensor_Angle_X____;
alpha_rad = deg2rad(pitch_deg);

% angular speed in rad/s
omega_crank = movmean(data_cea.Couple_Moteur*(pi/30), 20);
omega_wheel = movmean(speed_motor./(3.6*0.3), 20);
omega_motor = movmean(data_cea.Var20*(pi/30), 20);  % data_cea.Var20 is rpm
% 
GR_exp = omega_crank./omega_wheel;

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad];         % to Simulink ('From Workspace')

% Voltage and Current
Current_exp = data_cea.IVT_I_A_;
Current_exp = movmean(Current_exp, 20);
Voltage_exp = data_cea.IVT_U1_V_;
Voltage_exp = movmean(Voltage_exp, 20);

Power_bat = Voltage_exp.*Current_exp;

Torque_m = Power_bat./(omega_motor); % motor torque
Torque_m(~isfinite(Torque_m)) = 0;
Torque_m_c = 42*Torque_m;  % Motor torque at the crank 

sim_gear_ratio = [time_cea, GR_exp];    % to Simulink ('From Workspace')

% Bike Longitudinal speed
V_bike_kmh_exp = data_cea.Vitesse_Motor;
V_bike_mps_exp = V_bike_kmh_exp./3.6;
V_bike_exp_2 = V_bike_kmh_exp;

% Assist Level

assist_level = data_cea.Assist_Level;

sim_assist_level = [time_cea, assist_level];

sim_bike_speed = [time_cea, V_bike_mps_exp];

sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];
sim_torque_pedal = [time_cea, torque_pedal];  
sim_omega_crank = [time_cea, omega_crank];
sim_torque_motor = [time_cea, Torque_m_c];
sim_omega_motor = [time_cea, omega_motor];

%% Dataset 12. Walking Assist ( motor torque = 0 and pedal torque = 0 )
dataPath = fullfile(dataDir, 'ebike_dataset_12_walk.xlsx');
data_cea = readtable(dataPath);

time_cea = data_cea.Var1;

% Pedal Torque
torque_pedal = data_cea.Var30;
torque_pedal = movmean(torque_pedal, 5);

% Bike and motor longitudinal speed
speed_motor = data_cea.Var33;   %  Vitesse_Motor 
speed_motor = str2double(speed_motor);

% inclination 
pitch_deg = data_cea.Var15;
alpha_rad = deg2rad(pitch_deg);

% angular speed in rad/s
omega_crank = movmean(data_cea.Var31*(pi/30), 20);
omega_wheel = movmean(speed_motor./(3.6*0.3), 20);
omega_motor = movmean(data_cea.Var20*(pi/30), 20);  % data_cea.Var20 is rpm
% 
GR_exp = omega_crank./omega_wheel;

% ToWorkspace Data
sim_inclination = [time_cea, alpha_rad];         % to Simulink ('From Workspace')

% Voltage and Current
Current_exp = data_cea.Var3;
Current_exp = movmean(Current_exp, 20);
Voltage_exp = data_cea.Var2;
Voltage_exp = movmean(Voltage_exp, 20);

Power_bat = Voltage_exp.*Current_exp;

Torque_m = Power_bat./(omega_motor); % motor torque
Torque_m_c = 42*Torque_m;  % Motor torque at the crank 

sim_gear_ratio = [time_cea, GR_exp];    % to Simulink ('From Workspace')

% Assist Level
assist_level = data_cea.Var33;

% Bike Longitudinal speed

V_bike_mps_exp = data_cea.Var32;


sim_bike_speed = [time_cea, V_bike_mps_exp];

sim_voltage_bat = [time_cea, Voltage_exp];
sim_current_bat = [time_cea, Current_exp];
sim_torque_pedal = [time_cea, torque_pedal];  
sim_omega_crank = [time_cea, omega_crank];
sim_torque_motor = [time_cea, Torque_m_c];
sim_omega_motor = [time_cea, omega_motor];
sim_assist_level = [time_cea, assist_level];

%% 4) "ebike_dataset_2" :- --- Used to validate the multiphysics model
dataPath = fullfile(dataDir, 'flat_road_test');
data_cea = readtable(dataPath);

%% 5) "ebike_dataset_3" :- --- Wind was present in this test but not measured
dataPath = fullfile(dataDir, 'ebike_dataset_3');
data_cea = readtable(dataPath);

%% 6) Test with Assist Level = 1

dataPath = fullfile(dataDir, 'ebike_dataset_4_assit_1.csv');
data_cea = readtable(dataPath);

%% Test with Assist Level = 1

dataPath = fullfile(dataDir, 'ebike_dataset_7_assit_1.csv');
data_cea = readtable(dataPath);
%% Test with Assist Level = 2

dataPath = fullfile(dataDir, 'ebike_dataset_5_assit_2.csv');
data_cea = readtable(dataPath);
%% Test with Assist Level = 2

dataPath = fullfile(dataDir, 'ebike_dataset_8_assit_2.csv');
data_cea = readtable(dataPath);
%% Test with Assist Level = 3

dataPath = fullfile(dataDir, 'ebike_dataset_6_assit_3.csv');
data_cea = readtable(dataPath);
%% Test with Assist Level = 3

dataPath = fullfile(dataDir, 'ebike_dataset_9_assit_3.csv');
data_cea = readtable(dataPath);
%% 
 
time_cea = data_cea.Temps_s_;

% Pedal Torque
torque_pedal = data_cea.Couple_Pedale;
torque_pedal = movmean(torque_pedal, 2);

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
r_wheel = 0.3;
%
V_bike_kmh_exp = data_cea.Vitesse_Motor;
V_bike_mps_exp = omega_wheel.*r_wheel;
V_bike_exp_2 = V_bike_mps_exp.*3.6;

% Voltage and Current
Current_exp = movmean(data_cea.IVT_I_A_, 25);
raw_bat_voltage = data_cea.IVT_U1_V_;
Voltage_exp = 42.0 - (max(raw_bat_voltage) - raw_bat_voltage);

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