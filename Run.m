dbstop if error
clear
close all;
%--------------------------------------------%
%Input Data
load DataWorkSpaceV4.mat
data_table = x61508014TestData; 
%--------------------------------------------%
load VehicleData_Matrix_NoZero.mat;
%data_table = x61608015TestData; 
%data_table = x61607019TestData; 
%data_table = x61608023TestData;
%--------------------------------------------%
%Data Extraction
vehicle_speed = data_table(:,6);
speed_metric_unfiltered = vehicle_speed*0.44704; %convert to m/s
fs = 10;
[b, a] = butter(4, 1/(fs/2), 'low');
speed_metric = filter(b,a,speed_metric_unfiltered);
tractive_Effort = data_table(:,7);
battery_Current = data_table(:,8);
battery_Voltage = data_table(:,9);
battery_soc = data_table(:,11);
time = data_table(:,2);
battery_soc_input = timeseries(battery_soc,time);
battery_voltage_input = timeseries(battery_Voltage,time);
%vehicle_speed = data_table(:,5);
%speed_metric_unfiltered = vehicle_speed*0.44704; %convert to m/s
%fs = 10;
%[b, a] = butter(4, 1/(fs/2), 'low');
%speed_metric = filter(b,a,speed_metric_unfiltered);
%tractive_Effort = data_table(:,6);
%battery_Current = data_table(:,9);
%battery_Voltage = data_table(:,10);
%battery_soc = data_table(:,11);
%engine_speed = data_table(:,13);
%fuel_flow = data_table(:,14); 
%fuel_temp = data_table(:,12);
%time = data_table(:,1);
sch_speed = timeseries(speed_metric,time);
battery_Current_Input = timeseries(battery_Current,time);
battery_soc_input = timeseries(battery_soc,time);
battery_voltage_input = timeseries(battery_Voltage,time);
%--------------------------------------------%
%Sim Parameters
LogAllVariables = 0; %Turn all logging on/off
sim_duration = time(length(time),:)+1;
simulation.setup.decimation = 1;
%--------------------------------------------%
%Physical Parameters
g = 9.81;
rd_grade = 0;     % default if variable not present
%--------------------------------------------%
%Constants
%--------------------------------------------%
%Chassis Model
engGenWeight = 130+50;
mass_vehicle = 1300+70+engGenWeight;%1431.991; %1300+70; %curb weight + driver mass in kg 1300+70
p_AirDensity = 1.23;      %Temperature Dependent
Cd_DragCoeff = 0.326; %Cd is 0 to 1 (0.326)
height = 1.627;
width = 1.590;
A_CrossSection = height*width*0.86; %without Mirrors or rails
%--------------------------------------------%
%Wheel Model
rolling_resistance1=0.006;
rolling_resistance2=0.00006; %Can tune 0.0001
wheel_radius=0.2921*0.95; %0.95 when loaded radius in meters original: 0.2921
wheel_intertia = 1.2; % 1.71 1
J_whl = wheel_intertia*4;
%--------------------------------------------%
%Final Drive 
fd_ratio = 3.87;
fd_inertia = 0.6;
%--------------------------------------------%
regenFrac_data = [0;0.80;0.84;0.90;0.94;0.94;0.95;0.96;0.97;0.97;0.97];
regenFrac_speed_bp = [0;2.5;5.5;8;11;14;16;19.5;22.5;25;27.5];
%--------------------------------------------%
%Motor Model 
J_motorInertia = 0.55;
r_mass = 0.64; %ratio of vechile mass on driven axels

effiency_points = [ ...
    0.87 0.875 0.88 0.885 0.89 0.89 0.89 0.89  0.89  0.89  0.89  0.86  0.85  0.84  0.83;
    0.87 0.875 0.88 0.885 0.89 0.89 0.89 0.89  0.89  0.89  0.89  0.86  0.85  0.84  0.83;
    0.945 0.925 0.86 0.87 0.87 0.87 0.87 0.88 0.915 0.895 0.875 0.845 0.850 0.840 0.800; %15
    0.945 0.925 0.86 0.87 0.87 0.87 0.87 0.89 0.915 0.895 0.875 0.845 0.850 0.840 0.800; %19
    0.940 0.920 0.94 0.890 0.88 0.88 0.88 0.90 0.905 0.885 0.865 0.835 0.840 0.830 0.790; %22.5
    0.95 0.99 0.995 0.990 0.990 0.985 0.95 0.900 0.885 0.875 0.865 0.845 0.835 0.825 0.790;
    0.95 0.99 0.995 0.990 0.990 0.985 0.95 0.900 0.885 0.875 0.865 0.845 0.835 0.825 0.790;
    0.96 0.995 0.995 0.99 0.990 0.990 0.95 0.900 0.885 0.875 0.865 0.845 0.835 0.825 0.790;
    0.965 0.99 0.995 0.99 0.99 0.985 0.95 0.890 0.875 0.865 0.850 0.825 0.810 0.800 0.770;
    0.95 0.985 0.985 0.985 0.975 0.975 0.92 0.910 0.895 0.885 0.865 0.835 0.815 0.805 0.770];

speed_efficiency_bp = [0;7.5;15;19;22.5;27.5;30;37.5;40;45].*(fd_ratio/wheel_radius);
torque_efficiency_bp = [0;20;40;60;70;75;80;100;150;200;250;300;350;400;550];
%--------------------------------------------%
max_velocity_Var = 40.2778; %m/s 40.2778
max_rpm_Var = (60*max_velocity_Var)/(2*pi*wheel_radius)*fd_ratio;
max_Torque_Var = 540; %Nm

Torque_Max_Table_Data = [440;440;440;440;420;400;350;325;300;250;225;220;210];
%Torque_Min_Table_Data = [-275 -280 -290 -295 -296 -300 -305 -310 -315 -320 -325 -330 -420];
Torque_Min_Table_Data = [-420 -330 -325 -320 -315 -310 -305 -300 -296 -295 -290 -280 -275];
%Torque_Min_Table_Data = [-250 -255 -260 -265 -270 -275 -280 -285 -290 -295 -300 -310 -380];
Torque_Table_Breakpoints = [0 3.8 8.3 12.22 16.11 24.16 32.2 40.27 48.33 56.38 64 72.5 80.5].*(fd_ratio/wheel_radius);
%--------------------------------------------%
%Elec Access Model 
elecAcess_power_avg = 538.15; %538.15
%--------------------------------------------%
%Battery
soc_min = 2;
battery_soc_max = 99.9;
coloumb_eff=0.987; %can tune should be 98 - 99
soc_init = 25;%battery_soc(1,1);
ess_plant_capacity= 55.76; %find 18400 Kwh at 330V
%ess_plant_init_temp= cell_Temp(1,1);
OCV_Table_bp = [14;20;30;40;50;60;70;80;90;99.96];
OCV_Table_data = [339.47;343.212;348.803;356.291;362.801;369.31;375.829;382.378;388.901;395.359];

%R_chg_data = [0.137;0.137;0.18;0.236;0.28;0.311;0.2537;0.2158;0.159;0.125;0.1022;0.084;0.023;0.014;0.04;0.0426;0.0086;0.02;0.0409];
R_chg_data = [0.095;0.094;0.093;0.092;0.091;0.090;0.089;0.089;0.08809;0.089;0.088;0.09714;0.09723;0.09714;0.0704;0.06426;0.0686;0.0602;0.060409];
R_chg_table = [0;15;20;25;30;35;40;45;50;55;60;65;70;75;80;85;90;95;100];
R_dischg_data = [0.12;0.1107;0.0974;0.097;0.0968;0.09239;0.0904;0.0876;0.086;0.0831;0.0818];
%R_dischg_data = [0.0407,0.0407;0.00974;0.061;0.0368;0.4239;0.0604;0.0426;0.0086;0.0581;0.02918];
R_dischg_table = [0;15;50;65;70;75;80;85;90;95;100];
%--------------------------------------------%
%Engine
MPC_reference_SOC = 30;
MPC_reference_VOC = 350;
MPC_reference_FuelConsumption = 0;
enginePower = 85 ;%kW
densityDiesel = 850;%g/L
crankingMode = 0;
idleMode = 1;
offMode = 2;
onMode = 3;
CD_threshold = 35;
CS_threshold = 25;
J_eng = 0.2;
T_starter = 50;
T_access = 14; 
T_i_eng = 2;
T_d_eng = 1;
K_eng = 5;
engine_d = 1.8;
omega_max_eng = 6000*pi/30; %rad/s
engine_temp = 90;
eng_t_max = [60;160;160;160;160;80;80;80;80;80];
eng_t_max_bp = [0;1000;1250;1750;2125;3000;3500;4000;5000;6000];%rpm
static_frict_coeff = -30;
coulomb_frict_coeff = -17.27;
viscous_frict_coeff = -28.99;
air_comp_t_coeff = -98.63;
acessory_power = 500;
idle_spd = 600*pi/30;
engFiredSpd = 600;
fuel_con_trq = [20;40;60;80;100;120;140;160];
fuel_con = [275 275 275 275 300 325 375 425 425;250 225 225 225 225 250 250 275 300;
            225 225 200 200 200 225 225 225 250;225 200 200 200 200 200 200 225 250;
            275 175 175 200 200 200 200 225 250;325 225 200 200 200 200 200 225 250;
            400 250 225 200 200 200 200 225 250;450 275 250 200 200 200 200 225 250];
fuel_con_spd = [1000;1500;1700;2000;2500;3000;3500;4000;4500];
soc_weight = 2000;%4000;
fuel_weight = 0.00;%0.015;
periodP = 7;
%--------------------------------------------%
%PID Speed Controller Terms
Kp = 1000; %1000 15000 filter the speed 

Ki = 20.25;%20.25
Ti = 1; %2000

Kd = 0;
Td = 0;
lin_spd_below_which_chas_stopped = 0.01;
%Sim 
out = sim("SiddarthKachu_FinalProject_Model");
%--------------------------------------------%
%%
%Sim Calcs
%sim_SOC_interp = interp1(BatteryData.ess_plant_soc.Time,BatteryData.ess_plant_soc.Data,time);
sim_V_interp = interp1(BatteryData.Volt_out.Time,BatteryData.Volt_out.Data,time);
sim_I_interp = interp1(Battery_Sum.time,Battery_Sum.signals.values,time);
%sim_I_interp = interp1(BatteryData.ess_plant_curr_out_simu.Time,BatteryData.ess_plant_curr_out_simu.Data,time);
%sim_Speed_interp = interp1(vch_lin_speed_sim_out.time,vch_lin_speed_sim_out.signals.values,time);
sim_power = sim_V_interp.*sim_I_interp;
sim_energy_use = trapz(time,sim_power)/(3.6*10^6);
eng_power_interp = interp1(engData.time,engData.signals.values(:,4).*engData.signals.values(:,5).*pi/30,time);
engine_energy_gen = trapz(genData.time,genData.signals.values(:,10))/(3.6*10^6);
engine_energy_use = trapz(genData.time,genData.signals.values(:,12))/(3.6*10^6);
fuel_consumption = engData.signals.values(length(engData.signals.values),1);
fuel_consumption_rate = engData.signals.values(:,14);
fuel_consumption_interp = interp1(engData.time,fuel_consumption_rate,time);
speed_interp = interp1(BatteryData.Volt_out.Time,BatteryData.Volt_out.Data,time);
%Mileage = ((trapz(time,fuel_consumption_interp)/3600)*10^5)/(densityDiesel*trapz(time,speed_interp));
Mileage = (trapz(time, (fuel_consumption_interp .* eng_power_interp)/3600)/1000 / densityDiesel) / (trapz(time, speed_interp)/1000) * 100;
Mileage_corr = (((trapz(time, (fuel_consumption_interp .* max(eng_power_interp,0)))/3600 / 1000) + ((BatteryData.ess_plant_soc.Data(length(BatteryData.ess_plant_soc.Data),1) - 25)*18.4)/(0.4 * 11.9)) / densityDiesel) / (trapz(time, speed_interp)/1000) * 100;
%Log Calcs
%logged_power = battery_Voltage.*battery_Current;
%logged_energy_use = trapz(time,logged_power);
SOC_percent_error = sqrt(sum((MPC_reference_SOC-BatteryData.ess_plant_soc.Data).^2)/length(time));
%soc_calc = sum((battery_soc - sim_SOC_interp).^2);
%percent_error = ((sim_energy_use-logged_energy_use)/logged_energy_use)*100;
%RMSE_SOC = sqrt(sum((battery_soc - sim_SOC_interp ).^2)/length(time));
%RMSE_Voltage = sqrt(sum((battery_Voltage - sim_V_interp ).^2)/length(time));
%RMSE_Current= sqrt(sum((battery_Current - sim_I_interp ).^2)/length(time));
%RMSE_Speed= sqrt(sum((Driver_spd_dmd.signals.values - vch_lin_speed_sim_out.signals.values).^2)/length(time));

T = table(sim_energy_use,engine_energy_use,engine_energy_gen,Mileage,Mileage_corr,SOC_percent_error,'VariableNames', {'Energy Use (kWh)','Cranking Energy Consumed (kWh)','Engine Energy Generated (kWh)','Fuel Consumption (L/100km)','Fuel Consumption Corrected (L/100km)','RMSE SOC'});
disp(T);
%Requested vs Actual speed plot
%--------------------------------------------%
%Plotting
figure
hold on; 
%plot(sim_time, Driver_spd_dmd.signals.values, 'b', 'DisplayName', 'Requested Speed'); 
plot(sim_time, vch_lin_speed_sim_out.signals.values, 'r', 'DisplayName', 'SImulated Chassis Speed'); % Plot actual speed
hold off; % Release the plot hold
legend show; % Display legend
xlabel('Time (s)'); 
ylabel('Speed (m/s)'); 
title('Requested Speed'); % Title for the plot

figure
hold on
plot(torque_sim_out.time, torque_sim_out.signals.values, 'r', 'DisplayName', 'Simulated Torque Out');
legend show
xlabel('Time (s)'); 
ylabel('Torque (Nm)'); 
title('Simulated Torque'); % Title for the plot

figure
hold on
plot(Battery_Sum.time,Battery_Sum.signals.values, 'r', 'DisplayName', 'Battery Current Out Sim');
%plot(engineSpd.time,engineSpd.signals.values,'b');
legend show
xlabel('Time (s)'); 
ylabel('Battery Current (A)'); 
title('Simulated Battery Current'); % Title for the plot

figure 
hold on 
plot(BatteryData.ess_plant_soc.Time, BatteryData.ess_plant_soc.Data, 'r', 'DisplayName', 'SOC');
%plot(time, battery_soc, 'b', 'DisplayName', 'SOC Data');
title('Battery SOC Test'); % Title for the plot
xlabel('Time (s)'); 
ylabel('Battery SOC (%)'); 
title('SOC'); % Title for the plot

figure 
hold on 
plot(BatteryData.Volt_out.Time, BatteryData.Volt_out.Data, 'r', 'DisplayName', 'Simulation Vout');
%plot(time, battery_Voltage, 'b', 'DisplayName', 'Voltage Data');
legend show
xlabel('Time (s)'); 
ylabel('Battery Voltage (V)'); 
title('Simualted Battery Voltage'); % Title for the plot

figure
hold on
plot(engineSpd.time,engineSpd.signals.values);
xlabel('Time (s)'); 
ylabel('Speed (RPM)'); 
title('Engine Speed'); % Title for the plot

figure
hold on
plot(genData.time,genData.signals.values(:,11),'r','DisplayName','Energy Generated');
plot(genData.time,genData.signals.values(:,13),'b','DisplayName','Energy Consumed by Cranking');
xlabel('Time (s)'); 
ylabel('Energy (J)'); 
title('Energy Generated and Consumed by Hybrid Engine'); % Title for the plot