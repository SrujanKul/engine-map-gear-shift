% engine map, gear map and FTP-75 fuel economy
clear; clc; close all;

eng = engine_map();

% vehicle
veh.mass = 2800*0.45359237;
veh.g    = 9.81;
veh.CdA  = 0.26*4050*0.0254^2;
veh.rho  = 1.21;
h_cg     = 25*0.0254;
wbase    = 106.3*0.0254;
gas_den  = 0.74;                % kg/L

% wheels, rear wheel drive with 50/50 weight distribution
whl.radius    = 16*0.0254;
whl.f_rolling = 0.015;
whl.inertia   = 0.95;
mu = 1.15;
whl.traction_limit_acc =  mu*veh.mass*veh.g*0.5/(1 - mu*h_cg/wbase);
whl.traction_limit_dec = -mu*veh.mass*veh.g;

% driveline
trans.gear_ratio.gear  = 1:6;
trans.gear_ratio.ratio = [5.55 2.92 1.95 1.54 1.26 1.02];
trans.efficiency = 0.97;
trans.inertia    = 0.01;
fd.ratio      = 3.62;
fd.efficiency = 0.95;
fd.inertia    = 0.03;
trans.gear_map = gear_map(eng, trans.gear_ratio.ratio, fd.ratio, whl.radius);
[N_opt, T_opt] = optimal_line(eng);

load('data/FTP_drive_cycle_speed_profile.mat');
spd_profile = [time_in_s(:), velocity_in_mph(:)*0.44704];

out = sim('powertrain_ftp', 'StopTime', 'time_in_s(end)', 'ReturnWorkspaceOutputs', 'on');

%% results
N  = out.engine_rpm.Data(:);
Te = interp1(out.engine_torque.Time, out.engine_torque.Data(:), out.engine_rpm.Time);
v  = out.vehicle_speed.Data(:);
v_ref = interp1(spd_profile(:,1), spd_profile(:,2), out.vehicle_speed.Time);

fuel = trapz(out.fuel_rate.Time, out.fuel_rate.Data(:))/gas_den;    % L
dist = (out.dist.Data(end) - out.dist.Data(1))/1000;                % km
fprintf('max engine power %.1f kW\n', eng.max_power/1000);
fprintf('fuel %.3f L over %.2f km: %.2f L/100 km, %.1f mpg\n', fuel, dist, 100*fuel/dist, dist/1.609344/(fuel/3.785412));
fprintf('peak power in the cycle %.1f kW\n', max(Te.*N*2*pi/60)/1000);
fprintf('speed error: rms %.3f m/s, max %.3f m/s\n', sqrt(mean((v_ref - v).^2)), max(abs(v_ref - v)));

%% plots
figure
imagesc(trans.gear_map.V, trans.gear_map.power/1000, trans.gear_map.gear)
axis xy; colormap(parula(6)); colorbar
xlabel('Vehicle speed [m/s]'); ylabel('Power demand [kW]'); title('Gear')

figure; hold on
contourf(eng.BSFC.RPM, eng.BSFC.T, eng.BSFC.BSFC', 240:20:500)
colorbar
plot(N(1:20:end), Te(1:20:end), 'k.', 'MarkerSize', 4)
plot(eng.T_max.RPM, eng.T_max.T_max, 'r', 'LineWidth', 2)
plot(N_opt, T_opt, 'm', 'LineWidth', 2)
xlabel('Engine speed [rpm]'); ylabel('Torque [Nm]'); title('BSFC [g/kWh]')
legend('', 'FTP-75', 'full load', 'optimal line')
