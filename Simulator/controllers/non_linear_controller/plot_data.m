%% Plot Data
close all; clear;
basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Simulator/controllers/non_linear_controller/data";
% basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Data/PURE_PURSUIT_HIGH_NOISE";
% basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Data/SMC_HIGH_NOISE";
% basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Data/OPEN_LOOP";

[imu.t, imu.v, imu.w] = read_sensor(basePath + "/sensor_imu.csv");
[enc.t, enc.v, enc.w] = read_sensor(basePath + "/sensor_encoders.csv");
[u.t, u.v, u.w, u.xe, u.ye, u.thetae, u.sigma1, u.sigma2, u.px, u.py] = read_control(basePath + "/control.csv");
[ekf.t, ekf.x, ekf.y, ekf.theta, ekf.v, ekf.w] = read_states(basePath + "/ekf.csv");
% [enc_m.t, enc_m.x, enc_m.y, enc_m.theta, enc_m.v, enc_m.w] = read_states(basePath + "/encoder_model.csv");
[imu_m.t, imu_m.x, imu_m.y, imu_m.theta, imu_m.v, imu_m.w] = read_states(basePath + "/imu_ext_model.csv");
[math_m.t, math_m.x, math_m.y, math_m.theta, math_m.v, math_m.w] = read_states(basePath + "/math_model.csv");
[gndT.t, gndT.x, gndT.y, gndT.theta, gndT.v, gndT.w] = read_states(basePath + "/groundTruth.csv");
[traj.t, traj.x, traj.y, traj.theta, traj.v, traj.w, traj.px, traj.py] = read_states_traj(basePath + "/trajectory.csv");
[path.x, path.y, path.theta, path.w, ~, ~ ] = read_states(basePath + "/path.csv");


%% Paths
% figure;
% plot(traj.x, traj.y, '-r', 'LineWidth', 3.0);
% hold on;
% grid on;
% plot(ekf.x, ekf.y, '--b', 'LineWidth', 2.0);

figure;
% input('Press Enter to begin');
step = 150;
for i = 2:step:length(traj.px)
     plot(traj.x, traj.y, '-r', 'LineWidth', 3.0);
     hold on; grid on;
     plot(ekf.x, ekf.y, '--b', 'LineWidth', 2.0);
     fill(traj.px(i, :), traj.py(i, :), 'r');
     fill(u.px(i, :), u.py(i, :), 'b', 'FaceAlpha', 0.5);
     % axis([-0.5 4.5 -1.5 1.5]);
     axis equal;
     % F(i-1) = getframe;
     pause(0.1);
     clf;
end
% figure;
% movie(F, 5);
% return;

% close all;
% return
figure;
clf;
plot(traj.x, traj.y, '-r', 'LineWidth', 3.0);
hold on;
grid on;
plot(ekf.x, ekf.y, '--b', 'LineWidth', 2.0);

for i = 2:step:length(traj.px)
     fill(traj.px(i, :), traj.py(i, :), 'r');
     fill(u.px(i, :), u.py(i, :), 'b', 'FaceAlpha', 0.5);
end
xlabel('X');
ylabel('Y');
legend({'Reference Path', 'Robot Path'})
axis equal;
ax = gca;
ax.FontSize = 16;
figure;

%%
% subplot(211);
tiledlayout(2, 1);
nexttile
plot(enc.t, enc.v,...
     imu.t, imu.v,...
     ekf.t, ekf.v, ...
     u.t, u.v,...
     traj.t, traj.v);
     % u.t, u.v);
legend({'v_{enc}', ...
        'v_{imu}', ...
        'v_{ekf}', ...
        'v_{u}', ...
        'v_{traj}'});
xlabel('t (s)');
ylabel('V (m/s)');
title('V');
grid on;
ax = gca;
ax.FontSize = 16;

% subplot(212);
nexttile
plot(enc.t, enc.w,...
     imu.t, imu.w,...
     ekf.t, ekf.w, ...
     u.t, u.w,...
     traj.t, traj.w);
     % u.t, u.w);
legend({'w_{enc}',...
        'w_{imu}',...
        'w_{ekf}',...
        'w_{u}',...
        'w_{traj}'});
xlabel('t [s]');
ylabel('W [rad/s]');
title('W');
grid on;
ax = gca;
ax.FontSize = 16;

figure
% subplot(121)
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'none');
nexttile
hold on;
plot(gndT.x, gndT.y, 'g', 'LineWidth', 2.0)
plot(ekf.x, ekf.y, '-r'); 
plot(math_m.x, math_m.y, '-.b')
plot(traj.x, traj.y, '--r', 'LineWidth', 2)
legend({'Ground Truth', 'EKF', 'Model', 'Trajectory'});
xlabel('X (m)');
ylabel('Y (m)');
title('Linear Position');
grid on;
axis equal;
ax = gca;
ax.FontSize = 16;

nexttile
hold on;
plot(gndT.t, gndT.theta * 180 / pi, '-g', 'LineWidth', 2.0);
plot(ekf.t, bound_theta(ekf) * 180 / pi, '-r');
plot(math_m.t, bound_theta(math_m) * 180 / pi, '-.b');
plot(traj.t, traj.theta * 180 / pi, '--r', 'LineWidth', 2);
legend({'Ground Truth', 'EKF', 'Model', 'Trajectory'});
xlabel('Time (s)');
ylabel('\theta (\circ)');
title('Angular Position');
grid on;
ax = gca;
ax.FontSize = 16;

figure
hold on;
plot(gndT.t, sqrt((gndT.x - ekf.x).^2 + (gndT.y - ekf.y).^2));
plot(gndT.t, sqrt((gndT.x - traj.x).^2 + (gndT.y - traj.y).^2));
% plot(gndT.t(1:end-1), sqrt((gndT.x(1:end-1) - math_m.x).^2 + (gndT.y(1:end-1) - math_m.y).^2));
ylabel('Error (m)');

ytl = get(gca, 'YTick'); % Get Controlling Left Ticks
yyaxis right
theta_error = 180/pi*sqrt((gndT.theta - bound_theta(ekf)).^2);
theta_error(theta_error > 100) = theta_error((theta_error > 100)) - 360;
plot(gndT.t, theta_error);

% theta_error = 180/pi*sqrt((gndT.theta(1:end-1) - bound_theta(math_m)).^2);
theta_error = 180/pi*sqrt((gndT.theta - bound_theta(traj)).^2);
theta_error(theta_error > 100) = theta_error((theta_error > 100)) - 360;
plot(gndT.t, theta_error, 'Color', [0.49,0.18,0.56]);

legend({'EKF_{xy} - GT', 'Traj_{xy} - GT', 'EKF_{\theta} - GT', 'Traj_{\theta} - GT'});
title('Tracking Error');
xlabel('Time (s)');
ylabel('Error (\circ)');

ytr = get(gca, 'YTick');                        % Get Right Tick Values
ytrv = linspace(min(ytr), max(ytr), numel(ytl));% Create New Right Tick Values Matching Number Of Left Ticks
ytrc = compose('%.2f',ytrv);                    % Tick Label Cell Array
set(gca, 'YTick',ytrv, 'YTickLabel',ytrc)       % Set New Right Tick Labels

grid on;
ax = gca;
ax.FontSize = 16;

figure
plot(u.t, u.xe, u.t, u.ye);
ylabel('x and y (m) ');

ytl = get(gca, 'YTick'); % Get Controlling Left Ticks
yyaxis right
plot(u.t, u.thetae*180/pi);
legend({'x_e', 'y_e', '\theta_e'});
ylabel('\theta (\circ)')
title('Error State');
xlabel('Time (s)');

ytr = get(gca, 'YTick');                        % Get Right Tick Values
ytrv = linspace(min(ytr), max(ytr), numel(ytl));% Create New Right Tick Values Matching Number Of Left Ticks
ytrc = compose('%.2f',ytrv);                    % Tick Label Cell Array
set(gca, 'YTick',ytrv, 'YTickLabel',ytrc)       % Set New Right Tick Labels

grid on;
ax = gca;
ax.FontSize = 16;

figure
plot(u.t, u.sigma1, u.t, u.sigma2);
legend({'\sigma_1', '\sigma_2'});
title('Sliding Variables');
xlabel('Time (s)')
ax = gca;
ax.FontSize = 16;
grid on;

%%
function bounded = bound_theta(data)
data.theta(data.theta > pi) = data.theta(data.theta > pi) - round(data.theta(data.theta > pi)/(2*pi))*2*pi;
bounded = data.theta;
end
