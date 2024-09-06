%% Plot Data
close all; clear;
basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Simulator/controllers/non_linear_controller/data";
[imu.t, imu.v, imu.w] = read_sensor(basePath + "/sensor_imu.csv");
[enc.t, enc.v, enc.w] = read_sensor(basePath + "/sensor_encoders.csv");
[u.t, u.v, u.w, u.xe, u.ye, u.thetae, u.sigma1, u.sigma2] = read_control(basePath + "/control.csv");
[ekf.t, ekf.x, ekf.y, ekf.theta, ekf.v, ekf.w] = read_states(basePath + "/ekf.csv");
[enc_m.t, enc_m.x, enc_m.y, enc_m.theta, enc_m.v, enc_m.w] = read_states(basePath + "/encoder_model.csv");
[imu_m.t, imu_m.x, imu_m.y, imu_m.theta, imu_m.v, imu_m.w] = read_states(basePath + "/imu_ext_model.csv");
[math_m.t, math_m.x, math_m.y, math_m.theta, math_m.v, math_m.w] = read_states(basePath + "/math_model.csv");
[gndT.t, gndT.x, gndT.y, gndT.theta, gndT.v, gndT.w] = read_states(basePath + "/groundTruth.csv");
[traj.t, traj.x, traj.y, traj.theta, traj.v, traj.w] = read_states(basePath + "/trajectory.csv");
[path.x, path.y, path.theta, path.w, ~, ~ ] = read_states(basePath + "/path.csv");


%%
subplot(211);
plot(imu.t, imu.v,...
     enc.t, enc.v,...
     u.t, u.v,...
     ekf.t, ekf.v, ...
     traj.t, traj.v);
legend({'v_{imu}', ...
        'v_{enc}', ...
        'v_{u}', ...
        'v_{ekf}', ...
        'v_{traj}'});
xlabel('t [s]');
ylabel('V [m/s]');
title('V');
grid on;

subplot(212);
plot(imu.t, imu.w,...
     enc.t, enc.w,...
     u.t, u.w,...
     ekf.t, ekf.w, ...
     traj.t, traj.w);
legend({'w_{imu}',...
        'w_{enc}',...
        'w_{u}',...
        'w_{ekf}',...
        'w_{traj}'});
xlabel('t [s]');
ylabel('W [rad/s]');
title('W');
grid on;

figure
subplot(121)
plot(ekf.x, ekf.y, '-r'); hold on;
plot(     gndT.x, gndT.y, '-g') % enc_m.x, enc_m.y, '-b', ...
plot(     imu_m.x, imu_m.y, '-.r')
plot(     math_m.x, math_m.y, '--b')
plot(     traj.x, traj.y, '--r', 'LineWidth', 2)
plot(     path.x, path.y, '--g', 'LineWidth', 2);
legend({'EKF', 'Ground Truth',... % 'Encoder',
        'IMU', 'Model', 'Trajectory', 'Path'});
xlabel('x [m]');
ylabel('y [m]');
title('Posiçao Linear');
grid on;
% figure
% subplot(121)
% plot(ekf.x, ekf.y, '-r', ...
%      gndT.x, gndT.y, '-g', ...
%      traj.x, traj.y, '--r', 'LineWidth', 2);
% legend({'EKF', 'Ground Truth', 'Trajectory'});
% xlabel('x [m]');
% ylabel('y [m]');
% title('Posiçao Linear');
% grid on;


subplot(122)
plot(ekf.t, ekf.theta * 180 / pi, '-r', ...
     gndT.t, gndT.theta * 180 / pi, '-g', ... %enc_m.t, enc_m.theta * 180 / pi, '-b', ...
     imu_m.t, imu_m.theta * 180 / pi, '-.r', ...
     math_m.t, math_m.theta * 180 / pi, '--b', ...
     traj.t, traj.theta * 180 / pi, '--r', 'LineWidth', 2);
legend({'EKF', 'Ground Truth',... %'Encoder', ...
        'IMU', 'Model', 'Trajectory'});
xlabel('t [s]');
ylabel('\theta [grau]');
title('Posiçao Angular');
grid on;

figure
plot(gndT.t, sqrt((gndT.x - ekf.x).^2 + (gndT.y - ekf.y).^2), ...
     gndT.t, sqrt((gndT.x - traj.x).^2 + (gndT.y - traj.y).^2));
legend({'EKF - GT', 'Path - GT'});
title('Tracking Error');
xlabel('t [s]');
figure
plot(u.t, u.xe, u.t, u.ye, u.t, u.thetae);
legend({'x_e', 'y_e', '\theta_e'});
figure
plot(u.t, u.sigma1, u.t, u.sigma2);
legend({'\sigma_1', '\sigma_2'});
return
%% Animation
figure;
hold on;
grid on;
sz = 30;
% axis([-sz sz -sz sz]);
axis([-11 2 -12 2]);
plot_trajectory(gndT.x, gndT.y, '-g', 'LineWidth', 2.5);
plot_trajectory(ekf.x, ekf.y, '-r', 'LineWidth', 1.5);
% plot_trajectory(enc_m.x, enc_m.y, '-b', 'LineWidth', 0.5);
% plot_trajectory(imu_m.x, imu_m.y, '-.r', 'LineWidth', 0.5);
% plot_trajectory(math_m.x, math_m.y, '--b', 'LineWidth', 0.5);
plot_trajectory(traj.x, traj.y, 'ob', 'LineWidth', 2);
