%% Plot Data
close all; clear;
basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Simulator/controllers/non_linear_controller/data";
[imu.t, imu.v, imu.w] = read_sensor(basePath + "/sensor_imu.csv");
[enc.t, enc.v, enc.w] = read_sensor(basePath + "/sensor_encoders.csv");
[u.t, u.v, u.w] = read_sensor(basePath + "/control.csv");
[ekf.t, ekf.x, ekf.y, ekf.theta, ekf.v, ekf.w] = read_states(basePath + "/ekf.csv");
[enc_m.t, enc_m.x, enc_m.y, enc_m.theta, enc_m.v, enc_m.w] = read_states(basePath + "/encoder_model.csv");
[imu_m.t, imu_m.x, imu_m.y, imu_m.theta, imu_m.v, imu_m.w] = read_states(basePath + "/imu_model.csv");
[math_m.t, math_m.x, math_m.y, math_m.theta, math_m.v, math_m.w] = read_states(basePath + "/math_model.csv");
[gndT.t, gndT.x, gndT.y, gndT.theta, gndT.v, gndT.w] = read_states(basePath + "/groundTruth.csv");

%%
subplot(211);
plot(imu.t, imu.v,...
     enc.t, enc.v,...
     u.t, u.v,...
     ekf.t, ekf.v);
legend({'v_{imu}', ...
        'v_{enc}', ...
        'v_{u}', ...
        'v_{ekf}'});
xlabel('t [s]');
ylabel('V [m/s]');
title('V');
grid on;

subplot(212);
plot(imu.t, imu.w,...
     enc.t, enc.w,...
     u.t, u.w,...
     ekf.t, ekf.w);
legend({'w_{imu}',...
        'w_{enc}',...
        'w_{u}',...
        'w_{ekf}'});
xlabel('t [s]');
ylabel('W [rad/s]');
title('W');
grid on;


% figure;
% hold on;
% grid on;
% axis([0 4 0 4]);
% plot_trajectory(ekf.x, ekf.y, '-r');
% plot_trajectory(gndT.x, gndT.y, '-g');
% plot_trajectory(enc_m.x, enc_m.y, '-b');
% plot_trajectory(imu_m.x, imu_m.y, '-.r');
% plot_trajectory(math_m.x, math_m.y, '--b');

figure
subplot(121)
plot(ekf.x, ekf.y, '-r', ...
     gndT.x, gndT.y, '-g', ...
     enc_m.x, enc_m.y, '-b', ...
     imu_m.x, imu_m.y, '-.r', ...
     math_m.x, math_m.y, '--b');
legend({'EKF', 'Ground Truth', 'Encoder', 'IMU', 'Model'});
xlabel('x [m]');
ylabel('y [m]');
title('Posiçao Linear');
grid on;


subplot(122)
plot(ekf.t, ekf.theta * 180 / pi, '-r', ...
     gndT.t, gndT.theta * 180 / pi, '-g', ...
     enc_m.t, enc_m.theta * 180 / pi, '-b', ...
     imu_m.t, imu_m.theta * 180 / pi, '-.r', ...
     math_m.t, math_m.theta * 180 / pi, '--b');
legend({'EKF', 'Ground Truth', 'Encoder', 'IMU', 'Model'});
xlabel('t [s]');
ylabel('\theta [rad]');
title('Posiçao Angular');
grid on;
