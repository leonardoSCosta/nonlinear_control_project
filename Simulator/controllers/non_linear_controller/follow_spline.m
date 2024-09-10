%% Follow Spline
close all; clear;
% load spline_data.mat;

basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Simulator/controllers/non_linear_controller/data/OPEN_LOOP";
[path.x, path.y, path.theta, path.w, ~, ~ ] = read_states(basePath + "/path.csv");

pathPointsX = [0.1, 0.4, 1.2, 1.8, 2.0, 2.1, 2.5, 3.0, 4.0];
pathPointsY = [0.1, 0.7,  0.6,  1.1, 0.9, 0.5, -0.2, -1.0, 0.0];

% sp_theta = atan2(path.y, path.x);
A = [1*0, 0;
     1*0, 0;
     0, 1];
states = [path.x(1); path.y(1); path.theta(1)];
traj = [];

% subplot(121);
plot([path.x; 4], [path.y; 0], 'LineWidth', 1.5);
hold on;
plot(pathPointsX, pathPointsY, 'or', 'MarkerSize', 10);
title('Spline');
xlabel('x'); ylabel('y');
legend({'Spline', 'Path Points'})
grid on;
axis equal;
ax = gca;
ax.FontSize = 16;
% subplot(122);
% plot(path.theta); hold on; grid on;
% plot(diff(path.theta)/0.01);
% legend({'\theta', 'd\theta'});
% title('Spline \theta');
% ylabel('\theta');
% xlabel('i');
% figure;
% plot(cumsum(diff(path.theta)/0.01)*0.01); hold on;
% plot(path.theta - path.theta(1));

%%
dt = 0.1;
v = 0.2;

figure;
plot(path.x, path.y);
hold on;
for t = 0:dt:15
    i = 1;
    min_d = 1e3;

    for j = 1:1:length(path.x)
        d = sqrt((states(1)-path.x(j))^2 + (states(2)-path.y(j))^2);
        if d < min_d
            min_d = d;
            i = j;
        end
    end
    i = min(i+1, length(path.x));

    alpha = atan2(path.y(i) - states(2), path.x(i) - states(1)) - states(3);
    kappa = 2*sin(alpha)/sqrt((states(1)-path.x(i))^2 + (states(2)-path.y(i))^2);
    w = kappa * v;

    A = [cos(states(3)), 0;
         sin(states(3)), 0;
           0, 1];

    states = states + A * [v; w] * dt;
    traj = [traj; states'];
    plot(traj(end, 1), traj(end, 2), 'xb');
    drawnow;
    plot(path.x(i),path.y(i), 'or');
    drawnow;
end
%%
% plot(traj(:, 1), traj(:, 2));
% figure;
% plot(sp_theta);
% hold on;
% plot(traj(:, 3))

