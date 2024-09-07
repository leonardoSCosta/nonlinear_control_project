%% Plot path
plot(x, y, '-r', 'LineWidth', 3.0);
grid on;
hold on;
xlabel('x');
ylabel('y');
axis equal;
dt = t(2)-t(1);

for i = 1:10:length(p1x)
    plot(x, y, '-r', 'LineWidth', 3.0);
    hold on;
    plot([p1x(i), p2x(i), p3x(i), p4x(i), p1x(i)],...
    [p1y(i), p2y(i), p3y(i), p4y(i), p1y(i)]);
    pause(dt);
    clf;
end
