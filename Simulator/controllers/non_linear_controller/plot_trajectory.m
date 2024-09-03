function plot_trajectory(x, y, color, arg, argVal)

for i = 1:50:length(x)
    plot(x(1:i), y(1:i), color, arg, argVal)
    drawnow
end

end
