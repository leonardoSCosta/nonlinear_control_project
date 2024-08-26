function plot_trajectory(x, y, color)

for i = 1:5:length(x)
    plot(x(1:i), y(1:i), color)
    drawnow
end

end
