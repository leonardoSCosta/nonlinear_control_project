using CSV
using DataFrames
using Plots
using LaTeXStrings

gr()

struct SensorData
    t
    v
    w
end

struct ControlData
    t
    v
    w
    xe
    ye
    thetae
    sigma1
    sigma2
    px
    py
end

struct StateData
    t
    x
    y
    theta
    v
    w
end

struct TrajectoryData
    t
    x
    y
    theta
    v
    w
    px
    py
end

struct PathData
    x
    y
end

# Funções para ler os dados dos arquivos CSV
function read_sensor(filepath)
    df = CSV.read(filepath, DataFrame)
    data = SensorData(df.t, df.v, df.w)
    return data
end

function read_control(filepath)
    df = CSV.read(filepath, DataFrame)
    px = Matrix(df[:, ["p1x", "p2x", "p3x", "p4x", "p5x"]])
    py = Matrix(df[:, ["p1y", "p2y", "p3y", "p4y", "p5y"]])
    data = ControlData(df.t, df.v, df.w, df.xe, df.ye, df.thetae,
                       df.sigma1, df.sigma2, px, py)
    return data
end

function read_states(filepath)
    df = CSV.read(filepath, DataFrame)
    data = StateData(df.t, df.x, df.y, df.theta, df.v, df.w)
    return data
end

function read_path(filepath)
    df = CSV.read(filepath, DataFrame)
    data = PathData(df.x, df.y)
    return data
end

function read_states_traj(filepath)
    df = CSV.read(filepath, DataFrame)
    px = Matrix(df[:, ["p1x", "p2x", "p3x", "p4x", "p5x"]])
    py = Matrix(df[:, ["p1y", "p2y", "p3y", "p4y", "p5y"]])
    data = TrajectoryData(df.t, df.x, df.y, df.theta, df.v, df.w, px, py)
    return data
end

# Define o caminho base
basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Simulator/controllers/non_linear_controller/data"
# basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Data/PURE_PURSUIT_HIGH_NOISE"
# basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Data/SMC_HIGH_NOISE"
# basePath = "/home/leonardo/Documentos/FEI/Doutorado/ControleNaoLinear/Trabalho/Data/OPEN_LOOP"

# Lê os dados dos arquivos
imu = read_sensor(basePath * "/sensor_imu.csv")
enc = read_sensor(basePath * "/sensor_encoders.csv")

u = read_control(basePath * "/control.csv")
ekf = read_states(basePath * "/ekf.csv")

# enc_m = (;read_states(basePath * "/encoder_model.csv")...)
imu_m = read_states(basePath * "/imu_ext_model.csv")
math_m = read_states(basePath * "/math_model.csv")
gndT = read_states(basePath * "/groundTruth.csv")
traj = read_states_traj(basePath * "/trajectory.csv")
path = read_path(basePath * "/path.csv")

animate = false

# Plota os caminhos
p = plot(traj.x, traj.y, label="Reference Path", linewidth=3, color=:red);
plot!(ekf.x, ekf.y, label="Robot Path", linestyle=:dash, linewidth=2, color=:blue);
xlabel!("X");
ylabel!("Y");
gui()
savefig("reference_path.svg") 
# axis(:equal)


# Animação dos caminhos com preenchimento (descomente para usar)
if animate == true
    print("Creating animation...")
    step = 150
    anim = @animate for i in 2:step:size(traj.px, 1)

        plot(traj.x, traj.y, label="Reference Path", linewidth=3, color=:red, aspect_ratio=1)
        plot!(ekf.x, ekf.y, label="Robot Path", linestyle=:dash, linewidth=2, color=:blue)
        plot!(Shape(traj.px[i,:], traj.py[i,:]), fill=(0,:red), label="")
        plot!(Shape(u.px[i,:], u.py[i,:]), fill=(0,:blue), fillalpha=0.5, label="")
        # axis(:equal)
    end
    gif(anim, "animation.gif", fps = 10)
end


# Plota as velocidades linear e angular
p1 = plot(enc.t, enc.v, label=L"$v_{enc}$")
plot!(p1, imu.t, imu.v, label=L"$v_{imu}$")
plot!(p1, ekf.t, ekf.v, label=L"$v_{ekf}$")
plot!(p1, u.t, u.v, label=L"$v_{u}$")
plot!(p1, traj.t, traj.v, label=L"$v_{traj}$")
xlabel!(p1, L"$t (s)$")
ylabel!(p1, L"$V (m/s)$")
title!(p1, "V")

p2 = plot(enc.t, enc.w, label=L"$w_{enc}$")
plot!(p2, imu.t, imu.w, label=L"$w_{imu}$")
plot!(p2, ekf.t, ekf.w, label=L"$w_{ekf}$")
plot!(p2, u.t, u.w, label=L"$w_{u}$")
plot!(p2, traj.t, traj.w, label=L"$w_{traj}$")
xlabel!(p2, L"$t (s)$")
ylabel!(p2, L"$W (rad/s)$")
title!(p2, "W")

plot(p1, p2, layout=(2, 1))
savefig("linear_angular_velocities.svg")

# Função para limitar theta
function bound_theta(data)
    data.theta[data.theta.>pi] .-= round.(data.theta[data.theta.>pi] ./ (2 * pi)) .* 2 * pi
    return data.theta
end


# Plota as posições linear e angular com Ground Truth, EKF, Modelo e Trajetória.
p3 = plot(gndT.x, gndT.y, label="Ground Truth", linewidth=2, color=:green)
plot!(p3, ekf.x, ekf.y, label="EKF", color=:red)
plot!(p3, math_m.x, math_m.y, label="Model", linestyle=:dashdot, color=:blue)
plot!(p3, traj.x, traj.y, label="Trajectory", linestyle=:dash, linewidth=2, color=:red)
xlabel!(p3, L"$X (m)$")
ylabel!(p3, L"$Y (m)$")
title!(p3, "Linear Position")
# axis(:equal)


p4 = plot(gndT.t, gndT.theta * 180 / pi, label="Ground Truth", linewidth=2, color=:green)
plot!(p4, ekf.t, bound_theta(ekf) * 180 / pi, label="EKF", color=:red)
plot!(p4, math_m.t, bound_theta(math_m) * 180 / pi, label="Model", linestyle=:dashdot, color=:blue)
plot!(p4, traj.t, traj.theta * 180 / pi, label="Trajectory", linestyle=:dash, linewidth=2, color=:red)
xlabel!(p4, L"$Time (s)$")
ylabel!(p4, L"$\theta ( \circ)$")
title!(p4, "Angular Position")

plot(p3, p4, layout=(2, 1))
savefig("localization.svg")

p5 = plot(gndT.t, sqrt.((gndT.x - ekf.x).^2 + (gndT.y - ekf.y).^2), label="EKF")
plot!(gndT.t, sqrt.((gndT.x - traj.x).^2 + (gndT.y - traj.y).^2), label="Trajectory")
# plot!(gndT.t, sqrt.((gndT.x - math_m.x).^2 + (gndT.y - math_m.y).^2), label="Model")
xlabel!(p5, L"$Time (s)$")
ylabel!(p5, L"$Error (m)$")
ylabel!(L"$Error (m)$")

theta_error = 180/pi*sqrt.((gndT.theta - bound_theta(ekf)).^2)
p6 = plot(gndT.t, theta_error, label="EKF");
theta_error = 180/pi*sqrt.((gndT.theta - bound_theta(traj)).^2);
plot!(gndT.t, theta_error, label="Trajectory");
# theta_error = 180/pi*sqrt.((gndT.theta - bound_theta(math_m)).^2);
# plot!(gndT.t, theta_error, label="Model");
xlabel!(p6, L"$Time (s)$")
ylabel!(p6, L"$Error ( \circ)$")

plot(p5, p6, layout=(2, 1))
savefig("error.svg")
