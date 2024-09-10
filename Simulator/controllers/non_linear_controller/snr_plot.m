%% 
tiledlayout(3,1, 'Padding', 'none');
nexttile;
plot_corrupted_signal(0.25, 0.02);
nexttile;
plot_corrupted_signal(0.25, 0.2);
nexttile;
plot_corrupted_signal(0.25, 0.5);

function plot_corrupted_signal(signal_amp, noise_std)
    Tpulse = 25;
    Fs = 100;
    t = -30:1/Fs:30;
    x = rectpuls(t,Tpulse) * signal_amp;

    rng default
    y = randn(size(x))*noise_std;

    s = x + y;
    pulseSNR = snr(x,y);
    disp("SNR = ");
    disp(pulseSNR);

    plot(t+30, s);
    grid on;
    hold on;
    plot(t+30, x, 'LineWidth', 2.0);

    title("Signal(A = " + signal_amp + " m/s) + Noise(std = " + noise_std + " m/s) | SNR = " + round(pulseSNR) + " dB");
    xlabel('Time (s)');
    ylabel('Signal (m/s)');
    legend({'Corrupted Signal', 'Original Signal'});
    ax = gca;
    ax.FontSize = 16;
end
