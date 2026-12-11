%% plot_results.m
% Report figures for the handheld function generator.
% Run export_for_matlab.py first to make waveforms_1kHz.csv from the raw sweep file.

clear; close all;
cd(fileparts(mfilename("fullpath")));

%% Inputs
sweepFile    = "sweep_20261129_165733.csv";
beforeFile   = "response_20261129_004811.csv";
afterFile    = "response_20261129_005309.csv";
waveformFile = "waveforms_1kHz.csv";
outDir       = fullfile(pwd, "figures");

fs = 100e3;                 % DAC update rate (Hz)
scopeAccuracy = 25e-4;      % scope timebase accuracy, 25 ppm in percent

dmmSet  = [-2 -1 0 1 1.5 2];
dmmMeas = [-2.0018 -0.9997 -0.00188 0.9974 1.4960 1.9972];

tickLabels = categorical(["Timer + SPI", "I2S"]);
tickLabels = reordercats(tickLabels, ["Timer + SPI", "I2S"]);
tickRate   = [98628.31 100000.67];

if ~isfolder(outDir), mkdir(outDir); end
set(groot, "defaultAxesFontSize", 18, "defaultLineLineWidth", 2, "defaultLineMarkerSize", 9);

sweep  = readtable(sweepFile, "TextType", "string");
before = readtable(beforeFile, "TextType", "string");
after  = readtable(afterFile, "TextType", "string");
wf     = readtable(waveformFile);

%% Figure 1: measured waveforms at 1 kHz, 4 Vpp
fig = figure;
names  = ["sine", "saw", "triangle", "square"];
titles = ["Sine", "Sawtooth", "Triangle", "Square"];
for k = 1:4
    subplot(2, 2, k);
    plot(wf.t_ms, wf.(names(k)));
    grid on;
    xlim([0 3]); ylim([-2.5 2.5]);
    xlabel("Time (ms)"); ylabel("Voltage (V)");
    title(titles(k));
end
sgtitle("Measured output, 1 kHz, 4 Vpp");
saveFigure(fig, outDir, "fig_waveforms");

%% Fit the output stage: 2nd-order low-pass times the DAC's zero-order hold
[fB, gB] = sineResponse(before);
[fA, gA] = sineResponse(after);

cost = @(p) sum((responseModel(fB, p(1), p(2), fs) - gB).^2);
p = fminsearch(cost, [20e3 0.7]);
f0 = p(1); Q = p(2);
fprintf("Fitted output filter: f0 = %.2f kHz, Q = %.3f\n", f0 / 1e3, Q);

%% Figure 2: frequency response (Bode magnitude)
fFit = logspace(log10(100), log10(10e3), 300);
fExt = logspace(log10(10e3), log10(50e3), 200);

fig = figure;
semilogx(fB, 20 * log10(gB), "o"); hold on;
semilogx(fFit, 20 * log10(responseModel(fFit, f0, Q, fs)), "-");
semilogx(fExt, 20 * log10(responseModel(fExt, f0, Q, fs)), "--");
yline(-3, ":", "-3 dB");
hold off; grid on;
xlim([100 50e3]);
xlabel("Frequency (Hz)"); ylabel("Gain re 100 Hz (dB)");
title(sprintf("Output stage response (f_0 = %.1f kHz, Q = %.2f)", f0 / 1e3, Q));
legend("Measured (uncalibrated sine)", "Fit", "Fit, extrapolated", "Location", "southwest");
saveFigure(fig, outDir, "fig_response");

%% Figure 3: sine amplitude error before and after calibration
fig = figure;
plot(fB / 1e3, 100 * (gB - 1), "-o"); hold on;
plot(fA / 1e3, 100 * (gA - 1), "-o");
hold off; grid on;
xlabel("Frequency (kHz)"); ylabel("Amplitude error (%)");
title("Sine amplitude flatness, 4 Vpp");
legend("Before calibration", "After calibration", "Location", "southwest");
saveFigure(fig, outDir, "fig_flatness");

%% Figure 4: frequency error and DAC update rate
errPct = 100 * (sweep.freq_meas ./ sweep.freq_set - 1);
waves  = ["SINE", "SAW", "TRIANGLE", "SQUARE"];

fig = figure;
subplot(1, 2, 1);
for k = 1:4
    m = sweep.wave == waves(k);
    semilogx(sweep.freq_set(m), errPct(m), "o"); hold on;
end
yline(scopeAccuracy, "--"); yline(-scopeAccuracy, "--");
hold off; grid on;
ylim([-0.004 0.004]);
xlabel("Set frequency (Hz)"); ylabel("Frequency error (%)");
title("Output frequency error");
legend("Sine", "Sawtooth", "Triangle", "Square", "Scope accuracy", "Location", "southeast");

subplot(1, 2, 2);
bar(tickLabels, 100 * (tickRate / fs - 1));
grid on;
ylabel("Update rate error (%)");
title("DAC update rate");
saveFigure(fig, outDir, "fig_frequency");

%% Figure 5: DC transfer and linearity
c = polyfit(dmmSet, dmmMeas, 1);
residMv = 1000 * (dmmMeas - polyval(c, dmmSet));

fig = figure;
subplot(1, 2, 1);
plot(dmmSet, dmmMeas, "o", [-2.5 2.5], [-2.5 2.5], "--");
grid on; axis([-2.5 2.5 -2.5 2.5]);
xlabel("Set offset (V)"); ylabel("Measured (V)");
title(sprintf("DC transfer, gain %.4f", c(1)));
legend("DMM reading", "Ideal", "Location", "northwest");

subplot(1, 2, 2);
stem(dmmSet, residMv, "filled");
grid on; ylim([-3 3]);
xlabel("Set offset (V)"); ylabel("Residual (mV)");
title("Deviation from linear fit");
saveFigure(fig, outDir, "fig_dc");

%% Summary
fGrid = 100:10:50e3;
g = responseModel(fGrid, f0, Q, fs);
fprintf("Fit residual: %.3f%% rms\n", 100 * sqrt(mean((responseModel(fB, f0, Q, fs) - gB).^2)));
fprintf("-3 dB point: %.1f kHz (filter alone %.1f kHz)\n", ...
        fGrid(find(g < 1 / sqrt(2), 1)) / 1e3, ...
        fGrid(find(lowpass2(fGrid, f0, Q) < 1 / sqrt(2), 1)) / 1e3);
fprintf("Frequency error: %+.5f%% to %+.5f%%\n", min(errPct), max(errPct));
fprintf("Sine flatness before: %+.2f%% to %+.2f%%\n", 100 * (min(gB) - 1), 100 * (max(gB) - 1));
fprintf("Sine flatness after:  %+.2f%% to %+.2f%%\n", 100 * (min(gA) - 1), 100 * (max(gA) - 1));

%% Local functions
function [f, g] = sineResponse(T)
    s = T(T.wave == "SINE", :);
    f = s.freq_set;
    g = s.vpp_fit / s.vpp_fit(1);
end

function h = lowpass2(f, f0, Q)
    x = f / f0;
    h = 1 ./ sqrt((1 - x.^2).^2 + (x / Q).^2);
end

function g = responseModel(f, f0, Q, fs)
    hold0 = @(f) sin(pi * f / fs) ./ (pi * f / fs);
    g = lowpass2(f, f0, Q) .* hold0(f) / (lowpass2(100, f0, Q) * hold0(100));
end

function saveFigure(fig, outDir, name)
    exportgraphics(fig, fullfile(outDir, name + ".png"), "Resolution", 300);
    exportgraphics(fig, fullfile(outDir, name + ".pdf"), "ContentType", "vector");
end