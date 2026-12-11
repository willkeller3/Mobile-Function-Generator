%% make_report_figures.m
% Figures 3, 4, 6 and 10 for the final report.

clear; close all;
cd(fileparts(mfilename("fullpath")));
outDir = fullfile(pwd, "figures");
if ~isfolder(outDir), mkdir(outDir); end
set(groot, "defaultAxesFontSize", 10);

fs = 100e3;      % DAC update rate (Hz)
f0 = 20.1e3;     % fitted output filter natural frequency (Hz)
Q  = 0.747;      % fitted output filter Q
blockColor = [0.92 0.95 0.98];

%% Figure 3: DDS block diagram, phase accumulator and table output
fig = figure("Units", "inches", "Position", [1 1 6.5 4.6], "Color", "w");

ax = axes(fig, "Position", [0 0.56 1 0.44]);
hold(ax, "on"); axis(ax, [0 100 0 40]); axis(ax, "off");
blocks = {
    [0.5 20 11 9],   {"Tuning", "word M", "(from f)"}
    [22 19.5 15 10], {"32-bit phase", "register \phi", "(clocked at f_s)"}
    [42 19.5 13 10], {"Top 10 bits", "k = \phi >> 22"}
    [60 19.5 14 10], {"1024-entry", "waveform table", "s = T[k]"}
    [79 19.5 20 10], {"code = 2048 + c", "+ (g\cdot s >> 15),", "clipped to 0-4095"}};
for k = 1:size(blocks, 1)
    p = blocks{k, 1};
    rectangle(ax, "Position", p, "Curvature", 0.15, "FaceColor", blockColor);
    text(ax, p(1) + p(3)/2, p(2) + p(4)/2, blocks{k, 2}, ...
         "HorizontalAlignment", "center", "FontSize", 8.5);
end
rectangle(ax, "Position", [14.4 21.9 5.2 5.2], "Curvature", [1 1], "FaceColor", "w");
text(ax, 17, 24.5, "+", "HorizontalAlignment", "center", "FontSize", 12);

hArrow(ax, 11.6, 14.3, 24.5);
hArrow(ax, 19.7, 21.8, 24.5);
hArrow(ax, 37.2, 41.8, 24.5);
hArrow(ax, 55.2, 59.8, 24.5);
hArrow(ax, 74.2, 78.8, 24.5);
plot(ax, [29.5 29.5 17 17], [19.5 17 17 21.6], "k-");
plot(ax, 17, 21.6, "k^", "MarkerFaceColor", "k", "MarkerSize", 4);
text(ax, 23, 14, "\phi[n+1] = (\phi[n] + M) mod 2^{32}", "HorizontalAlignment", "center", "FontSize", 8);
plot(ax, [89 89], [33 29.8], "k-");
plot(ax, 89, 29.8, "kv", "MarkerFaceColor", "k", "MarkerSize", 4);
text(ax, 89, 36, {"Gain g and offset c from", "V_{pp}, offset and K(f)"}, "HorizontalAlignment", "center", "FontSize", 8);
text(ax, 89, 14, {"\rightarrow DAC via I2S,", "100 kS/s"}, "HorizontalAlignment", "center", "FontSize", 8);
text(ax, 1, 38, "(a)", "FontWeight", "bold");

f = 7e3;                                  % example output frequency
M = floor(f * 2^32 / fs);
n = 0:40;
phi = mod(n * M, 2^32);
k = floor(phi / 2^22);
tab = sin(2*pi*(0:1023)/1024);

ax1 = axes(fig, "Position", [0.10 0.13 0.38 0.35]);
stairs(ax1, n, phi / 2^32, "LineWidth", 1.2); hold(ax1, "on");
plot(ax1, n, phi / 2^32, ".", "MarkerSize", 10, "Color", ax1.ColorOrder(1, :));
grid(ax1, "on");
xlabel(ax1, "Sample n (10 \mus each)"); ylabel(ax1, "Phase \phi / 2^{32} (cycles)");
title(ax1, "(b) Accumulator wraps once per period", "FontWeight", "normal");

ax2 = axes(fig, "Position", [0.60 0.13 0.38 0.35]);
stairs(ax2, n, tab(k + 1), "LineWidth", 1.2, "Color", ax2.ColorOrder(2, :)); hold(ax2, "on");
tt = linspace(0, 40, 800);
plot(ax2, tt, sin(2*pi*f*tt/fs), "--", "Color", [0.5 0.5 0.5]);
grid(ax2, "on");
xlabel(ax2, "Sample n (10 \mus each)"); ylabel(ax2, "s / 32767");
title(ax2, "(c) Table output, 7 kHz sine", "FontWeight", "normal");
legend(ax2, "Table output s", "Ideal sine", "Location", "southoutside", "Orientation", "horizontal", "Box", "off");
saveFigure(fig, outDir, "fig3_dds");

%% Figure 4: I2S frame timing
fig = figure("Units", "inches", "Position", [1 1 6.5 2.7], "Color", "w");
ax = axes(fig, "Position", [0.01 0.01 0.98 0.98]);
hold(ax, "on"); axis(ax, [-11 40 -0.6 9.6]); axis(ax, "off");
blue = [0 0.447 0.741];

tb = 0:0.5:32;                                 % one frame = 32 bit clocks
stairs(ax, tb, 7.6 + 0.8 * double(mod(0:numel(tb)-1, 2) == 0), "k");
text(ax, -0.8, 8.0, {"Bit clock", "\rightarrow DAC SCK"}, "HorizontalAlignment", "right", "FontSize", 8);

stairs(ax, [0 16 32 34], [5.3 6.1 5.3 5.3], "Color", blue, "LineWidth", 1.2);
text(ax, -0.8, 5.7, {"Word clock (LRCK)", "\rightarrow DAC chip select"}, "HorizontalAlignment", "right", ...
     "FontSize", 8, "Color", blue);

labels = ["DAC word, bits 15...0", "Same word (ignored)"];
fills  = {[0.85 0.91 0.96], [0.93 0.93 0.93]};
for h = 0:1
    x0 = 16 * h;
    patch(ax, x0 + [0 0.3 15.7 16 15.7 0.3], [3.4 3.8 3.8 3.4 3.0 3.0], fills{h + 1});
    text(ax, x0 + 8, 3.4, labels(h + 1), "HorizontalAlignment", "center", "FontSize", 7.5);
end
text(ax, -0.8, 3.4, {"Data out", "\rightarrow DAC SDI"}, "HorizontalAlignment", "right", "FontSize", 8);
text(ax, 8, 2.2, "word = 0x3000 + code", "HorizontalAlignment", "center", "FontSize", 7.5);

plot(ax, [20.3 16.3], [6.3 5.8], "k-");
plot(ax, 16.3, 5.8, "k<", "MarkerFaceColor", "k", "MarkerSize", 3);
text(ax, 20.5, 6.5, {"DAC latches the new", "value on this rising edge"}, "FontSize", 7.5);

plot(ax, [0 32], [1.2 1.2], "k-");
plot(ax, 0, 1.2, "k<", 32, 1.2, "k>", "MarkerFaceColor", "k", "MarkerSize", 4);
text(ax, 16, 0.0, "One frame = 32 bit clocks = 10 \mus  (3.2 MHz \div 32 = 100 kHz updates)", ...
     "HorizontalAlignment", "center", "FontSize", 8);
text(ax, 16, 9.2, "Bit clock = 32 MHz crystal \div 10 = 3.2 MHz", "HorizontalAlignment", "center", "FontSize", 8);
saveFigure(fig, outDir, "fig4_i2s_timing");

%% Figure 6: square-wave edge, measured and predicted by the fitted model
wf  = readtable("waveforms_1kHz.csv");
t   = wf.t_ms * 1e3;                          % time in us
y   = wf.square;
top = median(y(y > 0)); bot = median(y(y < 0));
mid = (top + bot) / 2; halfStep = (top - bot) / 2;

% Model: the DAC's 100 kS/s staircase through the fitted 2nd-order low-pass,
% simulated at 10 MHz with the bilinear transform
fsim = 10e6; w0 = 2*pi*f0; K = 2*fsim;
a0 = K^2 + w0/Q*K + w0^2;
b  = w0^2 * [1 2 1] / a0;
a  = [1, (2*w0^2 - 2*K^2)/a0, (K^2 - w0/Q*K + w0^2)/a0];
tm   = (0:round(4e-3*fsim) - 1) / fsim;
held = floor(tm * fs) / fs;                   % zero-order hold at 100 kS/s
x    = 2 * (mod(held * 1e3, 1) < 0.5) - 1;    % 1 kHz square, +-1
ym   = filter(b, a, x);

% Rising edge at 2 ms, after the filter has settled
win = tm > 2e-3 - 50e-6 & tm < 2e-3 + 150e-6;
tmw = (tm(win) - 2e-3) * 1e6;
ymw = mid + halfStep * ym(win);
xw  = mid + halfStep * x(win);

% Measured rising edge near 2 ms, aligned to the model at the 50% crossing
mw = t > 1950 & t < 2150;
tw = t(mw); yw = y(mw);
tw = tw - crossTime(tw, yw, mid) + crossTime(tmw, ymw, mid);

osMeas  = 100 * (max(yw)  - top) / (top - bot);
osModel = 100 * (max(ymw) - (mid + halfStep)) / (top - bot);
fprintf("Square-wave overshoot: measured %.1f%%, model %.1f%%\n", osMeas, osModel);

fig = figure("Units", "inches", "Position", [1 1 6.5 3.4], "Color", "w");
plot(tmw, xw, ":", "Color", [0.5 0.5 0.5]); hold on;
plot(tw, yw, "-", "LineWidth", 1.5);
plot(tmw, ymw, "--", "LineWidth", 1.3);
hold off; grid on;
xlim([-30 150]); ylim([-2.4 2.75]);
xlabel("Time from edge (\mus)"); ylabel("Voltage (V)");
title("Square-wave rising edge, 1 kHz, 4 V_{pp}", "FontWeight", "normal");
text(60, 0.8, {sprintf("Overshoot: %.1f%% measured,", osMeas), sprintf("%.1f%% predicted", osModel)}, "FontSize", 9);
legend("DAC staircase (model input)", "Measured", sprintf("Model (f_0 = %.1f kHz, Q = %.3f)", f0/1e3, Q), ...
       "Location", "southeast");
saveFigure(fig, outDir, "fig6_square_edge");

%% Figure 10: DC transfer and linearity
dmmSet  = [-2 -1 0 1 1.5 2];
dmmMeas = [-2.0018 -0.9997 -0.00188 0.9974 1.4960 1.9972];
c = polyfit(dmmSet, dmmMeas, 1);
residMv = 1000 * (dmmMeas - polyval(c, dmmSet));
fprintf("DC fit: gain %.5f, offset %.2f mV, residuals within %.2f mV\n", c(1), 1000*c(2), max(abs(residMv)));

fig = figure("Units", "inches", "Position", [1 1 6.5 3.0], "Color", "w");
subplot(1, 2, 1);
plot([-2.5 2.5], [-2.5 2.5], "--", "Color", [0.5 0.5 0.5]); hold on;
plot(dmmSet, dmmMeas, "o", "MarkerFaceColor", "auto");
hold off; grid on; axis([-2.5 2.5 -2.5 2.5]);
xlabel("Set offset (V)"); ylabel("Measured output (V)");
title(sprintf("DC transfer (gain %.5f)", c(1)), "FontWeight", "normal");
legend("Ideal", "Multimeter", "Location", "northwest");

subplot(1, 2, 2);
stem(dmmSet, residMv, "filled");
grid on; xlim([-2.5 2.5]); ylim([-2.5 2.5]);
xlabel("Set offset (V)"); ylabel("Residual (mV)");
title("Deviation from linear fit", "FontWeight", "normal");
saveFigure(fig, outDir, "fig10_dc");

fprintf("Saved figures to %s\n", outDir);

%% Local functions
function hArrow(ax, x1, x2, y)
    plot(ax, [x1 x2], [y y], "k-");
    plot(ax, x2, y, "k>", "MarkerFaceColor", "k", "MarkerSize", 4);
end

function t0 = crossTime(t, y, level)
    % Time of the first upward crossing of level, by linear interpolation
    i = find(y(:) > level, 1);
    t0 = t(i-1) + (level - y(i-1)) * (t(i) - t(i-1)) / (y(i) - y(i-1));
end

function saveFigure(fig, outDir, name)
    exportgraphics(fig, fullfile(outDir, name + ".png"), "Resolution", 300);
    exportgraphics(fig, fullfile(outDir, name + ".pdf"), "ContentType", "vector");
end