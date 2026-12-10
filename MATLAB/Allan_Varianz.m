%% Allan-Varianz aus einer Ruhemessung
clear; clc; close all;

%% Log einlesen
[datei, pfad] = uigetfile("*.log", "Ruhemessung auswaehlen");      % Log auswaehlen
txt = strtrim(readlines(fullfile(pfad, datei)));                    % Datei zeilenweise einlesen
txt = txt(count(txt, "|") == 4);                                    % nur BNO-Zeilen (GPS-Zeilen fallen raus)
d = str2double(split(replace(txt, "|", " ")));                      % in Zahlen umwandeln
d = d(all(~isnan(d), 2), :);                                        % fehlerhafte Zeilen entfernen
% Spalten: 1 Sensor | 2 tG 3-5 Gyro | 6 tQ 7-10 Quaternion | 11 tR 12-14 Accelerometer | 15 tGrav 16-18 Gravity

%% Fusion wie im Filter: gemeinsames 100-Hz-Raster, Mittelwert der 4 Sensoren
fs = 100;  dt = 1/fs;                                               % Rasterfrequenz und Zeitschritt
for k = 1:4
    S = d(d(:,1) == k, :);                                          % Zeilen von Sensor k
    [tk, iu] = unique(S(:,11) * 1e-6);                              % Zeit in s, doppelte Zeitstempel entfernen
    zeit{k} = tk;  acc{k} = S(iu,12:14);  gyr{k} = S(iu,3:5);       % Zeit, Accelerometer, Drehrate von Sensor k
end
t = (max(cellfun(@(z) z(1), zeit)) : dt : min(cellfun(@(z) z(end), zeit)))';   % gemeinsames Zeitraster
f = zeros(numel(t),3);  om = zeros(numel(t),3);                     % Platz fuer fusionierte Werte
for k = 1:4
    f  = f  + interp1(zeit{k}, acc{k}, t) / 4;                      % Accelerometer aufs Raster, Mittelwert
    om = om + interp1(zeit{k}, gyr{k}, t) / 4;                      % Drehrate aufs Raster, Mittelwert
end
fprintf("Messdauer: %.1f min\n", (t(end) - t(1)) / 60);

%% Allan-Deviation je Achse berechnen
for j = 1:3
    [tau, ad_a(:,j)] = allan(f(:,j),  fs);                          % Accelerometer, Achse j
    [~,   ad_g(:,j)] = allan(om(:,j), fs);                          % Gyro, Achse j
end

%% Plot
figure("Name", "Allan-Deviation");
subplot(1,2,1); loglog(tau, ad_a); grid on;                          % Accelerometer
xlabel("\tau in s"); ylabel("Allan-Deviation in m/s^2"); title("Accelerometer"); legend("x","y","z");
subplot(1,2,2); loglog(tau, ad_g); grid on;                          % Gyro
xlabel("\tau in s"); ylabel("Allan-Deviation in rad/s"); title("Gyroskop"); legend("x","y","z");

%% Kennwerte ablesen
% Rauschen (Velocity / Angle Random Walk): Wert bei tau = 1 s
N_a = interp1(log(tau), log(mean(ad_a,2)), 0);  N_a = exp(N_a);    % Accelerometer, Mittel ueber Achsen
N_g = interp1(log(tau), log(mean(ad_g,2)), 0);  N_g = exp(N_g);    % Gyro, Mittel ueber Achsen
% Bias-Instabilitaet: Minimum der Kurve / 0,664
[B_a, i_a] = min(mean(ad_a,2));  B_a = B_a / 0.664;                 % Accelerometer
[B_g, i_g] = min(mean(ad_g,2));  B_g = B_g / 0.664;                 % Gyro
% Bias-Drift (Random Walk): aus dem letzten Punkt, nur gueltig wenn die Kurve dort wieder ansteigt
K_a = mean(ad_a(end,:)) * sqrt(3 / tau(end));                       % Accelerometer
K_g = mean(ad_g(end,:)) * sqrt(3 / tau(end));                       % Gyro

fprintf("\nAccelerometer: Rauschen N = %.2e m/s/sqrt(s), Bias-Instabilitaet = %.2e m/s^2 (bei tau = %.0f s)\n", N_a, B_a, tau(i_a));
fprintf("Gyroskop:      Rauschen N = %.2e rad/sqrt(s), Bias-Instabilitaet = %.2e rad/s (bei tau = %.0f s)\n", N_g, B_g, tau(i_g));
if i_a < numel(tau) - 3 && i_g < numel(tau) - 3                     % Kurve steigt am Ende wieder an
    fprintf("Bias-Drift: K_a = %.2e, K_g = %.2e\n", K_a, K_g);
else
    disp("Bias-Drift: Kurve steigt am Ende noch nicht an -> laengere Messung noetig");
end

% Umrechnung auf die Parameter in deinem ESKF (Q = sigma^2 * dt^2 bzw. sigma^2 * dt)
fprintf("\nWerte fuer das ESKF-Skript:\n");
fprintf("sigma_a  = %.4f;\n", N_a * sqrt(fs));                     % Rauschen pro Abtastwert
fprintf("sigma_g  = %.5f;\n", N_g * sqrt(fs));
fprintf("sigma_ba = %.1e;\n", K_a);                                 % nur verwenden, wenn Bias-Drift gueltig
fprintf("sigma_bg = %.1e;\n", K_g);

%% Hilfsfunktion: ueberlappende Allan-Deviation
function [tau, ad] = allan(x, fs)
    N = numel(x);                                                   % Anzahl Werte
    m = unique(round(logspace(0, log10(floor(N/10)), 50)));        % Clustergroessen (bis 1/10 der Messdauer)
    theta = [0; cumsum(x(:))] / fs;                                 % aufintegriertes Signal
    ad = zeros(numel(m),1);                                         % Platz fuer Ergebnis
    for i = 1:numel(m)
        k = m(i);  T = k / fs;                                      % Clustergroesse und tau
        dd = theta(1+2*k:end) - 2*theta(1+k:end-k) + theta(1:end-2*k);   % zweite Differenz
        ad(i) = sqrt(sum(dd.^2) / (2 * T^2 * (N - 2*k)));           % Allan-Deviation bei tau
    end
    tau = m(:) / fs;                                                % tau in s
end