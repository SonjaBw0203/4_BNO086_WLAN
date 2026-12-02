%% Gierwinkel je Sensor ueber der Zeit, Mittelwert und Drift
clear; clc; close all;
[datei, pfad] = uigetfile("*.log", "Log auswaehlen");               % Datei auswaehlen
if isequal(datei, 0), return; end                                   % Abbruch, falls nichts gewaehlt
txt = strtrim(readlines(fullfile(pfad, datei)));                    % Datei einlesen
txt = txt(count(txt, "|") == 3 & count(txt, " ") >= 16);            % Datenzeilen (alte und neue Logs)
d = str2double(split(replace(txt, "|", " ")));                      % in Zahlen umwandeln
d = d(:, 1:14);                                                     % nur Spalten 1-14 (Status falls vorhanden weglassen)
d = d(all(~isnan(d), 2), :);                                        % fehlerhafte Zeilen entfernen
% Spalten: 1 Sensor | 2 tA 3-5 a | 6 tG 7-9 g | 10 tQ 11-14 q (w x y z)
t0 = min(d(:, 10));                                                 % gemeinsamer Startzeitpunkt (Quaternion-Zeit)
farbe = lines(4);                                                   % 4 Farben fuer die 4 Sensoren

fig = figure("Position", [100 100 1000 500]); hold on; grid on;
for k = 1:4
    S = d(d(:, 1) == k, :);                                         % Zeilen von Sensor k
    [~, iu] = unique(S(:, 10)); S = S(iu, :);                       % doppelte Quaternionen entfernen (nur 50 Hz)
    t = (S(:, 10) - t0) * 1e-6;                                     % Zeit in s
    w = S(:, 11); x = S(:, 12); y = S(:, 13); z = S(:, 14);         % Quaternion-Komponenten
    gier = atan2(2*(w.*z + x.*y), 1 - 2*(y.^2 + z.^2));             % Gierwinkel in rad (-pi ... pi)
    gier = rad2deg(unwrap(gier));                                   % Spruenge bei +-180 Grad entfernen, in Grad

    p = polyfit(t / 60, gier, 1);                                   % Gerade: Steigung = Drift in Grad/min
    mw = mean(gier);                                                % Mittelwert
    aenderung = mean(gier(end-49:end)) - mean(gier(1:50));          % Ende minus Anfang (je 1 s gemittelt)

    plot(t, gier, "Color", farbe(k, :), "LineWidth", 1.2);          % Gierwinkel ueber der Zeit
    fprintf("S%d: Mittelwert = %6.3f Grad | Aenderung Anfang->Ende = %6.3f Grad | Drift = %6.4f Grad/min\n", ...
            k, mw, aenderung, p(1));                                % Ausgabe im Command Window
end
xlabel("t in s"); ylabel("Gierwinkel in Grad");
legend("S1", "S2", "S3", "S4", "Location", "best");
title(datei, "Interpreter", "none");
[~, name] = fileparts(datei);                                                     % NEU: Dateiname ohne Endung
exportgraphics(fig, fullfile(pfad, name + "_Gierwinkel.pdf"), "ContentType", "vector");   % NEU: als PDF neben der Logdatei speichern