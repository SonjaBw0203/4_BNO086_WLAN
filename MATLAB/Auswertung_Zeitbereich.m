%% Heatmap a_x gegen a_y je Sensor (eine Messung)
clear; clc; close all;
[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");          % Datei waehlen
if isequal(datei, 0), return; end                                  % Abbruch, falls nichts gewaehlt
txt = strtrim(readlines(fullfile(pfad, datei)));                   % Datei einlesen
txt = txt(count(txt, "|") == 3 & count(txt, " ") == 16);           % nur vollstaendige Datenzeilen
d = str2double(split(replace(txt, "|", " ")));                     % in Zahlen umwandeln
d = d(all(~isnan(d), 2), :);                                       % fehlerhafte Zeilen entfernen

%stufe = 1000/128;                                                  % Aufloesung in mm/s^2 = Kaestchengroesse
stufe = 9.6;
grenze = 70;                                                       % Achsenbereich +-60 mm/s^2 (fuer alle Sensoren gleich)

figEinzel = figure("Position", [100 100 1000 850]);                      % Figure
tl = tiledlayout(figEinzel, 2, 2, "TileSpacing", "compact");             % 2 x 2 Teilbilder
for k = 1:4
    S = d(d(:, 1) == k, :);                                        % Zeilen von Sensor k
    ax = S(:, 3) * 1000;                                           % a_x in mm/s^2
    ay = S(:, 4) * 1000;                                           % a_y in mm/s^2

    nexttile(tl); hold on; grid on;                                % Teilbild fuer Sensor k
    kanten = (-20.5 : 20.5) * stufe;                                   % Kaestchengrenzen genau zwischen den Messstufen
    %histogram2(ax, ay, kanten, kanten, "DisplayStyle", "tile", ...     % jede Messstufe liegt mittig in einem Kaestchen
         %      "ShowEmptyBins", "off", "Normalization", "probability");
     histogram2(ax, ay, kanten, kanten, "DisplayStyle", "tile", ...     % jede Messstufe liegt mittig in einem Kaestchen
               "ShowEmptyBins","off", "Normalization", "probability");
    plot(0, 0, "k+", "MarkerSize", 14, "LineWidth", 1.5);          % Nullpunkt
    plot(mean(ax), mean(ay), "r+", "MarkerSize", 14, "LineWidth", 2);   % Offset (Mittelwert)
    axis equal; xlim([-grenze grenze]); ylim([-grenze grenze]);    % gleiche Skalierung fuer alle Sensoren
    r = corrcoef(ax, ay);                                          % Korrelation zwischen x und y
    title(sprintf("Sensor %d:  \\mu_x = %.2f mm/s^2,  \\mu_y = %.2f mm/s^2,  \\rho_{xy} = %.2f", ...
          k, mean(ax), mean(ay), r(1, 2)));                        % Offset und Korrelation im Titel
    xlabel("a_x in mm/s^2"); ylabel("a_y in mm/s^2");
    colorbar;                                                      % Farbskala: Anteil der Werte
end
title(tl, datei, "Interpreter", "none");                           % Dateiname als Gesamttitel

%% NEU: Fusion der 4 Sensoren (Mittelwert auf gemeinsamer Zeitachse) als Heatmap
fs = 100;                                                          % NEU: Abtastrate des gemeinsamen Rasters in Hz
t0 = min(d(:, 2));                                                 % NEU: gemeinsamer Nullpunkt
tA = zeros(1, 4); tE = zeros(1, 4);                                % NEU: Start- und Endzeit je Sensor
for k = 1:4
    S = d(d(:, 1) == k, :);
    tA(k) = (S(1, 2) - t0) * 1e-6;                                 % NEU: erster Zeitpunkt von Sensor k
    tE(k) = (S(end, 2) - t0) * 1e-6;                               % NEU: letzter Zeitpunkt von Sensor k
end
tg = (max(tA) : 1/fs : min(tE))';                                  % NEU: Raster nur dort, wo alle 4 Sensoren Daten haben

AX = zeros(numel(tg), 4); AY = zeros(numel(tg), 4);                % NEU: interpolierte Werte, eine Spalte je Sensor
for k = 1:4
    S = d(d(:, 1) == k, :);                                        % NEU: Zeilen von Sensor k
    [t, iu] = unique((S(:, 2) - t0) * 1e-6);                       % NEU: Zeit in s, doppelte Zeitstempel entfernen
    AX(:, k) = interp1(t, S(iu, 3) * 1000, tg, "linear");          % NEU: a_x auf das gemeinsame Raster (mm/s^2)
    AY(:, k) = interp1(t, S(iu, 4) * 1000, tg, "linear");          % NEU: a_y auf das gemeinsame Raster (mm/s^2)
end
fx = mean(AX, 2);                                                  % NEU: fusioniertes a_x = Mittelwert der 4 Sensoren
fy = mean(AY, 2);                                                  % NEU: fusioniertes a_y

figFusion = figure("Position", [150 150 600 550]); hold on; grid on;           % NEU: eigene Figure
histogram2(fx, fy, "BinWidth", stufe/4, "DisplayStyle", "tile", ...    % NEU: feinere Kaestchen (Mittel aus 4 Stufen)
           "ShowEmptyBins", "off", "Normalization", "probability");
plot(0, 0, "k+", "MarkerSize", 14, "LineWidth", 1.5);              % NEU: Nullpunkt
plot(mean(fx), mean(fy), "r+", "MarkerSize", 14, "LineWidth", 2);  % NEU: Offset der fusionierten Daten
axis equal; xlim([-grenze grenze]); ylim([-grenze grenze]);        % NEU: gleiche Skalierung wie oben
r = corrcoef(fx, fy);                                              % NEU: Korrelation x-y der fusionierten Daten
title(sprintf("Fusion S1-S4:  \\mu_x = %.2f mm/s^2,  \\mu_y = %.2f mm/s^2,  \\rho_{xy} = %.2f", ...
      mean(fx), mean(fy), r(1, 2)));                               % NEU: Offset und Korrelation im Titel
xlabel("a_x in mm/s^2"); ylabel("a_y in mm/s^2"); colorbar;

% NEU: Rauschen einzeln vs. fusioniert
fprintf("Std a_x: einzeln (Mittel) %.2f | fusioniert %.2f mm/s^2\n", mean(std(AX)), std(fx));
fprintf("Std a_y: einzeln (Mittel) %.2f | fusioniert %.2f mm/s^2\n", mean(std(AY)), std(fy));

%% NEU: Heatmaps als PDF speichern (im Ordner der Logdatei)
[~, name] = fileparts(datei);                                                        % NEU: Dateiname ohne Endung
exportgraphics(figEinzel, fullfile(pfad, name + "_Heatmap_Einzel.pdf"), "ContentType", "vector");   % NEU: Sensoren 1-4 einzeln
exportgraphics(figFusion, fullfile(pfad, name + "_Heatmap_Fusion.pdf"), "ContentType", "vector");   % NEU: fusioniert

%% NEU: Korrelationsmatrix der Achsen x, y, z je Sensor und fusioniert
AZ = zeros(numel(tg), 4);                                          % NEU: a_z auf dem gemeinsamen Raster
for k = 1:4
    S = d(d(:, 1) == k, :);                                        % NEU: Zeilen von Sensor k
    [t, iu] = unique((S(:, 2) - t0) * 1e-6);                       % NEU: Zeit in s, doppelte Zeitstempel entfernen
    AZ(:, k) = interp1(t, S(iu, 5) * 1000, tg, "linear");          % NEU: a_z interpolieren (mm/s^2)
end
fz = mean(AZ, 2);                                                  % NEU: fusioniertes a_z

namen = ["a_x" "a_y" "a_z"];                                       % NEU: Achsenbeschriftung
fig = figure("Position", [100 100 1400 320]);                      % NEU: breite Figure
tl = tiledlayout(fig, 1, 5, "TileSpacing", "compact");             % NEU: 5 Matrizen nebeneinander
for k = 1:5
    if k <= 4
        R = corrcoef([AX(:, k) AY(:, k) AZ(:, k)], "Rows", "complete");   % NEU: Korrelation x, y, z von Sensor k
        titel = "Sensor " + k;
    else
        R = corrcoef([fx fy fz], "Rows", "complete");              % NEU: Korrelation der fusionierten Daten
        titel = "Fusion S1-S4";
    end
    h = heatmap(tl, namen, namen, round(R, 2));                    % NEU: Matrix als Heatmap, Werte in den Zellen
    h.Layout.Tile = k;                                             % NEU: in Teilbild k setzen
    h.ColorLimits = [-1 1];                                        % NEU: Farbskala von -1 bis +1
    h.Colormap = turbo;                                            % NEU: Farbschema
    h.Title = titel;                                               % NEU: Titel
    if k < 5, h.ColorbarVisible = "off"; end                       % NEU: Farbskala nur beim letzten Bild
end
title(tl, "Korrelation der Achsen (Ruhe)");                        % NEU: Gesamttitel