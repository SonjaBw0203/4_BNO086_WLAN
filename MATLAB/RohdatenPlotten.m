%% Rohdaten mehrerer Logs plotten: je Achse eine Figure, je Datei ein Plot, je Sensor eine Farbe
clear; clc; close all;
[dateien, pfad] = uigetfile("*.log", "Logs auswaehlen", "MultiSelect", "on");  % Dateien auswaehlen
if isequal(dateien, 0), return; end                                          % Abbruch, falls nichts gewaehlt
dateien = string(dateien);                                                   % auch eine einzelne Datei als string

namen  = ["a_x" "a_y" "a_z" "\omega_x" "\omega_y" "\omega_z"];               % Achsennamen
einh   = ["m/s^2" "m/s^2" "m/s^2" "rad/s" "rad/s" "rad/s"];                  % Einheiten
spalte = [3 4 5 7 8 9];     % Spalte des Messwerts in d
zeit   = [2 2 2 6 6 6];     % zugehoerige Zeitstempel-Spalte (tA bzw. tG)
farbe  = lines(4);          % 4 Farben fuer die 4 Sensoren

for i = 1:6                                                       % je Achse eine Figure anlegen
    fig = figure("Name", namen(i));
    tl(i) = tiledlayout(fig, numel(dateien), 1);                  % je Datei ein Plot untereinander
end

for n = 1:numel(dateien)
    txt = strtrim(readlines(fullfile(pfad, dateien(n))));                 % Datei zeilenweise einlesen
    txt = txt(count(txt, "|") == 3 & count(txt, " ") == 16);              % nur vollstaendige Datenzeilen
    d = str2double(split(replace(txt, "|", " ")));                        % in Zahlen umwandeln
    d = d(all(~isnan(d), 2), :);                                          % fehlerhafte Zeilen entfernen
    % Spalten: 1 Sensor | 2 tA 3-5 a | 6 tG 7-9 g | 10 tQ 11-14 q
    t0 = min(d(:, 2));                                                    % Startzeit der Datei

    for i = 1:6
        ax = nexttile(tl(i)); hold(ax, "on");                             % Plot dieser Datei
        for k = 1:4
            S = d(d(:, 1) == k, :);                                       % Zeilen von Sensor k
            if i > 3                                                      % Gyro: doppelte Werte entfernen
                [~, iu] = unique(S(:, 6)); S = S(iu, :);
            end
            plot(ax, (S(:, zeit(i)) - t0) * 1e-6, S(:, spalte(i)), "Color", farbe(k, :));  % Rohwerte ueber Zeit in s
        end
        title(ax, dateien(n), "Interpreter", "none");                     % Dateiname als Titel
        xlabel(ax, "t in s"); ylabel(ax, namen(i) + " in " + einh(i));
        legend(ax, "S1", "S2", "S3", "S4"); grid(ax, "on");
    end
end

    mw = zeros(4, 3);                                                     % NEU: Zeilen = Sensoren, Spalten = x, y, z
    for k = 1:4
        mw(k, :) = mean(d(d(:, 1) == k, 3:5)) * 1000;                     % NEU: Mittelwert a_x, a_y, a_z in mm/s^2
    end
    disp(dateien(n));                                                     % NEU: Dateiname
    disp(array2table(round(mw, 2), "VariableNames", ["mu_x" "mu_y" "mu_z"], ...
         "RowNames", ["S1" "S2" "S3" "S4"]));                             % NEU: Tabelle der Mittelwerte in mm/s^2