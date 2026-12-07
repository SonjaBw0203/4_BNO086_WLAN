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
fenster = 60;               % Fensterlaenge des gleitenden Mittelwerts in s
for i = 1:6                                                       % je Achse zwei Figures anlegen
    fig = figure("Name", namen(i) + " roh");
    tl(i) = tiledlayout(fig, numel(dateien), 1);                  % Rohwerte: je Datei ein Plot
    fig = figure("Name", namen(i) + " gleitender Mittelwert");
    tm(i) = tiledlayout(fig, numel(dateien), 1);                  % gleitender Mittelwert: je Datei ein Plot
end
for n = 1:numel(dateien)
    txt = strtrim(readlines(fullfile(pfad, dateien(n))));                 % Datei zeilenweise einlesen
    txt = txt(count(txt, "|") == 3 & count(txt, " ") == 16);              % nur vollstaendige Datenzeilen
    d = str2double(split(replace(txt, "|", " ")));                        % in Zahlen umwandeln
    d = d(all(~isnan(d), 2), :);                                          % fehlerhafte Zeilen entfernen
    % Spalten: 1 Sensor | 2 tA 3-5 a | 6 tG 7-9 g | 10 tQ 11-14 q
    t0 = min(d(:, 2));                                                    % Startzeit der Datei
    for i = 1:6
        ax  = nexttile(tl(i)); hold(ax, "on");                            % Plot Rohwerte
        axm = nexttile(tm(i)); hold(axm, "on");                           % Plot gleitender Mittelwert
        h  = gobjects(1, 4);                                              % Handles Legende Rohwerte
        hm = gobjects(1, 4);                                              % Handles Legende Mittelwert
        for k = 1:4
            S = d(d(:, 1) == k, :);                                       % Zeilen von Sensor k
            [~, iu] = unique(S(:, zeit(i))); S = S(iu, :);                % doppelte Zeitstempel entfernen und sortieren
            t = (S(:, zeit(i)) - t0) * 1e-6;                              % Zeit in s
            y = S(:, spalte(i));                                          % Messwerte dieser Achse
            ym = movmean(y, fenster, "SamplePoints", t);                  % gleitender Mittelwert ueber 60 s
            h(k) = plot(ax, t, y, "Color", farbe(k, :));                  % Rohwerte
            yline(ax, mean(y), "--", "Color", farbe(k, :), "LineWidth", 1.5);   % Offset in Rohwert-Plot
            hm(k) = plot(axm, t, ym, "Color", farbe(k, :), "LineWidth", 1.5);   % gleitender Mittelwert
            yline(axm, mean(y), "--", "Color", farbe(k, :));                    % Gesamtmittelwert zum Vergleich
        end
        title(ax, dateien(n), "Interpreter", "none");                     % Titel Rohwerte
        xlabel(ax, "t in s"); ylabel(ax, namen(i) + " in " + einh(i));
        legend(ax, h, "S1", "S2", "S3", "S4"); grid(ax, "on");
        title(axm, dateien(n) + " – gleitender Mittelwert 60 s", "Interpreter", "none");  % Titel Mittelwert
        xlabel(axm, "t in s"); ylabel(axm, namen(i) + " in " + einh(i));
        legend(axm, hm, "S1", "S2", "S3", "S4"); grid(axm, "on");
    end
    mw = zeros(4, 3);                                                     % Zeilen = Sensoren, Spalten = x, y, z
    for k = 1:4
        mw(k, :) = mean(d(d(:, 1) == k, 3:5)) * 1000;                     % Mittelwert a_x, a_y, a_z in mm/s^2
    end
    disp(dateien(n));                                                     % Dateiname
    disp(array2table(round(mw, 2), "VariableNames", ["mu_x" "mu_y" "mu_z"], ...
         "RowNames", ["S1" "S2" "S3" "S4"]));                             % Tabelle der Mittelwerte in mm/s^2
end