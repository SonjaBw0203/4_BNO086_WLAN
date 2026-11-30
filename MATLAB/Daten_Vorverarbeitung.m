%% Datencheck: Sind alle Daten vollstaendig angekommen?
clear; clc; close all;
[dateien, pfad] = uigetfile("*.log", "Logs auswaehlen", "MultiSelect", "on");  % Dateien auswaehlen
if isequal(dateien, 0), return; end                                          % Abbruch, falls nichts gewaehlt
dateien = string(dateien);                                                   % auch einzelne Datei als string
farbe = lines(4);                                                            % 4 Farben fuer die 4 Sensoren

for n = 1:numel(dateien)
    txt = strtrim(readlines(fullfile(pfad, dateien(n))));           % Datei einlesen
    txt = txt(count(txt, "|") == 3 & count(txt, " ") == 16);        % nur vollstaendige Datenzeilen
    d = str2double(split(replace(txt, "|", " ")));                  % in Zahlen umwandeln
    d = d(all(~isnan(d), 2), :);                                    % fehlerhafte Zeilen entfernen
    t0 = min(d(:, 2));                                              % gemeinsamer Startzeitpunkt

    figure("Name", dateien(n));
    ax1 = subplot(2, 1, 1); hold on; grid on;                       % oben: Abstaende
    ax2 = subplot(2, 1, 2); hold on; grid on;                       % unten: Rate
    info = strings(4, 1);                                           % Kurzinfo je Sensor fuer die Legende

    for k = 1:4
        t  = (d(d(:, 1) == k, 2) - t0) * 1e-6;                      % Zeit von Sensor k in s
        dt = diff(t);                                               % Abstand zwischen zwei Werten
        plot(ax1, t(2:end), dt * 1000, ".", "Color", farbe(k, :));  % Abstand in ms ueber der Zeit
        [anz, kanten] = histcounts(t, 0:1:ceil(max(t)));            % Anzahl Werte je Sekunde
        stairs(ax2, kanten(1:end-1), anz, "Color", farbe(k, :));    % Rate in Hz ueber der Zeit
        nLuecken = sum(dt > 0.05);                                  % Luecken laenger als 50 ms
        info(k) = sprintf("S%d: %.1f Hz, %d Luecken, max %.0f ms", ...
                  k, numel(t) / (t(end) - t(1)), nLuecken, max(dt) * 1000);  % Zusammenfassung
    end

    yline(ax1, 50, "r--", "50 ms");                                 % Grenze fuer Luecken
    ylabel(ax1, "Abstand in ms"); set(ax1, "YScale", "log");        % logarithmisch, damit Spitzen sichtbar bleiben
    title(ax1, dateien(n), "Interpreter", "none");
    legend(ax1, info, "Location", "northwest");                     % Zusammenfassung als Legende
    ylabel(ax2, "Rate in Hz"); xlabel(ax2, "t in s"); ylim(ax2, [0 120]);
    legend(ax2, "S1", "S2", "S3", "S4");
    linkaxes([ax1 ax2], "x");                                       % beim Zoomen beide Plots mitbewegen
end