%% GPS live auf der Karte anzeigen
clear; clc; close all;

%% Verbindung
ip = "192.168.4.1";  port = 5000;                   % Adresse des ESP (eigenes WLAN) und Port
tc = tcpclient(ip, port, "Timeout", 5);             % mit dem ESP verbinden

%% Karte vorbereiten
fig = figure("Name", "GPS live");                   % Fenster schliessen = beenden
gx = geoaxes;  hold(gx, "on");                      % Achse mit Kartenhintergrund
geobasemap(gx, "satellite");                        % Satellitenbild ("streets" = Strassenkarte)
h(1) = geoplot(gx, NaN, NaN, "b.");                 % alle Positionen GPS 1
h(2) = geoplot(gx, NaN, NaN, "r.");                 % alle Positionen GPS 2
a(1) = geoplot(gx, NaN, NaN, "bo", "MarkerFaceColor", "b", "MarkerSize", 8);   % aktuelle Position GPS 1
a(2) = geoplot(gx, NaN, NaN, "ro", "MarkerFaceColor", "r", "MarkerSize", 8);   % aktuelle Position GPS 2
legend(gx, h, ["GPS 1" "GPS 2"]);                   % Legende nur fuer die Bahnen
title(gx, "Warte auf Fix ...");

%% Speicher
breite = {[], []};  laenge = {[], []};              % Positionen je GPS in Grad
sichtbar = [0 0];                                   % sichtbare Satelliten je GPS (aus GSV)
info = ["GPS 1: noch keine Daten", "GPS 2: noch keine Daten"];   % letzte Statuszeile je GPS
puffer = '';  t_aus = tic;  t_plot = tic;           % Empfangspuffer, Zeit seit Ausgabe / Plot

%% Hauptschleife
while ishandle(fig)
    if tc.NumBytesAvailable == 0, pause(0.01); continue; end          % nichts angekommen
    puffer = [puffer read(tc, tc.NumBytesAvailable, "char")];         % alles Angekommene anhaengen
    nl = find(puffer == newline);  if isempty(nl), continue; end      % noch keine komplette Zeile
    zeilen = splitlines(string(puffer(1:nl(end)-1)));                % komplette Zeilen herausnehmen
    puffer = puffer(nl(end)+1:end);                                   % Rest aufheben

    for z = 1:numel(zeilen)
        zl = char(strtrim(zeilen(z)));
        if ~startsWith(zl, 'G'), continue; end                        % nur GPS-Zeilen
        nr = str2double(zl(2));  if nr ~= 1 && nr ~= 2, continue; end % GPS-Nummer
        feld = split(zl, ',');                                        % in Felder zerlegen

        % GSV: Anzahl sichtbarer Satelliten
        if contains(zl, 'GSV') && numel(feld) >= 4 && strcmp(feld{3}, '1')
            sichtbar(nr) = str2double(strtok(feld{4}, '*'));          % Anzahl ohne Pruefsumme
            continue;
        end

         if startsWith(zl, 'G') && contains(zl, 'RMC')                  % nur RMC-Saetze auswerten
            feld = split(zl, ',');                                     % Satz an den Kommas trennen
            if numel(feld) >= 9 && strcmp(feld{3}, 'A')                % nur gueltige Saetze mit Fix
                v_gps = str2double(feld{8}) * 0.514444;                % Knoten in m/s umrechnen
                kurs_gps = str2double(feld{9});                        % Kurs in Grad, 0 = Norden
                fprintf("GPS %c: v = %.2f m/s, Kurs = %.1f Grad\n", zl(2), v_gps, kurs_gps); % Werte ausgeben
            end
        end

        % GGA: Position und Qualitaet
        if ~contains(zl, 'GGA') || numel(feld) < 10, continue; end
        fix  = str2double(feld{7});                                   % 0 = kein Fix, 1 = Fix
        sat  = str2double(feld{8});                                   % genutzte Satelliten
        hdop = str2double(feld{9});                                   % Guete der Satellitenverteilung
        if fix < 1                                                    % noch kein Fix
            info(nr) = sprintf("GPS %d: kein Fix  (sichtbar: %d Satelliten)", nr, sichtbar(nr));
            continue;
        end
        b = str2double(feld{3});  l = str2double(feld{5});            % ddmm.mmmm / dddmm.mmmm
        br = floor(b/100) + mod(b,100)/60;                            % Breite in Grad
        la = floor(l/100) + mod(l,100)/60;                            % Laenge in Grad
        if strcmp(feld{4}, 'S'), br = -br; end                        % Sued negativ
        if strcmp(feld{6}, 'W'), la = -la; end                        % West negativ
        breite{nr}(end+1) = br;  laenge{nr}(end+1) = la;              % Position merken
        info(nr) = sprintf("GPS %d: %.6f N  %.6f E  Hoehe %s m  genutzt %d / sichtbar %d Satelliten  HDOP %.2f", ...
                           nr, br, la, feld{10}, sat, sichtbar(nr), hdop);   % Statuszeile
    end

    % jede Sekunde Status im Command Window
    if toc(t_aus) > 1
        fprintf("%s\n%s\n\n", info(1), info(2));
        t_aus = tic;
    end

    % Karte 2x pro Sekunde aktualisieren
    if toc(t_plot) > 0.5
        for nr = 1:2
            if isempty(breite{nr}), continue; end                     % noch keine Position
            set(h(nr), "LatitudeData", breite{nr},      "LongitudeData", laenge{nr});        % Bahn
            set(a(nr), "LatitudeData", breite{nr}(end), "LongitudeData", laenge{nr}(end));   % aktuelle Position
        end
        if ~isempty(breite{1}) || ~isempty(breite{2})
            title(gx, "GPS live");
        end
        drawnow limitrate;  t_plot = tic;
    end
end

%% Aufraeumen
clear tc;                                                             % Verbindung trennen
save("GPS_" + string(datetime("now", "Format", "yyyy-MM-dd_HH-mm-ss")) + ".mat", "breite", "laenge");   % Positionen speichern