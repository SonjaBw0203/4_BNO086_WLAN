%% Live-Anzeige: 4 Quader drehen sich mit den Sensoren mit
% Vorher Laptop mit WLAN "ESP32S3_BNO" verbinden. Beenden: Fenster schliessen
clear; clc; close all;
s = tcpclient("192.168.4.1", 5000);                            % Verbindung zum ESP

ordner = "C:\Users\Sonja\Documents\PlatformIO\Projects\4_BNO086_WLAN\MATLAB\Messungen_Gierwinkel";  % NEU: Speicherort
if ~isfolder(ordner), mkdir(ordner); end                       % NEU: Ordner anlegen, falls nicht vorhanden
fid = fopen(fullfile(ordner, "WLAN_" + string(datetime('now', 'Format', 'yyyy-MM-dd_HH-mm-ss')) + ".log"), 'w');  % NEU: Logdatei oeffnen
tStartUhr = string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));   % NEU: Startzeit merken
tStart = tic; bytes = 0;                                       % NEU: Dauer und Datenmenge mitzaehlen

% --- Quader (Form einer Sensorplatine) ---
L = 2; B = 1.4; H = 0.3;                                       % Laenge (x), Breite (y), Hoehe (z)
V = [-L -B -H;  L -B -H;  L B -H; -L B -H;                     % 8 Eckpunkte: unten ...
     -L -B  H;  L -B  H;  L B  H; -L B  H] / 2;                % ... und oben
F = [1 2 3 4;                                                  % Flaeche 1: unten
     5 6 7 8;                                                  % Flaeche 2: oben
     1 2 6 5;                                                  % Flaeche 3: Seite -y
     2 3 7 6;                                                  % Flaeche 4: Seite +x (vorne)
     3 4 8 7;                                                  % Flaeche 5: Seite +y
     4 1 5 8];                                                 % Flaeche 6: Seite -x (hinten)
farben = [0.6 0.6 0.6;                                         % unten grau
          0.9 0.2 0.2;                                         % oben rot
          0.2 0.7 0.3;                                         % -y gruen
          1.0 0.85 0.1;                                        % +x gelb (vorne)
          0.2 0.7 0.3;                                         % +y gruen
          0.2 0.4 0.9];                                        % -x blau (hinten)

% --- Figure mit 4 Teilbildern ---
fig = figure("Name", "Live-Orientierung - Fenster schliessen zum Beenden", "Position", [100 100 900 800]);
tl = tiledlayout(fig, 2, 2, "TileSpacing", "compact");
reihenfolge = [4 3 2 1];                                       % Teilbild 1..4 zeigt Sensor 4, 3, 2, 1
for kachel = 1:4
    k = reihenfolge(kachel);                                   % Sensor in diesem Teilbild
    ax(k) = nexttile(tl, kachel);                              % Teilbild anlegen
    p(k) = patch(ax(k), "Vertices", V, "Faces", F, ...         % Quader zeichnen
                 "FaceVertexCData", farben, "FaceColor", "flat");
    axis(ax(k), "equal"); grid(ax(k), "on");
    xlim(ax(k), [-1.5 1.5]); ylim(ax(k), [-1.5 1.5]); zlim(ax(k), [-1.5 1.5]);  % feste Achsen
    view(ax(k), 30, 20);                                       % Blickwinkel schraeg von oben
    xlabel(ax(k), "x"); ylabel(ax(k), "y"); zlabel(ax(k), "z");
    title(ax(k), "Sensor " + k);
end

% --- Live-Schleife ---
puffer = "";                                                   % unvollstaendige Zeile vom letzten Lesen
while ishandle(fig)
    if s.NumBytesAvailable > 0
        b = read(s, s.NumBytesAvailable, "uint8");             % neue Daten holen
        fwrite(fid,b);
        bytes = bytes + numel(b);
        puffer = puffer + string(char(b(:)'));                 % an den Puffer haengen
        z = split(puffer, newline);                            % in Zeilen aufteilen
        puffer = z(end);                                       % letzte (evtl. unvollstaendige) Zeile aufheben
        z = strtrim(z(1:end-1));                               % vollstaendige Zeilen
        z = z(count(z, "|") == 3 & count(z, " ") >= 16);       % gueltige Datenzeilen (mit oder ohne Status)
        if ~isempty(z)
            d = str2double(split(replace(z, "|", " ")));       % in Zahlen umwandeln
            if numel(z) == 1, d = d'; end                      % bei nur einer Zeile: als Zeile drehen
            d = d(:, 1:14);                                    % Status-Spalten (falls vorhanden) weglassen
            for k = 1:4
                n = find(d(:, 1) == k, 1, "last");             % neueste Zeile von Sensor k
                if ~isempty(n)
                    q = d(n, 11:14);                           % Quaternion [w x y z]
                    R = quatZuR(q);                            % Rotationsmatrix
                    p(k).Vertices = (R * V')';                 % Quader drehen
                    [roll, nick, gier] = quatZuWinkel(q);      % Winkel in Grad
                    title(ax(k), sprintf("Sensor %d   Roll %4.0f°   Nick %4.0f°   Gier %4.0f°", ...
                          k, roll, nick, gier));               % Winkel im Titel
                end
            end
        end
    end
    drawnow limitrate;                                         % Bild aktualisieren (max. ca. 20 Mal pro s)
end
txt = sprintf("Start %s, Ende %s, Dauer %.0f s, %.1f MB", tStartUhr, ...    % NEU: Zusammenfassung
      string(datetime('now', 'Format', 'HH:mm:ss')), toc(tStart), bytes/1e6);
fprintf("%s\n", txt);                                          % NEU: im Command Window
fprintf(fid, "%% %s\n", txt);                                  % NEU: ans Ende des Logs
fclose(fid);                                                   % NEU: Logdatei schliessen
clear s                                                        % Verbindung schliessen

%% Hilfsfunktionen
function R = quatZuR(q)
    % Rotationsmatrix aus Quaternion [w x y z] (Sensor -> Welt)
    w = q(1); x = q(2); y = q(3); z = q(4);
    R = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);
         2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
         2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
end

function [roll, nick, gier] = quatZuWinkel(q)
    % Roll-, Nick- und Gierwinkel in Grad aus Quaternion [w x y z]
    w = q(1); x = q(2); y = q(3); z = q(4);
    roll = atan2d(2*(w*x + y*z), 1 - 2*(x^2 + y^2));           % Drehung um x
    nick = asind(max(-1, min(1, 2*(w*y - z*x))));              % Drehung um y (begrenzt auf +-90°)
    gier = atan2d(2*(w*z + x*y), 1 - 2*(y^2 + z^2));           % Drehung um z
end