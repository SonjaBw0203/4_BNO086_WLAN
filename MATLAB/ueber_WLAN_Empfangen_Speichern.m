%% WLAN-Rohdaten vom ESP empfangen und als .log speichern
% Vorher Laptop mit WLAN "ESP32S3_BNO" verbinden. Beenden: Fenster schliessen
clear; clc;
ordner = "C:\Users\Sonja\Documents\PlatformIO\Projects\4_BNO086_WLAN\MATLAB\Messungen_zur_Untersuchung_Offset_Rauschen\Mess1_langeRuhemessungen\Eigenkali_AN";  % Speicherort
s   = tcpclient("192.168.4.1", 5000);
fid = fopen(fullfile(ordner, "WLAN_" + string(datetime('now', 'Format', 'yyyy-MM-dd_HH-mm-ss')) + ".log"), 'w');
f   = figure('Name', 'Aufnahme laeuft - Fenster schliessen zum Beenden');
gestartet = false; % werden Daten empfangen?
bytes = 0;  % Anzahl empfangener Bytes
while ishandle(f)
    if s.NumBytesAvailable > 0
        b = read(s, s.NumBytesAvailable, "uint8");
        fwrite(fid, b);
        bytes = bytes + numel(b); % empfangene Bytes mitzaehlen
        if ~gestartet
            tStartUhr = string(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));  % Startuhrzeit merken
            fprintf("Uebertragung laeuft seit %s\n", string(datetime('now','Format','HH:mm:ss')));
            tStart = tic;
            gestartet = true;
        end
    end
    drawnow limitrate;
end
if gestartet                                            % nur wenn Daten kamen
    txt = sprintf("Start %s, Ende %s, Dauer %.0f s, %.1f MB", tStartUhr, ...   % Zusammenfassung erzeugen
        string(datetime('now','Format','HH:mm:ss')), toc(tStart), bytes/1e6);
    fprintf("%s\n", txt);                               % Endmeldung im Command Window
    fprintf(fid, "%% %s\n", txt);   % Zusammenfassung ans Ende des Logselse
else   
    fprintf("Keine Daten empfangen\n");                 % Hinweis, falls nichts ankam
end
fclose(fid); clear s   