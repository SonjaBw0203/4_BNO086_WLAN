clear; clc; close all;

%% Log Datei einlesen
[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");   % Datei auswaehlen
if isequal(datei,0) % abbrechen, wenn nichts gewählt
    return;
end

txt = strtrim(readlines(fullfile(pfad, datei)));    % alle Zahlen einlesen
txt = txt(count(txt, "|") == 4);    % nur BNO-Datenzeilen mit 5 Bloecken (GPS-Zeilen fallen raus)
d = str2double(split(replace(txt, "|", " ")));  % Zeilen in Zahlen zerlegen
d = d(all(~isnan(d),2),:);  % fehlerhafte Zeilen entfernen
d = [d(:,1), d(:,11), zeros(size(d,1),3), d(:,2:5), d(:,6:10), d(:,11:14), d(:,15:18)];
t0 = min(d(:,2));   % gemeinsamer Zeitnullpunkt

%% Schwerkraft selbst abziehen:
% Ruhe: Roll und Pitch aus dem Accelerometer bestimmen (R neu setzen)
% Bewegung: Neigung nur mit dem Gyro weiterdrehen, R_neu = R_alt * dR(omega*dt)
% mit R ins Weltsystem drehen, Schwerkraft [0; 0; g] abziehen
N = 15;             % Fensterlaenge Stillstandserkennung - ausprobieren
schwelle_a = 0.03;  % Schwelle Beschleunigung in m/s^2 - ausprobieren
schwelle_g = 0.05;  % Schwelle Drehrate in rad/s
dNeu = [];          % hier werden die Sensoren mit eigener linearer Beschleunigung gesammelt
for k = 1:4
    S = d(d(:,1) == k, :);                          % alle Zeilen dieses Sensors
    t = (S(:,2) - t0) * 1e-6;                       % Zeit in s
    f  = S(:,16:18);                                % Accelerometer (Beschleunigung + Schwerkraft) im Sensorsystem
    om = S(:,7:9);                                  % Drehrate im Sensorsystem
    fBetrag  = sqrt(f(:,1).^2 + f(:,2).^2 + f(:,3).^2);      % Betrag Accelerometer
    omBetrag = sqrt(om(:,1).^2 + om(:,2).^2 + om(:,3).^2);   % Betrag Drehrate
    ruhe = movstd(fBetrag, N) < schwelle_a & movmean(omBetrag, N) < schwelle_g;  % Ruhe dieses Sensors
    fGlatt = movmean(f, N);                         % geglaettetes Accelerometer (weniger Rauschen)
    R = eye(3);                                     % Drehung Sensorsystem -> Weltsystem (Start: keine Neigung)
    g = norm(fGlatt(1,:));                          % Betrag der Schwerkraft
    for n = 1:numel(t)
        if ruhe(n)                                  % Ruhe: Neigung aus dem Accelerometer
            fx = fGlatt(n,1); fy = fGlatt(n,2); fz = fGlatt(n,3);
            roll  = atan2(fy, fz);                  % Rollwinkel (Drehung um x)
            pitch = atan2(-fx, sqrt(fy^2 + fz^2));  % Nickwinkel (Drehung um y)
            Rx = [1 0 0; 0 cos(roll) -sin(roll); 0 sin(roll) cos(roll)];          % Drehmatrix um x
            Ry = [cos(pitch) 0 sin(pitch); 0 1 0; -sin(pitch) 0 cos(pitch)];      % Drehmatrix um y
            R = Ry * Rx;                            % Neigung neu setzen (Gyro-Fehler zurueckgesetzt)
            g = norm(fGlatt(n,:));                  % Betrag der Schwerkraft in dieser Ruhe
        elseif n > 1                                % Bewegung: Neigung nur mit dem Gyro
            phi = om(n,:)' * (t(n) - t(n-1));       % Drehwinkel-Vektor in diesem Zeitschritt (omega*dt)
            w = norm(phi);                          % Drehwinkel in rad
            if w > 0
                e = phi / w;                        % Drehachse (Einheitsvektor)
                K = [0 -e(3) e(2); e(3) 0 -e(1); -e(2) e(1) 0];   % Kreuzprodukt-Matrix der Achse
                dR = eye(3) + sin(w)*K + (1-cos(w))*K*K;          % kleine Drehung (Rodrigues-Formel)
                R = R * dR;                         % R_neu = R_alt * dR
            end
        end
        aWelt = R * f(n,:)' - [0; 0; g];            % ins Weltsystem drehen und Schwerkraft abziehen
        S(n,3:5) = (R' * aWelt)';                   % zurueck ins Sensorsystem, damit der Rest des Skripts gleich bleibt
    end
    dNeu = [dNeu; S];                               % Sensor k anhaengen
end
d = dNeu;                                           % ab hier rechnen alle Stufen mit der eigenen linearen Beschleunigung

%% Trajektorie aus Rohdaten Sensoren einzeln, Sensoreigenens Koordinatensystem
fig = figure("Name", datei, "Position", [50 50 1600 800]);   % breites Fenster, damit alle 7 Plots Platz haben
subplot(2,4,1);
hold on;
grid on;
axis equal;
farben = ["r", "g", "b", "m"];                              % eine Farbe pro Sensor
for k = 1:4                                                 % Sensor 1 bis 4
    S = d(d(:, 1) == k, :);                                 % alle Zeilen dieses Sensors
    [t, iu] = unique((S(:, 2) - t0) * 1e-6);                % Zeit in s, doppelte Zeitstempel entfernen
    S = S(iu, :);                                           % passende Zeilen behalten
    aS = S(:, 3:4);                                         % a_x', a_y' im Sensorsystem (ohne Drehung)
    vS = cumtrapz(t, aS);                                   % Beschleunigung -> Geschwindigkeit
    pS = cumtrapz(t, vS);                                   % Geschwindigkeit -> Position
    plot(pS(:, 1), pS(:, 2), farben(k));                    % Trajektorie dieses Sensors
end
plot(0, 0, "k+");                                           % Start
xlabel("x' in m"); ylabel("y' in m");                       % Achsen (Sensorsystem)
legend("S1", "S2", "S3", "S4", "Start");                    % Legende
title("Sensoren einzeln (Sensorsystem)");                   % Titel

%% Stufe 0: Drehung ins Weltsystem, Fusion der Sensordaten von Sensor 1-4, ansonsten keine Korrektur
fs = 100; % Abtastrate des gemeinsamen Zeitrasters

% Jeden Sensor ins Weltsystem drehen (2D, nur Gierwinkel)
for k = 1:4 % Sensor 1 bis 4
    S = d(d(:,1) == k,:);   % alle Zeilen dieses Sensors
    [t, iu] = unique((S(:,2) - t0) * 1e-6); % Zeit in s, doppelte Zeitstempel entfernen
    S = S(iu, :);   % passende Zeilen behalten

    aWelt = zeros(numel(t), 2); % Platz für a_x und a_y im Weltsystem
    for n = 1:numel(t)  % jeden Messwert einzeln
        w = S(n,11); % Quaternion zu jedem Zeitpunkt
        x = S(n,12);
        y = S(n,13);
        z = S(n,14);
        psi = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));  % Gierwinkel in rad
        R = [cos(psi), -sin(psi);   % 2D-Rotationsmatrix
            sin(psi), cos(psi)];
        aSensor = [S(n,3); S(n,4)]; % [a_x'; a_y'] im Sensorsystem
        aWelt(n,:) = (R * aSensor)';    % [a_x; a_Y] im Weltsystem
    end
    zeit{k} = t;    % Zeit dieses Sensors merken
    beschl{k} = aWelt;  % Weltbeschleunigung dieses Sensors merken
end

% Fusion: alle Sensoren auf einen gemeinsamen Zeitraster, dann mitteln
tStart = max([zeit{1}(1), zeit{2}(1), zeit{3}(1), zeit{4}(1)]); % alle Sensoren haben Daten ab hier
tEnde =  min([zeit{1}(end), zeit{2}(end), zeit{3}(end), zeit{4}(end)]); % alle Sensoren haben Daten bis hier
tg = (tStart : 1/fs : tEnde)';  % gemeinsames Zeitraster
summe = zeros(numel(tg),2); % Platz für die Summe
for k = 1:4
    summe = summe + interp1(zeit{k}, beschl{k}, tg);    % Sensor k aufs Raster legen und aufaddieren   
end
a = summe / 4;  % Mittelwert = fusionierte Beschleunigung
tg = tg - tg(1);    % Zeit ab 0

% Zweifache Integration (Trapezregel)
v = cumtrapz(tg,a);
p = cumtrapz(tg, v);

% Plotten
subplot(2,4,2);
hold on;
grid on;
axis equal;
plot(p(:, 1), p(:, 2), "b");                                % fusionierte Trajektorie x-y
plot(0, 0, "k+");                                           % Start
plot(p(end, 1), p(end, 2), "ro");                           % Ende
xlabel("x in m"); ylabel("y in m");                         % Achsen (Weltsystem)
title("Fusion S1-S4 (Weltsystem 2D)");                      % Titel
fprintf("Endabstand Stufe 0: %.2f m\n", norm(p(end, :)));           % Abstand Ende - Start

%% Stufe 1: Offset (Mittelwert) aus den ersten ruhigen Sekunden abziehen
% Mittelwert der fusionierten Daten in den ersten 5 Sekunden
t_OffsetBestimmung = 5; % Länge der Ruhephase am Anfang, aus der der Offset bestimmt werden soll
Offset = mean(a(tg < t_OffsetBestimmung, :));   % Mittelwerte von ax und ay

% zweifache Integration mit vorherigem Offsetabzug
% Zweifache Integration (Trapezregel)
v = cumtrapz(tg,a - Offset);
p = cumtrapz(tg, v);

% Plotten
subplot(2,4,3);
hold on;
grid on;
axis equal;
plot(p(:, 1), p(:, 2), "b");                                % fusionierte Trajektorie x-y
plot(0, 0, "k+");                                           % Start
plot(p(end, 1), p(end, 2), "ro");                           % Ende
xlabel("x in m"); ylabel("y in m");                         % Achsen (Weltsystem)
title("Offsetabzug aus den ersten" + t_OffsetBestimmung + "s");                      % Titel
fprintf("Endabstand Stufe 1: %.2f m\n", norm(p(end, :)));           % Abstand Ende - Start

%% Stufe 2: Offsetabzug aus den Pausen nachgeführt
% Stillstandserkennung
N = 15; % Fensterlänge - ausprobieren

% Bedingung 1: Accelerometer
schwelle_a = 0.03;    % Schwelle Beschleunigung in m/s^2 -> alles darunter gilt als stillstand - ausprobieren
ax = a(:,1) - Offset(1);    % ax ohne Offset
ay = a(:,2) - Offset(2);    % ay ohne Offset
aBetrag = sqrt(ax.^2 + ay.^2);  % Betrag nach Pythagoras
stillA = movstd(aBetrag, N) < schwelle_a; % Annahme Ruhe, wenn die Standardabweichung unter der Schwelle liegt

% Bedingung 2: Gyroskop
schwelle_g = 0.05;  % Schwelle Drehrate in rad/s
gSumme = zeros(numel(tg),1); % Platz für die Summe der 4 Sensoren
for k = 1:4
    S = d(d(:,1) == k, :);  % alle Zeilen dieses Vektors
    [t, iu] = unique((S(:,2) - t0) * 1e-6); % Zeit in s, doppelte Zeitstempel entfernen
    S = S(iu, :); % passende Zeilen behalten
    gBetragK = sqrt(S(:,7).^2 + S(:,8).^2 + S(:,9).^2); % Betrag der Winkelgeschw. aus gx, gy, gz nach Pythagoras
    gSumme = gSumme + interp1(t, gBetragK, tg + tStart); % aufs gemeinsame Raster legen und auffaddieren
end
gBetrag = gSumme / 4;   % fusionierter Betrag der Drehrate
stillG = movmean(gBetrag, N) < schwelle_g;  % Annahme Ruhe, wenn Mittelwert unter Schwelle

still = stillA & stillG; % Annahme Ruhe, wenn Acc und Gyro Ruhe

tMin = 1.0; % Mindestdauer einer Ruhephase - ausprobieren
nMin = tMin * fs;   % Mindestdauer in Anzahl Werten
OffsetAktuell = Offset;   % zu Beginn gilt der Start-Offset
OffsetVerlauf = zeros(numel(tg),2); % Offset für jeden Zeitpunkt
zaehler = 0;    % wie viele Wert schon in Ruhe?

for n = 1:numel(tg) % jeden Zeitpunkt einzeln
    if still(n) % Ruhe?
        zaehler = zaehler + 1; % ja, Pause dauert an, mitzählen
    else 
        if zaehler >= nMin  % war Pause lang genug?
            OffsetAktuell = mean(a(n-zaehler : n-1, :)); % Mittelwert der Werte aus der Pause
        end
        zaehler = 0;
    end
    OffsetVerlauf(n,:) = OffsetAktuell; % aktuellen Offset merken
end

% zweifache Integration mit vorherigem Offsetabzug
% Zweifache Integration (Trapezregel)
v = cumtrapz(tg,a - OffsetVerlauf);
p = cumtrapz(tg, v);

% Plotten
subplot(2,4,4);
hold on;
grid on;
axis equal;
plot(p(:, 1), p(:, 2), "b");                                % fusionierte Trajektorie x-y
plot(0, 0, "k+");                                           % Start
plot(p(end, 1), p(end, 2), "ro");                           % Ende
xlabel("x in m"); ylabel("y in m");                         % Achsen (Weltsystem)
title("Offset nachgefuehrt");                      % Titel
fprintf("Endabstand Stufe 2: %.2f m\n", norm(p(end, :)));           % Abstand Ende - Start

%% Stufe 3: ZUPT + Offsetkorrektur aus den ersten ruhigen Sekunden
dt = 1 / fs;
a_OffsetKorrigiert = a - Offset;    % Beschleunigung ohne Start Offset
v = zeros(numel(tg), 2);    % Platz für die Geschwindigkeit

for n = 2:numel(tg) % jeden Zeitpunkt ab dem zweiten
    v(n,:) = v(n-1,:) + 0.5 * (a_OffsetKorrigiert(n,:) + a_OffsetKorrigiert(n-1,:)) *dt;    % Trapezregel (als Schleife, damit man in jedem Schritt eingreifen kann wenn ein Stillstand erkannt wurde)
    if still(n) % Stillstand erkannt?
        v(n,:) = 0; % ZUPT: Geschwindigkeit auf 0 setzen
    end
end
p = cumtrapz(tg, v);

% Plotten
subplot(2,4,5);
hold on;
grid on;
axis equal;
plot(p(:, 1), p(:, 2), "b");                        % Trajektorie x-y
plot(0, 0, "k+");                                   % Start
plot(p(end, 1), p(end, 2), "ro");                   % Ende
xlabel("x in m"); ylabel("y in m");                 % Achsen
title("ZUPT + Start-Offset");                       % Titel
fprintf("Endabstand Stufe 3: %.2f m\n", norm(p(end, :)));   % Abstand Ende - Start

%% Stufe 4: ZUPT + Offset laufend nachgeführt
dt = 1 / fs;
a_OffsetKorrigiert = a - OffsetVerlauf;    % Beschleunigung ohne schwankenden Offset
v = zeros(numel(tg), 2);    % Platz für die Geschwindigkeit

for n = 2:numel(tg) % jeden Zeitpunkt ab dem zweiten
    v(n,:) = v(n-1,:) + 0.5 * (a_OffsetKorrigiert(n,:) + a_OffsetKorrigiert(n-1,:)) *dt;    % Trapezregel (als Schleife, damit man in jedem Schritt eingreifen kann wenn ein Stillstand erkannt wurde)
    if still(n) % Stillstand erkannt?
        v(n,:) = 0; % ZUPT: Geschwindigkeit auf 0 setzen
    end
end
p = cumtrapz(tg, v);

% Plotten
subplot(2,4,6);
hold on;
grid on;
axis equal;
plot(p(:, 1), p(:, 2), "b");                        % Trajektorie x-y
plot(0, 0, "k+");                                   % Start
plot(p(end, 1), p(end, 2), "ro");                   % Ende
xlabel("x in m"); ylabel("y in m");                 % Achsen
title("ZUPT + Offset nachgeführt");                       % Titel
fprintf("Endabstand Stufe 4: %.2f m\n", norm(p(end, :)));   % Abstand Ende - Start

%% Stufe 5: ZUPT + nachträgliche Positionsfehler-Korrektur
dt = 1 / fs;                                        % Zeitschritt in s
a_OffsetKorrigiert = a - OffsetVerlauf;    % Beschleunigung ohne schwankenden Offset
v = zeros(numel(tg), 2);                            % Platz fuer die Geschwindigkeit
anfang = 1;                                         % Index, an dem die aktuelle Bewegungsphase begonnen hat

for n = 2:numel(tg)                                 % jeden Zeitpunkt ab dem zweiten
    v(n,:) = v(n-1,:) + 0.5 * (a_OffsetKorrigiert(n,:) + a_OffsetKorrigiert(n-1,:)) * dt;   % Trapezregel
    if still(n)                                     % Stillstand?
        if ~still(n-1)                              % ... und davor war Bewegung -> Bewegungsphase ist gerade zu Ende
            rest = v(n,:);                          % Restgeschwindigkeit, die eigentlich 0 sein muesste
            idx = anfang : n-1;                     % alle Zeitpunkte dieser Bewegungsphase
            rampe = (idx - anfang + 1)' / (n - anfang + 1);   % steigt linear von ~0 auf ~1
            v(idx,:) = v(idx,:) - rampe * rest;     % Fehler linear verteilt abziehen
        end
        v(n,:) = 0;                                 % ZUPT: Geschwindigkeit auf 0 setzen
    elseif still(n-1)                               % keine Ruhe, aber davor Ruhe -> Bewegung beginnt
        anfang = n;                                 % Beginn der neuen Bewegungsphase merken
    end
end
p = cumtrapz(tg, v);                                % Geschwindigkeit -> Position (Trapezregel)

% Plotten
subplot(2,4,7);
hold on;
grid on;
axis equal;
plot(p(:, 1), p(:, 2), "b");                        % Trajektorie x-y
plot(0, 0, "k+");                                   % Start
plot(p(end, 1), p(end, 2), "ro");                   % Ende
xlabel("x in m"); ylabel("y in m");                 % Achsen
title("ZUPT + Offset nachgef. + Nachkorrektur");    % Titel
fprintf("Endabstand Stufe 5: %.2f m\n", norm(p(end, :)));   % Abstand Ende - Start

%% Kalman Filter Vergleich
%% Kalman Filter Vergleich
dt = 1 / fs;                                            % Zeitschritt des gemeinsamen Zeitrasters
pStufe5 = p;                                            % Ergebnis von Stufe 5 als Referenz merken

% 1) + 2) Linearer KF je Achse auf der fusionierten Weltbeschleunigung a (Zustand: p, v, Bias)
[pKFx, pRTSx] = kfZupt(a(:,1), still, dt);              % x-Achse: vorwaerts (Echtzeit) und mit RTS-Glaettung
[pKFy, pRTSy] = kfZupt(a(:,2), still, dt);              % y-Achse: vorwaerts (Echtzeit) und mit RTS-Glaettung
pKF  = [pKFx, pKFy];                                    % KF vorwaerts
pRTS = [pRTSx, pRTSy];                                  % KF + RTS

% 3) + 4) ESKF: braucht Accelerometer und Gyro im Sensorsystem, fusioniert auf dem gemeinsamen Raster
fSumme  = zeros(numel(tg), 3);                          % Platz fuer die Summe Accelerometer
omSumme = zeros(numel(tg), 3);                          % Platz fuer die Summe Drehrate
for k = 1:4
    S = d(d(:,1) == k, :);                              % alle Zeilen dieses Sensors
    [t, iu] = unique((S(:,2) - t0) * 1e-6);             % Zeit in s, doppelte Zeitstempel entfernen
    S = S(iu, :);                                       % passende Zeilen behalten
    fSumme  = fSumme  + interp1(t, S(:,16:18), tg + tStart);   % Accelerometer aufs Raster legen und aufaddieren
    omSumme = omSumme + interp1(t, S(:,7:9),   tg + tStart);   % Drehrate aufs Raster legen und aufaddieren
end
fF  = fSumme / 4;                                       % fusioniertes Accelerometer
omF = omSumme / 4;                                      % fusionierte Drehrate

fStart = mean(fF(tg < 5, :));                           % Accelerometer in der Ruhe am Anfang
gStart = norm(fStart);                                  % Betrag der Schwerkraft
roll   = atan2(fStart(2), fStart(3));                   % Start-Rollwinkel
pitch  = atan2(-fStart(1), sqrt(fStart(2)^2 + fStart(3)^2));   % Start-Nickwinkel
Rx = [1 0 0; 0 cos(roll) -sin(roll); 0 sin(roll) cos(roll)];   % Drehmatrix um x
Ry = [cos(pitch) 0 sin(pitch); 0 1 0; -sin(pitch) 0 cos(pitch)]; % Drehmatrix um y
[pESKF, pESKFRTS] = eskfZupt(fF, omF, still, dt, gStart, Ry * Rx);   % ESKF vorwaerts und mit RTS-Glaettung

% Vergleich plotten und Strecke je Schwenk ausgeben
namen = ["Stufe 5", "KF (Echtzeit)", "KF + RTS", "ESKF (Echtzeit)", "ESKF + RTS"];   % Titel
P = {pStufe5, pKF, pRTS, pESKF(:,1:2), pESKFRTS(:,1:2)};    % Trajektorien x-y
start = find(diff(still) == -1) + 1;                    % Indizes: Bewegung beginnt
ende  = find(diff(still) ==  1) + 1;                    % Indizes: Bewegung endet
figure("Name", datei + " - Kalman-Vergleich", "Position", [50 50 1600 450]);   % eigene Figure
for i = 1:5
    subplot(1, 5, i); hold on; grid on; axis equal;     % ein Plot je Methode
    plot(P{i}(:,1), P{i}(:,2), "b");                    % Trajektorie
    plot(0, 0, "k+");                                   % Start
    plot(P{i}(end,1), P{i}(end,2), "ro");               % Ende
    xlabel("x in m"); ylabel("y in m"); title(namen(i));
    strecke = [];                                       % Strecke je Schwenk
    for j = 1:numel(start)
        e = ende(find(ende > start(j), 1));             % Ende dieser Bewegungsphase
        if isempty(e) || tg(e) - tg(start(j)) < 1       % kein Ende oder zu kurz (< 1 s) -> ueberspringen
            continue;
        end
        strecke(end+1) = norm(P{i}(e,:) - P{i}(start(j),:));   % Abstand Anfang - Ende der Bewegung
    end
    fprintf("%-16s Schwenk: Mittel %.2f m, Std %.2f m, Min %.2f m, Max %.2f m\n", ...
            namen(i), mean(strecke), std(strecke), min(strecke), max(strecke));
end

%% Als PDF speichern
% [~, name] = fileparts(datei);                       % Dateiname des Logs ohne Endung
% exportgraphics(gcf, fullfile(pfad, name + "_Stufen.pdf"), "ContentType", "vector");   % aktuelle Figure als PDF

%% Funktionen

% Linearer Kalman-Filter mit ZUPT fuer eine Achse, Zustand x = [p; v; Bias]
function [pF, pS] = kfZupt(a, still, dt)
    sa = 0.05;  sb = 0.002;  sz = 0.01;                 % Rauschen: Beschleunigung, Bias-Drift, ZUPT-Messung
    F = [1 dt -0.5*dt^2; 0 1 -dt; 0 0 1];               % Uebergang: p und v aus a minus Bias
    B = [0.5*dt^2; dt; 0];                              % Einfluss der gemessenen Beschleunigung
    Q = sa^2*[dt^4/4 dt^3/2 0; dt^3/2 dt^2 0; 0 0 0] + diag([0 0 sb^2*dt]);   % Prozessrauschen
    H = [0 1 0];  Rm = sz^2;                            % Messung: Geschwindigkeit (ZUPT: v = 0)
    N = numel(a);
    x = zeros(3,1);  P = diag([0 1e-4 0.1^2]);          % Startzustand und Startunsicherheit
    xf = zeros(N,3); xp = xf; Pf = zeros(3,3,N); Pp = Pf;   % Speicher fuer RTS
    Pf(:,:,1) = P;  Pp(:,:,1) = P;
    for k = 2:N
        x = F*x + B*a(k-1);  P = F*P*F' + Q;            % Vorhersage
        xp(k,:) = x';  Pp(:,:,k) = P;                   % Vorhersage merken
        if still(k)                                     % Stillstand -> ZUPT-Update
            K = P*H' / (H*P*H' + Rm);                   % Kalman-Verstaerkung
            x = x + K*(0 - H*x);                        % Korrektur mit v = 0
            P = (eye(3) - K*H)*P;                       % Unsicherheit verkleinern
        end
        xf(k,:) = x';  Pf(:,:,k) = P;                   % gefilterten Zustand merken
    end
    xs = xf;                                            % RTS-Glaettung rueckwaerts
    for k = N-1:-1:1
        C = Pf(:,:,k)*F' / Pp(:,:,k+1);                 % Glaettungsverstaerkung
        xs(k,:) = (xf(k,:)' + C*(xs(k+1,:)' - xp(k+1,:)'))';
    end
    pF = xf(:,1);  pS = xs(:,1);                        % Positionen vorwaerts und geglaettet
end

% Error-State-Kalman-Filter mit ZUPT
% Nominal: Strapdown (R mit Gyro drehen, ins Weltsystem, g abziehen, integrieren)
% Fehlerzustand (15): dp, dv, Neigungsfehler, Accelerometer-Bias, Gyro-Bias
function [pF, pS] = eskfZupt(f, om, still, dt, g0, R0)
    sa = 0.05;  sg = 0.005;  sba = 1e-3;  sbg = 1e-4;  sz = 0.01;   % Rauschwerte
    N = size(f,1);
    p = zeros(3,1);  v = zeros(3,1);  R = R0;           % Startposition, -geschwindigkeit, -lage
    ba = zeros(3,1);  bg = zeros(3,1);                  % Start-Biase
    P = diag([0 0 0, 1e-4 1e-4 1e-4, deg2rad(1)^2*[1 1 1], 0.05^2*[1 1 1], 0.01^2*[1 1 1]]);   % Startunsicherheit
    H = [zeros(3) eye(3) zeros(3,9)];  Rz = sz^2*eye(3);    % Messung: Geschwindigkeit (ZUPT)
    pF = zeros(N,3);  Pf = zeros(15,15,N);  Pp = Pf;  Fk = Pf;  du = zeros(15,N);   % Speicher fuer RTS
    Pf(:,:,1) = P;
    for k = 2:N
        w  = om(k-1,:)' - bg;                           % Drehrate ohne Gyro-Bias
        aB = f(k-1,:)' - ba;                            % Beschleunigung ohne Accelerometer-Bias
        aW = R*aB - [0; 0; g0];                         % ins Weltsystem drehen, Schwerkraft abziehen
        dR = expSO3(w*dt);                              % Drehung in diesem Zeitschritt
        Fm = eye(15);                                   % Uebergangsmatrix des Fehlerzustands
        Fm(1:3,4:6)     = eye(3)*dt;                    % dp <- dv
        Fm(4:6,7:9)     = -R*skew(aB)*dt;               % dv <- Neigungsfehler
        Fm(4:6,10:12)   = -R*dt;                        % dv <- Accelerometer-Bias
        Fm(7:9,7:9)     = dR';                          % Neigungsfehler mitdrehen
        Fm(7:9,13:15)   = -eye(3)*dt;                   % Neigungsfehler <- Gyro-Bias
        p = p + v*dt + 0.5*aW*dt^2;                     % Nominal: Position
        v = v + aW*dt;                                  % Nominal: Geschwindigkeit
        R = R*dR;                                       % Nominal: Lage
        Q = zeros(15);                                  % Prozessrauschen
        Q(4:6,4:6)     = sa^2*dt^2*eye(3);
        Q(7:9,7:9)     = sg^2*dt^2*eye(3);
        Q(10:12,10:12) = sba^2*dt*eye(3);
        Q(13:15,13:15) = sbg^2*dt*eye(3);
        P = Fm*P*Fm' + Q;                               % Vorhersage der Unsicherheit
        Pp(:,:,k) = P;  Fk(:,:,k) = Fm;                 % fuer RTS merken
        if still(k)                                     % Stillstand -> ZUPT-Update
            K  = P*H' / (H*P*H' + Rz);                  % Kalman-Verstaerkung
            dx = K*(zeros(3,1) - v);                    % geschaetzter Fehler aus v = 0
            P  = (eye(15) - K*H)*P;                     % Unsicherheit verkleinern
            p  = p + dx(1:3);                           % Fehler in den Nominalzustand uebernehmen
            v  = v + dx(4:6);
            R  = R*expSO3(dx(7:9));
            ba = ba + dx(10:12);
            bg = bg + dx(13:15);
            du(:,k) = dx;                               % Korrektur fuer RTS merken
        end
        Pf(:,:,k) = P;  pF(k,:) = p';                   % Ergebnis merken
    end
    pS = pF;  ds = zeros(15,1);                         % RTS-Glaettung rueckwaerts auf dem Fehlerzustand
    for k = N-1:-1:1
        C  = Pf(:,:,k)*Fk(:,:,k+1)' / Pp(:,:,k+1);      % Glaettungsverstaerkung
        ds = C*(ds + du(:,k+1));                        % geglaetteter Fehler zum Zeitpunkt k
        pS(k,:) = pF(k,:) + ds(1:3)';                   % geglaettete Position
    end
end

% Kreuzprodukt-Matrix
function S = skew(v)
    S = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
end

% Drehmatrix aus Drehwinkel-Vektor (Rodrigues-Formel)
function R = expSO3(phi)
    w = norm(phi);                                      % Drehwinkel
    if w < 1e-12
        R = eye(3);                                     % keine Drehung
        return;
    end
    K = skew(phi / w);                                  % Kreuzprodukt-Matrix der Drehachse
    R = eye(3) + sin(w)*K + (1 - cos(w))*K*K;           % Rodrigues
end
