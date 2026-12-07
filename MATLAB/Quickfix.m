clear; clc; close all;

%% Log Datei einlesen
[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");   % Datei auswaehlen
if isequal(datei,0) % abbrechen, wenn nichts gewählt
    return;
end

txt = strtrim(readlines(fullfile(pfad, datei)));    % alle Zahlen einlesen
txt = txt(count(txt, "|") == 3 & count(txt, " ") >= 22);    % nur Zeilen MIT Rohbeschleunigung (20 Werte)
d = str2double(split(replace(txt, "|", " ")));  % Zeilen in Zahlen zerlegen
d = d(:, 1:20); % alle 20 Spalten behalten (18:20 = Rohbeschleunigung rx, ry, rz)
d = d(all(~isnan(d),2),:);  % fehlerhafte Zeilen entfernen
t0 = min(d(:,2));   % gemeinsamer Zeitnullpunkt
tRuhe = 5;          % Laenge der Ruhephase am Anfang in s (fuer den Schwerkraftanteil je Sensor)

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
    gRuhe = mean(S(t < tRuhe, 18:19));                      % Schwerkraftanteil in x', y' (Ruhe, Sensor schraeg)
    aS = S(:, 18:19) - gRuhe;                               % Rohbeschleunigung x', y' ohne Schwerkraftanteil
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
    gRuhe = mean(S(t < tRuhe, 18:19));  % Schwerkraftanteil in x', y' aus der Ruhe (im Sensorsystem konstant)

    aWelt = zeros(numel(t), 2); % Platz für a_x und a_y im Weltsystem
    for n = 1:numel(t)  % jeden Messwert einzeln
        w = S(n,11); % Quaternion zu jedem Zeitpunkt
        x = S(n,12);
        y = S(n,13);
        z = S(n,14);
        psi = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));  % Gierwinkel in rad
        R = [cos(psi), -sin(psi);   % 2D-Rotationsmatrix
            sin(psi), cos(psi)];
        aSensor = [S(n,18) - gRuhe(1); S(n,19) - gRuhe(2)]; % Rohbeschleunigung minus Schwerkraftanteil, im Sensorsystem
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
title("Offsetabzug aus den ersten " + t_OffsetBestimmung + " s");                      % Titel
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

%% Stufe 5 mit Linear Acceleration (zum Vergleich)
% Jeden Sensor ins Weltsystem drehen, diesmal mit der Linear Acceleration
for k = 1:4                                                  % Sensor 1 bis 4
    S = d(d(:,1) == k,:);                                    % alle Zeilen dieses Sensors
    [t, iu] = unique((S(:,2) - t0) * 1e-6);                  % Zeit in s, doppelte Zeitstempel entfernen
    S = S(iu, :);                                            % passende Zeilen behalten
    aWeltLin = zeros(numel(t), 2);                           % Platz fuer a_x und a_y im Weltsystem
    for n = 1:numel(t)                                       % jeden Messwert einzeln
        w = S(n,11); x = S(n,12); y = S(n,13); z = S(n,14);  % Quaternion
        psi = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));       % Gierwinkel in rad
        R = [cos(psi), -sin(psi); sin(psi), cos(psi)];       % 2D-Rotationsmatrix
        aWeltLin(n,:) = (R * [S(n,3); S(n,4)])';             % Linear Acceleration ins Weltsystem
    end
    beschlLin{k} = aWeltLin;                                 % merken
end

% Fusion auf dasselbe Zeitraster wie oben
summe = zeros(numel(tg), 2);                                 % Platz fuer die Summe
for k = 1:4
    summe = summe + interp1(zeit{k}, beschlLin{k}, tg + tStart);   % tg wurde oben auf 0 verschoben, daher + tStart
end
aLin = summe / 4;                                            % fusionierte Linear Acceleration

% Offset aus den Pausen nachfuehren (gleiche Stillstaende wie oben)
OffsetLin = mean(aLin(tg < t_OffsetBestimmung, :));          % Start-Offset aus den ersten Sekunden
OffsetAktuell = OffsetLin;                                   % zu Beginn gilt der Start-Offset
OffsetVerlaufLin = zeros(numel(tg), 2);                      % Offset fuer jeden Zeitpunkt
zaehler = 0;                                                 % wie viele Werte schon in Ruhe
for n = 1:numel(tg)                                          % jeden Zeitpunkt einzeln
    if still(n)                                              % Ruhe?
        zaehler = zaehler + 1;                               % Pause dauert an, mitzaehlen
    else
        if zaehler >= nMin                                   % war die Pause lang genug?
            OffsetAktuell = mean(aLin(n-zaehler : n-1, :));  % Mittelwert der Pause = neuer Offset
        end
        zaehler = 0;                                         % Zaehler zuruecksetzen
    end
    OffsetVerlaufLin(n,:) = OffsetAktuell;                   % aktuellen Offset merken
end

% ZUPT + nachtraegliche Korrektur (wie Stufe 5)
aKorrLin = aLin - OffsetVerlaufLin;                          % Beschleunigung ohne Offset
v = zeros(numel(tg), 2);                                     % Platz fuer die Geschwindigkeit
anfang = 1;                                                  % Beginn der aktuellen Bewegungsphase
for n = 2:numel(tg)                                          % jeden Zeitpunkt ab dem zweiten
    v(n,:) = v(n-1,:) + 0.5 * (aKorrLin(n,:) + aKorrLin(n-1,:)) * dt;   % Trapezregel
    if still(n)                                              % Stillstand?
        if ~still(n-1)                                       % ... und davor Bewegung -> Bewegungsphase zu Ende
            rest = v(n,:);                                   % Restgeschwindigkeit
            idx = anfang : n-1;                              % alle Zeitpunkte der Bewegungsphase
            rampe = (idx - anfang + 1)' / (n - anfang + 1);  % linear von ~0 auf ~1
            v(idx,:) = v(idx,:) - rampe * rest;              % Fehler linear verteilt abziehen
        end
        v(n,:) = 0;                                          % ZUPT
    elseif still(n-1)                                        % Bewegung beginnt
        anfang = n;                                          % Beginn merken
    end
end
pLin = cumtrapz(tg, v);                                      % Position

% Plotten
subplot(2,4,8);
hold on;
grid on;
axis equal;
plot(pLin(:, 1), pLin(:, 2), "b");                           % Trajektorie x-y
plot(0, 0, "k+");                                            % Start
plot(pLin(end, 1), pLin(end, 2), "ro");                      % Ende
xlabel("x in m"); ylabel("y in m");                          % Achsen
title(["Stufe 5 mit", "Linear Acceleration"]);               % Titel
fprintf("Endabstand Stufe 5 (Linear Acceleration): %.2f m\n", norm(pLin(end, :)));   % Abstand Ende - Start

sgtitle(datei + " | Felder 1-7: Rohbeschleunigung, Feld 8: Linear Acceleration", "Interpreter", "none");   % Gesamttitel

%% Kalman-Filter mit RTS-Glaettung (Rohbeschleunigung)
aK = a - Offset;                                    % Beschleunigung ohne Start-Offset
pKF  = zeros(numel(tg), 2);                         % Position nur Kalman-Filter (vorwaerts)
pRTS = zeros(numel(tg), 2);                         % Position Kalman + RTS-Glaettung
biasRTS = zeros(numel(tg), 2);                      % geschaetzter Bias je Achse
for achse = 1:2                                     % x und y getrennt
    [xf, xs] = kalmanRTS(aK(:, achse), still, 1/fs);   % Filter und Glaettung fuer diese Achse
    pKF(:, achse)  = xf(:, 1);                      % Position aus dem Vorwaerts-Filter
    pRTS(:, achse) = xs(:, 1);                      % Position nach der Rueckwaertsglaettung
    biasRTS(:, achse) = xs(:, 3);                   % geschaetzter Bias
end

figKF = figure("Name", datei + " | Kalman");        % neue Figure
hold on; grid on; axis equal;
plot(p(:,1), p(:,2), "k");                          % Stufe 5 zum Vergleich
plot(pKF(:,1), pKF(:,2), "c");                      % nur Kalman-Filter
plot(pRTS(:,1), pRTS(:,2), "b", "LineWidth", 1.2);  % Kalman + RTS
plot(0, 0, "k+", "MarkerSize", 10, "LineWidth", 2); % Start
xlabel("x in m"); ylabel("y in m");
legend("Stufe 5", "Kalman (vorwaerts)", "Kalman + RTS", "Start");
title(datei + " | Kalman-Filter mit RTS-Glaettung", "Interpreter", "none");
fprintf("Endabstand Kalman: %.3f m, Kalman + RTS: %.3f m\n", norm(pKF(end,:)), norm(pRTS(end,:)));

%% Als PDF speichern
[~, name] = fileparts(datei);                       % Dateiname des Logs ohne Endung
exportgraphics(fig, fullfile(pfad, name + "_Stufen_Roh.pdf"), "ContentType", "vector");   % fig statt gcf, eigener Dateiname

exportgraphics(figKF, fullfile(pfad, name + "_Kalman.pdf"), "ContentType", "vector");   % Kalman-Figure als PDF

%% Hilfsfunktionen
function [xf, xs] = kalmanRTS(a, still, dt)
    % Kalman-Filter mit ZUPT und Rauch-Tung-Striebel-Glaettung fuer eine Achse
    % Zustand x = [Position; Geschwindigkeit; Bias der Beschleunigung]
    sa = 0.05;      % Unsicherheit der Beschleunigung in m/s^2 (Rauschen + Modellfehler)
    sb = 0.002;     % wie schnell sich der Bias aendern darf in m/s^2 pro Wurzel(s)
    sz = 0.01;      % Genauigkeit der ZUPT-Messung "v = 0" in m/s

    F = [1 dt -0.5*dt^2;                            % Position <- Position + v*dt - 0.5*Bias*dt^2
         0 1  -dt;                                  % Geschwindigkeit <- v - Bias*dt
         0 0   1];                                  % Bias bleibt (nur langsame Aenderung)
    B = [0.5*dt^2; dt; 0];                          % Wirkung der gemessenen Beschleunigung
    Q = sa^2 * [dt^4/4 dt^3/2 0;                    % Prozessrauschen durch die Beschleunigung
                dt^3/2 dt^2   0;
                0      0      0] ...
        + diag([0 0 sb^2*dt]);                      % Prozessrauschen des Bias
    H = [0 1 0];                                    % ZUPT misst die Geschwindigkeit
    R = sz^2;                                       % Messrauschen der ZUPT-Messung

    N = numel(a);                                   % Anzahl Zeitpunkte
    xf = zeros(N, 3); Pf = zeros(3, 3, N);          % gefilterte Zustaende und Kovarianzen
    xp = zeros(N, 3); Pp = zeros(3, 3, N);          % vorhergesagte Zustaende und Kovarianzen
    x = [0; 0; 0];                                  % Start: Position 0, Ruhe, Bias unbekannt
    P = diag([1e-6, 1e-6, 0.05^2]);                 % Startunsicherheit (Bias ca. 0,05 m/s^2)

    % Vorwaerts: Kalman-Filter
    for k = 1:N
        if k > 1
            x = F * x + B * a(k-1);                 % Vorhersage mit der gemessenen Beschleunigung
            P = F * P * F' + Q;                     % Unsicherheit waechst
        end
        xp(k,:) = x'; Pp(:,:,k) = P;                % Vorhersage merken (fuer die Glaettung)
        if still(k)                                 % Stillstand -> ZUPT-Messung v = 0
            K = P * H' / (H * P * H' + R);          % Kalman-Verstaerkung
            x = x + K * (0 - H * x);                % Zustand korrigieren
            P = (eye(3) - K * H) * P;               % Unsicherheit sinkt
        end
        xf(k,:) = x'; Pf(:,:,k) = P;                % gefilterten Zustand merken
    end

    % Rueckwaerts: Rauch-Tung-Striebel-Glaettung
    xs = xf;                                        % am letzten Zeitpunkt gleich dem Filter
    Ps = Pf;
    for k = N-1:-1:1
        C = Pf(:,:,k) * F' / Pp(:,:,k+1);           % Glaettungsverstaerkung
        xs(k,:) = (xf(k,:)' + C * (xs(k+1,:)' - xp(k+1,:)'))';   % Zustand mit spaeterer Information verbessern
        Ps(:,:,k) = Pf(:,:,k) + C * (Ps(:,:,k+1) - Pp(:,:,k+1)) * C';   % Unsicherheit anpassen
    end
end