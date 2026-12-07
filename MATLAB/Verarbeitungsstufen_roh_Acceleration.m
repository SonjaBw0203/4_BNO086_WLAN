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



%% Als PDF speichern
% [~, name] = fileparts(datei);                       % Dateiname des Logs ohne Endung
% exportgraphics(gcf, fullfile(pfad, name + "_Stufen.pdf"), "ContentType", "vector");   % aktuelle Figure als PDF
