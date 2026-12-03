%% Linealtest: gemessene Strecke einer geraden Bewegung (Soll 0,50 m)
clear; clc; close all;
fs = 100;           % Abtastrate des gemeinsamen Zeitrasters in Hz
soll = 0.50;        % abgesteckte Strecke in m
schwelle = 0.1;     % ab dieser Beschleunigung in m/s^2 gilt es als Bewegung
rand = 0.3;         % Sicherheitsabstand vor und nach der Bewegung in s

%% Log einlesen
[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");   % Datei auswaehlen
if isequal(datei, 0), return; end                           % abbrechen, wenn nichts gewaehlt
txt = strtrim(readlines(fullfile(pfad, datei)));            % alle Zeilen einlesen
txt = txt(count(txt, "|") == 3 & count(txt, " ") >= 16);    % nur BNO-Datenzeilen
d = str2double(split(replace(txt, "|", " ")));              % Zeilen in Zahlen zerlegen
d = d(:, 1:14);                                             % Statusspalten weglassen
d = d(all(~isnan(d), 2), :);                                % fehlerhafte Zeilen entfernen
t0 = min(d(:, 2));                                          % gemeinsamer Zeitnullpunkt

%% Jeden Sensor ins Weltsystem drehen (2D, nur Gierwinkel)
for k = 1:4
    S = d(d(:,1) == k, :);                                  % alle Zeilen dieses Sensors
    [t, iu] = unique((S(:,2) - t0) * 1e-6);                 % Zeit in s, doppelte Zeitstempel entfernen
    S = S(iu, :);                                           % passende Zeilen behalten
    aWelt = zeros(numel(t), 2);                             % Platz fuer a_x, a_y im Weltsystem
    for n = 1:numel(t)
        w = S(n,11); x = S(n,12); y = S(n,13); z = S(n,14);     % Quaternion
        psi = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));          % Gierwinkel in rad
        R = [cos(psi), -sin(psi); sin(psi), cos(psi)];          % 2D-Rotationsmatrix
        aWelt(n,:) = (R * [S(n,3); S(n,4)])';                   % Sensor -> Welt
    end
    zeit{k} = t; beschl{k} = aWelt;                         % merken
end

%% Fusion
tStart = max([zeit{1}(1),   zeit{2}(1),   zeit{3}(1),   zeit{4}(1)]);     % alle Sensoren haben Daten ab hier
tEnde  = min([zeit{1}(end), zeit{2}(end), zeit{3}(end), zeit{4}(end)]);   % ... bis hier
tg = (tStart : 1/fs : tEnde)';                              % gemeinsames Zeitraster
a = zeros(numel(tg), 2);                                    % Platz fuer den Mittelwert
for k = 1:4
    a = a + interp1(zeit{k}, beschl{k}, tg) / 4;            % Mittelwert der 4 Sensoren
end
tg = tg - tg(1);                                            % Zeit ab 0

%% Bewegung automatisch finden
Offset = mean(a(tg < 2, :));                                % Offset aus den ersten 2 s (Ruhe)
aK = a - Offset;                                            % Beschleunigung ohne Offset
aBet = sqrt(aK(:,1).^2 + aK(:,2).^2);                       % Betrag der Beschleunigung
iBew = find(aBet > schwelle);                               % alle Zeitpunkte mit deutlichem Ausschlag
t1 = tg(iBew(1))   - rand;                                  % Beginn der Bewegung (mit Sicherheitsabstand)
t2 = tg(iBew(end)) + rand;                                  % Ende der Bewegung (mit Sicherheitsabstand)
fprintf("Bewegung erkannt von %.2f s bis %.2f s\n", t1, t2);    % zur Kontrolle

%% Integration: ZUPT nur ausserhalb der Bewegung, dann Nachkorrektur
dt = 1 / fs;                                                % Zeitschritt
still = tg < t1 | tg > t2;                                  % vor t1 und nach t2 steht der Sensor still
v = zeros(numel(tg), 2);                                    % Platz fuer die Geschwindigkeit
for n = 2:numel(tg)
    v(n,:) = v(n-1,:) + 0.5 * (aK(n,:) + aK(n-1,:)) * dt;   % Trapezregel
    if still(n), v(n,:) = 0; end                            % ZUPT
end
iB = find(~still);                                          % Indizes der Bewegungsphase
rest = v(iB(end),:) + 0.5 * (aK(iB(end)+1,:) + aK(iB(end),:)) * dt;   % Restgeschwindigkeit am Ende
rampe = (1:numel(iB))' / (numel(iB) + 1);                   % linear von ~0 auf ~1
v(iB,:) = v(iB,:) - rampe * rest;                           % Nachkorrektur (wie Stufe 5)
p = cumtrapz(tg, v);                                        % Position
L = norm(p(end,:));                                         % gemessene Strecke

%% Plot
figure("Name", datei);
subplot(2,1,1); hold on; grid on;                           % oben: Beschleunigung
plot(tg, aK(:,1), "r"); plot(tg, aK(:,2), "b");             % a_x, a_y
xline(t1, "k--"); xline(t2, "k--");                         % erkanntes Bewegungsfenster
xlabel("t in s"); ylabel("a in m/s^2"); legend("a_x", "a_y");
title("Beschleunigung (gestrichelt: erkannte Bewegung)");
subplot(2,1,2); hold on; grid on; axis equal;               % unten: Trajektorie
plot(p(:,1), p(:,2), "b"); plot(0, 0, "k+"); plot(p(end,1), p(end,2), "ro");
xlabel("x in m"); ylabel("y in m");
title(sprintf("gemessen %.3f m, Soll %.3f m (Faktor %.2f)", L, soll, L / soll));
sgtitle(datei, "Interpreter", "none");
fprintf("Linealtest: %.3f m gemessen, Soll %.3f m -> Faktor %.2f\n", L, soll, L / soll);