%% Linealtests: Vergleich Linear Acceleration / Accelerometer / Accelerometer + Gyro-Lage
% Mehrere Logs auswaehlen (x_... und y_...), fuer jedes Log werden drei Varianten
% mit Fusion, ZUPT und Nachkorrektur (Stufe 5) gerechnet.
clear; clc; close all;
fs = 50;            % Abtastrate des gemeinsamen Zeitrasters in Hz
tRuhe = 3;          % Laenge der Ruhephase am Anfang in s
N = 15;             % Fenster der Stillstandserkennung (15 Werte = 0,3 s)
schwelle = 0.03;    % Schwelle fuer die Schwankung der Beschleunigung in m/s^2
soll = 0.50;        % geschobene Strecke in m

%% Logs auswaehlen (mehrere mit Strg + Klick)
[dateien, pfad] = uigetfile("*.log", "Messungen auswaehlen", "MultiSelect", "on");   % mehrere Dateien
if isequal(dateien, 0), return; end                          % abbrechen, wenn nichts gewaehlt
dateien = string(dateien);                                   % auch bei nur einer Datei als String-Array

%% Jedes Log auswerten
L = zeros(numel(dateien), 3);                                % gemessene Strecke je Log und Variante
vRest = zeros(numel(dateien), 3);                            % Restgeschwindigkeit vor ZUPT je Log und Variante
for i = 1:numel(dateien)                                     % jedes Log einzeln
    [L(i,:), vRest(i,:)] = auswerten(fullfile(pfad, dateien(i)), fs, tRuhe, N, schwelle);   % drei Varianten rechnen
    fprintf("%-20s  L: %.3f  %.3f  %.3f m   vRest: %.3f  %.3f  %.3f m/s\n", ...
            dateien(i), L(i,:), vRest(i,:));                 % Ergebnis ins Command Window
end

%% Nach Richtung aufteilen (Dateiname beginnt mit x oder y)
istX = startsWith(dateien, "x");                             % Logs in x-Richtung
istY = startsWith(dateien, "y");                             % Logs in y-Richtung

%% Balkendiagramme
namen = ["Linear Acceleration", "Accelerometer - g aus Ruhe", "Accelerometer + Gyro-Lage"];   % Legende
zeichnen(dateien(istX), L(istX,:), vRest(istX,:), soll, namen, "Bewegung in x-Richtung");     % Figure fuer x
zeichnen(dateien(istY), L(istY,:), vRest(istY,:), soll, namen, "Bewegung in y-Richtung");     % Figure fuer y

%% Mittelwert und Standardabweichung je Variante
for r = ["x", "y"]                                           % beide Richtungen
    sel = startsWith(dateien, r);                            % Logs dieser Richtung
    fprintf("\n%s-Richtung (%d Messungen):\n", r, sum(sel));
    for k = 1:3                                              % jede Variante
        fprintf("  %-28s L = %.3f +- %.3f m (Fehler %+.1f %%),  vRest = %.3f m/s\n", namen(k), ...
                mean(L(sel,k)), std(L(sel,k)), 100 * (mean(L(sel,k)) / soll - 1), mean(vRest(sel,k)));
    end
end

%% Hilfsfunktionen
function [L, vRest] = auswerten(datei, fs, tRuhe, N, schwelle)
    % ein Log einlesen und die drei Varianten mit Stufe 5 rechnen
    txt = strtrim(readlines(datei));                         % alle Zeilen einlesen
    txt = txt(count(txt, "|") == 3 & count(txt, " ") >= 25); % nur BNO-Zeilen mit 23 Werten
    d = str2double(split(replace(txt, "|", " ")));           % Zeilen in Zahlen zerlegen
    d = d(:, 1:23);                                          % alle 23 Spalten
    d = d(all(~isnan(d), 2), :);                             % fehlerhafte Zeilen entfernen
    t0 = min(d(:, 2));                                       % gemeinsamer Zeitnullpunkt

    for k = 1:4                                              % Sensor 1 bis 4
        S = d(d(:, 1) == k, :);                              % alle Zeilen dieses Sensors
        [t, iu] = unique((S(:, 2) - t0) * 1e-6);             % Zeit in s, doppelte Zeitstempel entfernen
        S = S(iu, :);                                        % passende Zeilen behalten
        ruhe = t < tRuhe;                                    % Zeitpunkte der Anfangsruhe

        gRuhe = mean(S(ruhe, 18:19));                        % Schwerkraftanteil in x', y' aus der Ruhe
        gBetrag = norm(mean(S(ruhe, 18:20)));                % Betrag der gemessenen Schwerkraft in Ruhe
        w = S(:,11); x = S(:,12); y = S(:,13); z = S(:,14);  % Quaternion (alle Zeitpunkte)
        psi = atan2(2*(w.*z + x.*y), 1 - 2*(y.^2 + z.^2));   % Gierwinkel in rad
        psi0 = mean(psi(ruhe));                              % Gierwinkel in der Anfangsruhe (wird abgezogen)
        R = Rz(-psi0) * quatZuR(S(1, 11:14));                % eigene Lage: Start mit der Lage in Ruhe, Gier auf 0

        W1 = zeros(numel(t), 2); W2 = W1; W3 = W1;           % Platz fuer die Weltbeschleunigungen
        for n = 1:numel(t)                                   % jeden Messwert einzeln
            p = psi(n) - psi0;                               % Gierwinkel relativ zum Start
            R2 = [cos(p), -sin(p); sin(p), cos(p)];          % 2D-Rotationsmatrix
            W1(n,:) = (R2 * S(n, 3:4)')';                    % V1: Linear Acceleration
            W2(n,:) = (R2 * (S(n, 18:19) - gRuhe)')';        % V2: Accelerometer minus g aus Ruhe
            aWelt = R * S(n, 18:20)' - [0; 0; gBetrag];      % V3: mit eigener Lage drehen, Schwerkraft abziehen
            W3(n,:) = aWelt(1:2)';                           % nur x und y
            if n < numel(t)                                  % eigene Lage fuer den naechsten Zeitpunkt
                R = R * drehung(S(n, 7:9)' * (t(n+1) - t(n)));   % mit dem Gyroskop weiterdrehen
            end
        end
        zeit{k} = t; A1{k} = W1; A2{k} = W2; A3{k} = W3;     % merken
    end

    % Fusion auf gemeinsamem Zeitraster
    tStart = max([zeit{1}(1),   zeit{2}(1),   zeit{3}(1),   zeit{4}(1)]);     % alle Sensoren haben Daten ab hier
    tEnde  = min([zeit{1}(end), zeit{2}(end), zeit{3}(end), zeit{4}(end)]);   % ... bis hier
    tg = (tStart : 1/fs : tEnde)';                           % gemeinsames Zeitraster
    a = {zeros(numel(tg), 2), zeros(numel(tg), 2), zeros(numel(tg), 2)};      % Platz fuer die drei Varianten
    for k = 1:4
        a{1} = a{1} + interp1(zeit{k}, A1{k}, tg) / 4;       % V1 gemittelt
        a{2} = a{2} + interp1(zeit{k}, A2{k}, tg) / 4;       % V2 gemittelt
        a{3} = a{3} + interp1(zeit{k}, A3{k}, tg) / 4;       % V3 gemittelt
    end
    tg = tg - tg(1);                                         % Zeit ab 0
    for j = 1:3
        a{j} = a{j} - mean(a{j}(tg < tRuhe, :));             % Rest-Offset aus der Ruhe abziehen
    end

    % Stillstandserkennung (aus V3, fuer alle Varianten gleich)
    aBetrag = sqrt(a{3}(:,1).^2 + a{3}(:,2).^2);             % Betrag der Beschleunigung
    still = movstd(aBetrag, N) < schwelle;                   % Stillstand, wenn die Schwankung klein ist

    % laengste Bewegungsphase = das Schieben
    db = diff([0; ~still; 0]);                               % +1 = Bewegung beginnt, -1 = Bewegung endet
    sB = find(db == 1); eB = find(db == -1) - 1;             % Beginn und Ende jeder Bewegungsphase
    [~, j] = max(eB - sB);                                   % laengste Phase waehlen
    s = sB(j); e = eB(j);                                    % ihr Beginn und Ende

    % Stufe 5: integrieren, Restgeschwindigkeit linear abziehen, Position
    dt = 1 / fs;                                             % Zeitschritt
    L = zeros(1, 3); vRest = zeros(1, 3);                    % Ergebnisse
    for k = 1:3                                              % jede Variante
        v = zeros(numel(tg), 2);                             % Geschwindigkeit (ausserhalb der Bewegung 0 = ZUPT)
        for n = max(s, 2) : e                                % nur waehrend der Bewegung integrieren
            v(n,:) = v(n-1,:) + 0.5 * (a{k}(n,:) + a{k}(n-1,:)) * dt;   % Trapezregel
        end
        vRest(k) = norm(v(e,:));                             % Restgeschwindigkeit am Ende (vor ZUPT)
        rampe = ((s:e)' - s + 1) / (e - s + 2);              % linear von ~0 auf ~1
        v(s:e,:) = v(s:e,:) - rampe * v(e,:);                % Nachkorrektur: Fehler linear verteilt abziehen
        p = cumtrapz(tg, v);                                 % Position
        L(k) = norm(p(end,:));                               % gemessene Strecke
    end
end

function zeichnen(namenLogs, L, vRest, soll, namen, titel)
    % Balkendiagramme fuer eine Richtung
    if size(L, 1) < 2, return; end                           % fuer gruppierte Balken mindestens 2 Messungen noetig
    figure("Name", titel, "Position", [100 100 1200 450]);
    beschriftung = erase(namenLogs, ".log");                 % Dateinamen ohne Endung

    subplot(1,2,1); hold on; grid on;                        % links: Strecke
    b = bar(L);                                              % gruppierte Balken, eine Gruppe je Messung
    b(1).FaceColor = [0 0.45 0.74]; b(2).FaceColor = [0.85 0.33 0.1]; b(3).FaceColor = [0.2 0.2 0.2];   % Farben
    yline(soll, "k--", "Soll 0,50 m");                       % Sollstrecke
    xticks(1:numel(beschriftung)); xticklabels(beschriftung); xtickangle(45);   % Messungen beschriften
    ylabel("gemessene Strecke in m"); ylim([0.4 0.65]);
    title("Strecke nach ZUPT und Nachkorrektur"); legend(namen, "Location", "northwest");

    subplot(1,2,2); hold on; grid on;                        % rechts: Restgeschwindigkeit
    b = bar(vRest);                                          % gruppierte Balken
    b(1).FaceColor = [0 0.45 0.74]; b(2).FaceColor = [0.85 0.33 0.1]; b(3).FaceColor = [0.2 0.2 0.2];
    xticks(1:numel(beschriftung)); xticklabels(beschriftung); xtickangle(45);
    ylabel("Restgeschwindigkeit in m/s");
    title("Restgeschwindigkeit vor dem ZUPT");

    sgtitle(titel);                                          % Richtung als Gesamttitel
end

function M = Rz(psi)
    % Drehung um die z-Achse
    M = [cos(psi), -sin(psi), 0; sin(psi), cos(psi), 0; 0, 0, 1];
end

function D = drehung(w)
    % Rotationsmatrix fuer einen kleinen Drehvektor w (Rodrigues-Formel)
    winkel = norm(w);                                        % Drehwinkel in rad
    if winkel < 1e-12, D = eye(3); return; end               % keine Drehung
    k = w / winkel;                                          % Drehachse
    K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];          % Kreuzprodukt-Matrix
    D = eye(3) + sin(winkel) * K + (1 - cos(winkel)) * K * K;
end

function R = quatZuR(q)
    % Rotationsmatrix aus Quaternion [w x y z] (Sensor -> Welt)
    w = q(1); x = q(2); y = q(3); z = q(4);
    R = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);
         2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
         2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
end