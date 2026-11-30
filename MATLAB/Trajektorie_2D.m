%% Test: 2D-Trajektorie aus den Rohdaten der 4 BNO086
clear; clc; close all;
offsetAbzug = true;    % Offset aus der Ruhephase am Anfang abziehen (true/false)
zupt        = true;    % ZUPT: Geschwindigkeit im Stillstand auf 0 setzen (true/false)
tRuhe       = 20;      % Dauer der Ruhephase am Anfang in s (fuer den Offset)
N  = 20;               % Fensterlaenge fuer die Stillstandserkennung (20 Werte = 0,2 s)
sa = 0.05;             % Schwelle: Std von |a| unter 0,05 m/s^2 gilt als Stillstand

[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");          % Datei waehlen
txt = strtrim(readlines(fullfile(pfad, datei)));                   % Datei einlesen
txt = txt(count(txt, "|") == 3 & count(txt, " ") == 16);           % nur vollstaendige Datenzeilen
d = str2double(split(replace(txt, "|", " ")));                     % in Zahlen umwandeln
d = d(all(~isnan(d), 2), :);                                       % fehlerhafte Zeilen entfernen
t0 = min(d(:, 2));                                                 % gemeinsamer Startzeitpunkt
farbe = lines(4);                                                  % 4 Farben fuer die 4 Sensoren

figure; hold on; grid on; axis equal;                              % eine Figure fuer alle Trajektorien
for k = 1:4
    S = d(d(:, 1) == k, :);                                        % Zeilen von Sensor k
    t = (S(:, 2) - t0) * 1e-6;                                     % Zeit in s
    a = S(:, 3:5);                                                 % lineare Beschleunigung im Sensorsystem
    q = S(:, 11:14);                                               % Quaternion [w x y z]

    % --- 1. ins Weltsystem drehen ---
    aw = zeros(size(a));                                           % Beschleunigung im Weltsystem
    for n = 1:numel(t)
        w = q(n,1); x = q(n,2); y = q(n,3); z = q(n,4);            % Quaternion-Komponenten
        R = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);            % Rotationsmatrix aus Quaternion
             2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
             2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
        aw(n, :) = (R * a(n, :)')';                                % Sensor -> Welt
    end

    % --- 2. Offset abziehen ---
    if offsetAbzug
        aw = aw - mean(aw(t < tRuhe, :));                          % Mittelwert der Ruhephase abziehen
    end

        AWs{k} = aw;                                                   % NEU: Weltbeschleunigung von Sensor k merken
    Ts{k}  = t;                                                    % NEU: zugehoerige Zeit merken

    % --- Stillstand erkennen ---
    still = movstd(vecnorm(aw, 2, 2), N) < sa;                     % kleine Schwankung von |a| = Stillstand

    % --- 3./4. zweimal integrieren (Trapezregel), mit ZUPT ---
    v = zeros(size(aw)); p = zeros(size(aw));                      % Geschwindigkeit und Position
    for n = 2:numel(t)
        dt = t(n) - t(n-1);                                        % Zeitschritt
        v(n, :) = v(n-1, :) + 0.5 * (aw(n, :) + aw(n-1, :)) * dt;  % Geschwindigkeit
        if zupt && still(n), v(n, :) = 0; end                      % ZUPT: im Stillstand v = 0
        p(n, :) = p(n-1, :) + 0.5 * (v(n, :) + v(n-1, :)) * dt;    % Position
    end

    % --- 5. plotten und Endposition ausgeben ---
    plot(p(:, 1), p(:, 2), "Color", farbe(k, :), "LineWidth", 1.5);   % Trajektorie x-y
    fprintf("S%d: Endposition x = %.3f m, y = %.3f m\n", k, p(end, 1), p(end, 2));
end
plot(0, 0, "k+", "MarkerSize", 12, "LineWidth", 2);                % Startpunkt
xlabel("x in m"); ylabel("y in m");
legend("S1", "S2", "S3", "S4", "Start");
title(datei + " | Offset " + offsetAbzug + ", ZUPT " + zupt, "Interpreter", "none");

%% NEU: Sensorfusion auf Beschleunigungsebene, dann zweimal integrieren
fs = 100;                                                          % NEU: Abtastrate des gemeinsamen Rasters in Hz
tStart = max(cellfun(@(x) x(1),   Ts));                            % NEU: spaetester Start aller Sensoren
tEnde  = min(cellfun(@(x) x(end), Ts));                            % NEU: fruehestes Ende aller Sensoren
tg = (tStart : 1/fs : tEnde)';                                     % NEU: gemeinsames Zeitraster
AWg = zeros(numel(tg), 3, 4);                                      % NEU: [Zeit x Achse x Sensor]
for k = 1:4
    [tk, iu] = unique(Ts{k});                                      % NEU: doppelte Zeitstempel entfernen
    AWg(:, :, k) = interp1(tk, AWs{k}(iu, :), tg, "linear");       % NEU: auf gemeinsames Raster interpolieren
end
af = mean(AWg, 3);                                                 % NEU: fusionierte Beschleunigung = Mittel der 4 Sensoren

stillF = movstd(vecnorm(af, 2, 2), N) < sa;                        % NEU: Stillstand fuer die Fusion
vf = zeros(size(af)); pf = zeros(size(af));                        % NEU: Geschwindigkeit und Position
for n = 2:numel(tg)
    dt = tg(n) - tg(n-1);                                          % NEU: Zeitschritt (konstant 0,01 s)
    vf(n, :) = vf(n-1, :) + 0.5 * (af(n, :) + af(n-1, :)) * dt;    % NEU: Geschwindigkeit
    if zupt && stillF(n), vf(n, :) = 0; end                        % NEU: ZUPT (gleiche Einstellung wie oben)
    pf(n, :) = pf(n-1, :) + 0.5 * (vf(n, :) + vf(n-1, :)) * dt;    % NEU: Position
end

figure; hold on; grid on; axis equal;                              % NEU: eigene Figure
plot(pf(:, 1), pf(:, 2), "k", "LineWidth", 1.8);                   % NEU: fusionierte Trajektorie
plot(0, 0, "r+", "MarkerSize", 12, "LineWidth", 2);                % NEU: Startpunkt
xlabel("x in m"); ylabel("y in m");
legend("Fusion S1-S4", "Start");
title(datei + " | Fusion | Offset " + offsetAbzug + ", ZUPT " + zupt, "Interpreter", "none");
fprintf("Fusion: Endposition x = %.3f m, y = %.3f m\n", pf(end, 1), pf(end, 2));   % NEU