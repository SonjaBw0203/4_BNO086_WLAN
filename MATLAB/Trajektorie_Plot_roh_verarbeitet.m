%% Trajektorie der fusionierten Sensoren: Stufen 0 bis 5 im Vergleich
clear; clc; close all;
fs       = 100;    % Abtastrate des gemeinsamen Rasters in Hz
tOff0    = 5;      % Start-Offset aus den ersten 5 s
fc       = 5;      % Tiefpass fuer die Stillstandserkennung in Hz
N        = 15;     % NEU: Fenster der Stillstandserkennung (0,15 s statt 0,3 s)
sa       = 0.03;   % Schwelle: Std von |a| < 0,03 m/s^2 = Stillstand
tMinZupt = 0.15;   % NEU: Mindestdauer eines Stillstands fuer ZUPT in s (statt 0,3 s)
tMinOff  = 1.0;    % Mindestdauer einer Ruhephase fuer die Offset-Nachfuehrung in s
tRand    = 0.2;    % je 0,2 s am Anfang/Ende der Ruhephase nicht mitteln

% --- Einlesen (alte und neue Logs) ---
[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");
if isequal(datei, 0), return; end
txt = strtrim(readlines(fullfile(pfad, datei)));
txt = txt(count(txt, "|") == 3);
d = zeros(0, 14);
for nLeer = [16 19]
    tz = txt(count(txt, " ") == nLeer);
    if isempty(tz), continue; end
    dz = str2double(split(replace(tz, "|", " ")));
    if numel(tz) == 1, dz = dz'; end
    d = [d; dz(:, 1:14)];
end
d = d(all(~isnan(d), 2), :);
t0 = min(d(:, 2));                                                 % gemeinsamer Nullpunkt

% --- jeden Sensor ins Weltsystem drehen ---
for k = 1:4
    S = d(d(:, 1) == k, :);
    [t, iu] = unique((S(:, 2) - t0) * 1e-6); S = S(iu, :);         % Zeit in s
    aw = zeros(numel(t), 3);
    for n = 1:numel(t)
        aw(n, :) = (quatZuR(S(n, 11:14)) * S(n, 3:5)')';           % Sensor -> Welt
    end
    T{k} = t; AW{k} = aw;                                          % merken
end

% --- Fusion: gemeinsames Raster, Mittelwert der 4 Sensoren ---
tA = max(cellfun(@(x) x(1), T)); tE = min(cellfun(@(x) x(end), T));   % Bereich mit Daten aller Sensoren
tg = (tA : 1/fs : tE)';                                            % gemeinsames Zeitraster
A = zeros(numel(tg), 3, 4);
for k = 1:4
    A(:, :, k) = interp1(T{k}, AW{k}, tg, "linear");               % auf Raster interpolieren
end
a  = mean(A, 3);                                                   % fusionierte Weltbeschleunigung
tg = tg - tg(1);                                                   % Zeit ab 0

% --- Offsets und Stillstandserkennung ---
off0  = mean(a(tg < tOff0, :));                                    % Start-Offset (erste 5 s)
af    = tiefpass(a - off0, fc, fs);                                % gefiltert fuer die Erkennung
still = movstd(vecnorm(af, 2, 2), N) < sa;                         % Stillstand
still = mindestDauer(still, round(tMinZupt * fs));                 % zu kurze Stillstaende verwerfen
off   = offsetVerlauf(a, off0, still, round(tMinOff * fs), round(tRand * fs));   % nachgefuehrter Offset

% --- die Stufen berechnen ---
P{1} = integ(a,         still, fs, false);   % 0: roh
P{2} = integ(a - off0,  still, fs, false);   % 1: Start-Offset
P{3} = integ(a - off,   still, fs, false);   % 2: Offset nachgefuehrt
P{4} = integ(a - off0,  still, fs, true);    % 3: ZUPT + Start-Offset
P{5} = integ(a - off,   still, fs, true);    % 4: ZUPT + Offset nachgefuehrt
P{6} = nachkorrektur(a - off, still, fs);    % 5: ZUPT + Offset nachgef. + nachtraegliche Korrektur
namen = ["0: roh", "1: Start-Offset (5 s)", "2: Offset nachgefuehrt", ...
         "3: ZUPT + Start-Offset", "4: ZUPT + Offset nachgef.", "5: ZUPT + Offset + Nachkorrektur"];

% --- Plots: je Stufe ein Teilbild ---
fig = figure("Position", [50 50 1400 800]);
tl = tiledlayout(fig, 2, 3, "TileSpacing", "compact");
for i = 1:6
    nexttile(tl); hold on; grid on; axis equal;
    plot(P{i}(:, 1), P{i}(:, 2), "b", "LineWidth", 1.2);           % Trajektorie x-y
    plot(0, 0, "k+", "MarkerSize", 10, "LineWidth", 2);            % Start
    plot(P{i}(end, 1), P{i}(end, 2), "ro", "LineWidth", 1.5);      % Ende
    dEnde = norm(P{i}(end, 1:2));                                  % Abstand Ende - Start
    title(sprintf("%s | Ende: %.2f m", namen(i), dEnde));
    xlabel("x in m"); ylabel("y in m");
    fprintf("%-36s Endabstand %8.3f m\n", namen(i), dEnde);
end
title(tl, datei + " | Fusion S1-S4", "Interpreter", "none");

% --- NEU: Diagnose - Geschwindigkeit (Stufe 3) und Stillstandserkennung ueber der Zeit ---
dt = 1 / fs; v3 = zeros(size(a)); a3 = a - off0;                   % Stufe 3: ZUPT + Start-Offset
for n = 2:size(a3, 1)
    v3(n, :) = v3(n-1, :) + 0.5 * (a3(n, :) + a3(n-1, :)) * dt;    % Geschwindigkeit
    if still(n), v3(n, :) = 0; end                                 % ZUPT
end
fig3 = figure("Position", [100 100 1400 600]);
tl3 = tiledlayout(fig3, 2, 1, "TileSpacing", "compact");
nexttile(tl3); hold on; grid on;
area(tg, still * max(abs(v3), [], "all"), "FaceColor", [0.6 0.9 0.6], "FaceAlpha", 0.4, "EdgeColor", "none");
plot(tg, v3(:, 1), "r"); plot(tg, v3(:, 2), "b");                  % v_x, v_y
ylabel("v in m/s"); legend("Stillstand", "v_x", "v_y");
title("Geschwindigkeit mit ZUPT (Stufe 3)");
nexttile(tl3); hold on; grid on;
area(tg, still * max(vecnorm(af, 2, 2)), "FaceColor", [0.6 0.9 0.6], "FaceAlpha", 0.4, "EdgeColor", "none");
plot(tg, vecnorm(af, 2, 2), "k");                                  % |a| gefiltert
xlabel("t in s"); ylabel("|a| in m/s^2"); legend("Stillstand", "|a| gefiltert");
fprintf("Anzahl erkannter Stillstaende: %d\n", sum(diff([0; still(:)]) == 1));   % NEU: zum Vergleich

% --- PDF speichern ---
[~, name] = fileparts(datei);                                                    % Dateiname ohne Endung
exportgraphics(fig,  fullfile(pfad, name + "_Stufen.pdf"),   "ContentType", "vector");   % 6 Stufen
exportgraphics(fig3, fullfile(pfad, name + "_Diagnose.pdf"), "ContentType", "vector");   % NEU: Diagnose

%% NEU: Laenge jedes Schwenks (Abstand zwischen zwei Stillstaenden), Soll = 1,00 m
pS = P{6};                                                         % Stufe 5 (ZUPT + Offset + Nachkorrektur)
ds = diff([0; still(:); 0]); anf = find(ds == 1); ende = find(ds == -1) - 1;   % Stillstandsphasen
pStill = zeros(numel(anf), 2);
for i = 1:numel(anf)
    pStill(i, :) = mean(pS(anf(i):ende(i), 1:2), 1);               % Position waehrend des Stillstands
end
L = vecnorm(diff(pStill), 2, 2);                                   % Abstand zwischen aufeinanderfolgenden Stillstaenden
L = L(2:end-1);                                                    % erste/letzte Strecke (Ruhe am Anfang/Ende) weglassen
fprintf("Schwenklaengen in m: %s\n", sprintf("%.2f ", L));
fprintf("Mittelwert %.3f m, Std %.3f m -> Faktor gemessen/Soll = %.2f\n", mean(L), std(L), mean(L) / 1.00);

figure; hold on; grid on;
bar(L); yline(1.00, "r--", "Soll 1,00 m", "LineWidth", 1.5);       % jede Schwenklaenge gegen Soll
xlabel("Schwenk Nr."); ylabel("Laenge in m"); title("Gemessene Schwenklaenge");

%% NEU: Trajektorie mit markanten Punkten (Stufe 5)
p5 = P{6};                                                         % Position Stufe 5
v5 = [zeros(1, 3); diff(p5)] * fs;                                 % Geschwindigkeit aus der Position
aG = tiefpass(a - off, fc, fs);                                    % Beschleunigung (gefiltert) zur Anzeige
bew = ~still(:); db = diff([0; bew; 0]);
sB = find(db == 1); eB = find(db == -1) - 1;                       % Beginn und Ende jeder Bewegungsphase

fig4 = figure("Position", [100 100 900 800]); hold on; grid on; axis equal;
plot(p5(:, 1), p5(:, 2), "Color", [0.6 0.6 0.6], "LineWidth", 1);  % Trajektorie grau
fprintf("\nNr  Dauer   v_max    a_max    v_Rest vor ZUPT (Stufe 3)\n");
for i = 1:numel(sB)
    s = sB(i); e = eB(i);
    if e - s < fs/2 || e >= size(p5, 1), continue; end              % zu kurze bzw. letzte Phase ueberspringen
    [vmax, iv] = max(vecnorm(v5(s:e, 1:2), 2, 2)); iv = iv + s - 1;    % groesste Geschwindigkeit
    [amax, ia] = max(vecnorm(aG(s:e, 1:2), 2, 2)); ia = ia + s - 1;    % groesste Beschleunigung
    vRest = norm(v3(e, 1:2));                                      % Restgeschwindigkeit beim Stopp (Stufe 3)

    plot(p5(iv, 1), p5(iv, 2), "go", "MarkerFaceColor", "g");      % Punkt groesster Geschwindigkeit
    quiver(p5(iv, 1), p5(iv, 2), v5(iv, 1) * 0.3, v5(iv, 2) * 0.3, 0, "g", "LineWidth", 1.5);   % Richtung (Pfeil)
    text(p5(iv, 1), p5(iv, 2), sprintf("  %.2f m/s", vmax), "Color", [0 0.5 0], "FontSize", 8);
    plot(p5(ia, 1), p5(ia, 2), "r^", "MarkerFaceColor", "r");      % Punkt groesster Beschleunigung
    text(p5(ia, 1), p5(ia, 2), sprintf("  %.1f m/s^2", amax), "Color", "r", "FontSize", 8);
    plot(p5(e+1, 1), p5(e+1, 2), "ks", "MarkerFaceColor", "y");    % Stillstand (Umkehrpunkt)

    fprintf("%2d  %5.2f s  %5.2f m/s  %5.2f m/s^2  %5.2f m/s\n", i, (e - s) / fs, vmax, amax, vRest);
end
plot(0, 0, "k+", "MarkerSize", 12, "LineWidth", 2);                % Start
xlabel("x in m"); ylabel("y in m");
title("Stufe 5 mit markanten Punkten: gruen v_{max}, rot a_{max}, gelb Stillstand");
exportgraphics(fig4, fullfile(pfad, name + "_MarkantePunkte.pdf"), "ContentType", "vector");

%% NEU: v und a an den Stellen, an denen y wieder 0 wird
y  = p5(:, 2);                                          % NEU: y-Koordinate der Trajektorie (Stufe 5)
iK = find(y(1:end-1) .* y(2:end) <= 0);                 % NEU: alle Stellen, an denen y das Vorzeichen wechselt
iK = iK(~still(iK));                                    % NEU: Kreuzungen waehrend eines Stillstands weglassen
iK = iK([true; diff(iK) > fs/2]);                       % NEU: Mehrfachtreffer kurz hintereinander nur einmal zaehlen
iK = iK(iK > fs/2);                                     % NEU: den Startpunkt selbst nicht mitzaehlen

fig5 = figure("Position", [100 100 900 800]); hold on; grid on; axis equal;   % NEU: neue Figure
plot(p5(:, 1), p5(:, 2), "Color", [0.6 0.6 0.6], "LineWidth", 1);             % NEU: Trajektorie grau
yline(0, "k:");                                         % NEU: Startlinie y = 0
plot(0, 0, "k+", "MarkerSize", 12, "LineWidth", 2);     % NEU: Start
fprintf("\nNr  x bei y=0   v dort     a dort\n");        % NEU: Tabellenkopf
for j = 1:numel(iK)                                     % NEU: jede Kreuzung
    i  = iK(j);                                         % NEU: Index der Kreuzung
    vK = norm(v5(i, 1:2));                              % NEU: Geschwindigkeit dort (sollte 0 sein)
    aK = norm(aG(i, 1:2));                              % NEU: Beschleunigung dort
    plot(p5(i, 1), p5(i, 2), "md", "MarkerFaceColor", "m");   % NEU: Punkt markieren
        text(p5(i, 1), p5(i, 2), sprintf("  %.2f m/s | %.1f m/s^2", vK, aK), "Color", "m", "FontSize", 8);  % NEU: Werte anschreiben
    fprintf("%2d  %6.2f m    %5.2f m/s  %5.2f m/s^2\n", j, p5(i, 1), vK, aK);   % NEU: Tabellenzeile
end
xlabel("x in m"); ylabel("y in m");                     % NEU: Achsen
title("v und a beim Wiedererreichen von y = 0 (Soll: v = 0)");   % NEU: Titel
exportgraphics(fig5, fullfile(pfad, name + "_yNull.pdf"), "ContentType", "vector");  % NEU: PDF speichern

%% Hilfsfunktionen
function p = integ(a, still, fs, mitZupt)
    % zweimal integrieren (Trapezregel), optional mit ZUPT
    dt = 1 / fs; v = zeros(size(a));
    for n = 2:size(a, 1)
        v(n, :) = v(n-1, :) + 0.5 * (a(n, :) + a(n-1, :)) * dt;    % Geschwindigkeit
        if mitZupt && still(n), v(n, :) = 0; end                   % ZUPT
    end
    p = cumtrapz(v) * dt;                                          % Position
end

function off = offsetVerlauf(a, off0, still, nMin, nRand)
    % Offset ueber der Zeit: Start-Offset, danach nach jeder langen Ruhephase neu geschaetzt
    off = repmat(off0, size(a, 1), 1);
    ds = diff([0; still(:); 0]); anf = find(ds == 1); ende = find(ds == -1) - 1;   % Ruhephasen
    for i = 1:numel(anf)
        if ende(i) - anf(i) + 1 >= nMin                            % nur lange Ruhephasen
            neu = mean(a(anf(i)+nRand : ende(i)-nRand, :));        % Mittelwert ohne Randbereiche
            off(ende(i)+1:end, :) = repmat(neu, size(a, 1) - ende(i), 1);   % gilt ab Ende der Ruhephase
        end
    end
end

function p = nachkorrektur(a, still, fs)
    % ZUPT + nachtraegliche lineare Korrektur der Geschwindigkeit zwischen zwei Stillstaenden (nur offline)
    dt = 1 / fs; v = zeros(size(a));
    for n = 2:size(a, 1)
        v(n, :) = v(n-1, :) + 0.5 * (a(n, :) + a(n-1, :)) * dt;
        if still(n), v(n, :) = 0; end
    end
    bew = ~still(:);                                               % Bewegungsphasen
    db = diff([0; bew; 0]); s = find(db == 1); e = find(db == -1) - 1;
    for i = 1:numel(s)
        if e(i) < size(a, 1)                                       % nur wenn danach ein Stillstand folgt
            rest = v(e(i), :) + 0.5 * (a(e(i)+1, :) + a(e(i), :)) * dt;    % Restgeschwindigkeit beim Stopp
            rampe = ((s(i):e(i))' - s(i) + 1) / (e(i) - s(i) + 2);         % linear von 0 auf 1
            v(s(i):e(i), :) = v(s(i):e(i), :) - rampe * rest;              % Fehler linear abziehen
        end
    end
    p = cumtrapz(v) * dt;
end

function s = mindestDauer(s, nMin)
    % Stillstandsphasen kuerzer als nMin Werte verwerfen
    d = diff([0; s(:); 0]); anf = find(d == 1); ende = find(d == -1) - 1;
    for i = 1:numel(anf)
        if ende(i) - anf(i) + 1 < nMin, s(anf(i):ende(i)) = false; end
    end
end

function y = tiefpass(x, fc, fs)
    % Butterworth-Tiefpass 2. Ordnung, vorwaerts und rueckwaerts
    K = tan(pi * fc / fs); n = 1 / (1 + sqrt(2)*K + K^2);
    b = [K^2, 2*K^2, K^2] * n; a = [1, 2*(K^2 - 1)*n, (1 - sqrt(2)*K + K^2)*n];
    r = 2 * fs; xp = [repmat(x(1, :), r, 1); x; repmat(x(end, :), r, 1)];
    y = filter(b, a, xp); y = flipud(filter(b, a, flipud(y))); y = y(r+1 : end-r, :);
end

function R = quatZuR(q)
    % Rotationsmatrix aus Quaternion [w x y z] (Sensor -> Welt)
    w = q(1); x = q(2); y = q(3); z = q(4);
    R = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);
         2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
         2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
end