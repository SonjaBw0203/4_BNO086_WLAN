% %% Rohdaten zweier Messungen plotten (Beschleunigung und Drehrate)
% clear; clc; close all;
% 
% [name, pfad] = uigetfile("*.log", "Zwei Messungen auswaehlen", "MultiSelect", "on");   % Log-Dateien auswaehlen (Strg gedrueckt halten)
% name = string(name);                                % als String-Array, auch bei nur einer Datei
% fs = 100;                                           % gemeinsames Raster: 100 Hz
% N = numel(name);                                    % Anzahl Messungen
% 
% figure("Name", "Rohdaten");                         % ein Fenster fuer alle Messungen
% for d = 1:N                                         % jede Messung einzeln
%     % Einlesen
%     zeilen = readlines(fullfile(pfad, name(d)));    % alle Zeilen der Datei
%     zeilen = zeilen(count(zeilen, "|") == 4);       % nur BNO-Zeilen behalten (GPS faellt raus)
%     S = zeros(numel(zeilen), 18);                   % Speicher fuer die Zahlen
%     ok = false(numel(zeilen), 1);                   % merkt, welche Zeilen vollstaendig sind
%     for z = 1:numel(zeilen)
%         w = sscanf(char(strrep(zeilen(z), "|", " ")), "%f");   % Zeile in Zahlen umwandeln
%         if numel(w) == 18, S(z,:) = w'; ok(z) = true; end      % nur vollstaendige Zeilen uebernehmen
%     end
%     S = S(ok,:);                                    % fehlerhafte Zeilen entfernen
%     % Spalten: 1 Sensor | 2 tG 3-5 Gyro | 6 tQ 7-10 Quaternion | 11 tR 12-14 Accelerometer | 15 tGrav 16-18 Gravity
% 
%     % je Sensor Zeit, Acc und Gyro herausholen
%     T = cell(1,4);  A = cell(1,4);  G = cell(1,4);  % Zeit, Acc, Gyro je Sensor
%     t0 = 0;  t1 = inf;                              % gemeinsamer Zeitbereich aller Sensoren
%     for k = 1:4
%         Sk = S(S(:,1) == k, :);                     % Zeilen von Sensor k
%         tr = Sk(:,11);                              % Zeitstempel in Mikrosekunden
%         tr = tr + cumsum([0; diff(tr) < -2^31]) * 2^32;   % micros()-Ueberlauf korrigieren
%         [T{k}, iu] = unique(tr * 1e-6);             % Zeit in s, doppelte Zeitstempel entfernen
%         A{k} = Sk(iu, 12:14);                       % Accelerometer von Sensor k
%         G{k} = Sk(iu, 3:5);                         % Drehrate von Sensor k
%         t0 = max(t0, T{k}(1));                      % spaetester Start aller Sensoren
%         t1 = min(t1, T{k}(end));                    % fruehestes Ende aller Sensoren
%     end
% 
%     % Fusion: alle Sensoren aufs Raster legen und mitteln
%     t = (t0 : 1/fs : t1)';                          % 100-Hz-Raster
%     f = zeros(numel(t), 3);  om = zeros(numel(t), 3);   % fusionierte Werte
%     for k = 1:4
%         f  = f  + interp1(T{k}, A{k}, t) / 4;       % Mittelwert der 4 Accelerometer
%         om = om + interp1(T{k}, G{k}, t) / 4;       % Mittelwert der 4 Gyroskope
%     end
%     t = t - t0;                                     % Zeit ab 0
% 
%     % Plot
%     ax(1,d) = subplot(2, N, d);                     % oben: Beschleunigung
%     plot(t, f); grid on;
%     title(name(d), "Interpreter", "none");          % Dateiname als Titel
%     ylabel("Beschleunigung in m/s^2"); legend("x", "y", "z");
%     ax(2,d) = subplot(2, N, N + d);                 % unten: Drehrate
%     plot(t, om); grid on;
%     xlabel("t in s"); ylabel("Drehrate in rad/s"); legend("x", "y", "z");
% end
% linkaxes(ax(1,:), "y");                             % gleiche y-Achse fuer alle Beschleunigungen
% linkaxes(ax(2,:), "y");                             % gleiche y-Achse fuer alle Drehraten


%% Histogramm und ROC-Kurve zur Bestimmung der Schwellen der Stillstandserkennung
clear; clc; close all;

%% Parameter
fs = 100;               % gemeinsames Raster: 100 Hz
N_fenster = 15;         % Fensterlaenge in Werten
t_anfang = 8;           % so viele s am Anfang verwerfen (Initialisierung, Aufnehmen)
t_ende = 5;             % so viele s am Ende verwerfen (Ablegen)
schwelle_a = 0.10;      % Startwert Schwelle Beschleunigung in m/s^2 (Schieberegler)
schwelle_g = 0.05;      % Startwert Schwelle Drehrate in rad/s (Schieberegler)
%% Dateien auswaehlen (alle auf einmal, mit Strg anklicken)
[name, pfad] = uigetfile("*.log", "Alle Messungen auswaehlen", "MultiSelect", "on");   % mehrere Dateien auswaehlen
dateien = fullfile(pfad, string(name));             % vollstaendige Pfade
still_datei = contains(string(name), "Ruhe");       % Dateien mit "Ruhe" im Namen = Stillstand, Rest = Bewegung

%% Schwankung Beschleunigung und mittlere Drehrate je Messung
a_std = cell(1, numel(dateien));  om_m = cell(1, numel(dateien));   % Speicher je Messung
for d = 1:numel(dateien)
    [t, f, om] = einlesen(dateien(d), fs);          % Messung einlesen und fusionieren
    a = sqrt(sum(movvar(f, N_fenster), 2));         % Schwankung Accelerometer ueber alle 3 Achsen
    o = movmean(vecnorm(om, 2, 2), N_fenster);      % mittlerer Betrag der Drehrate im Fenster
    gueltig = t > t_anfang & t < t(end) - t_ende;   % Anfang und Ende verwerfen
    a_std{d} = a(gueltig);  om_m{d} = o(gueltig);   % nur gueltigen Bereich behalten
    if still_datei(d), klasse = "Stillstand"; else, klasse = "Bewegung"; end   % Klasse fuer die Ausgabe
    fprintf("%s: %s, %.0f s ausgewertet\n", name{d}, klasse, sum(gueltig) / fs);   % Kontrolle von Zuordnung und Laenge
end
a_still = vertcat(a_std{still_datei});   o_still = vertcat(om_m{still_datei});    % Klasse Stillstand
a_bew   = vertcat(a_std{~still_datei});  o_bew   = vertcat(om_m{~still_datei});   % Klasse Bewegung

%% Histogramme (jede Messung einzeln, lineare Achse)
figure("Name", "Histogramme");
kanten_a = 0 : 0.01 : 1.5;                          % Klassengrenzen Beschleunigung: 0 bis 1,5 m/s^2 in 0,01er-Schritten
kanten_g = 0 : 0.01 : 3;                            % Klassengrenzen Drehrate: 0 bis 3 rad/s in 0,01er-Schritten
[~, legende] = fileparts(string(name));             % Dateinamen ohne Endung fuer die Legende

subplot(1,2,1);                                     % links: Beschleunigung
for d = 1:numel(dateien)
    histogram(a_std{d}, kanten_a, "Normalization", "probability"); hold on;   % Messung d
end
grid on;
set(gca, "XMinorTick", "on", "XMinorGrid", "on");   % kleine Zwischenstriche und feine Gitterlinien
xlabel("Standardabweichung Beschleunigung in m/s^2"); ylabel("relative Haeufigkeit");
legend(legende, "Interpreter", "none");             % Dateinamen als Legende

subplot(1,2,2);                                     % rechts: mittlere Drehrate
for d = 1:numel(dateien)
    histogram(om_m{d}, kanten_g, "Normalization", "probability"); hold on;    % Messung d
end
grid on;
set(gca, "XMinorTick", "on", "XMinorGrid", "on");   % kleine Zwischenstriche und feine Gitterlinien
xlabel("mittlere Drehrate in rad/s"); ylabel("relative Haeufigkeit");
legend(legende, "Interpreter", "none");             % Dateinamen als Legende

%% ROC-Kurven
s = logspace(-3, 1, 400);                           % zu testende Schwellen
TPR_a = arrayfun(@(x) mean(a_still < x), s);        % Beschleunigung: Anteil Stillstand erkannt
FPR_a = arrayfun(@(x) mean(a_bew   < x), s);        % Beschleunigung: Anteil Bewegung faelschlich erkannt
TPR_g = arrayfun(@(x) mean(o_still < x), s);        % Drehrate: Anteil Stillstand erkannt
FPR_g = arrayfun(@(x) mean(o_bew   < x), s);        % Drehrate: Anteil Bewegung faelschlich erkannt

% ROC-Kurve Gesamtansicht
figure("Name", "ROC-Kurve");
plot(FPR_a, TPR_a, "LineWidth", 1.5); hold on;      % Standardabweichung Beschleunigung
plot(FPR_g, TPR_g, "LineWidth", 1.5);               % mittlere Drehrate
plot([0 1], [0 1], "k:");                           % Diagonale (Zufall)
grid on; axis square; xlim([0 1]); ylim([0 1]);
xlabel("Falsch-Positiv-Rate"); ylabel("Richtig-Positiv-Rate");
legend("Standardabweichung Beschleunigung", "mittlere Drehrate", "Zufall", "Location", "southeast");

% ROC-Kurve Ausschnitt linke obere Ecke
figure("Name", "ROC-Kurve Ausschnitt");
p = plot(FPR_a, TPR_a, "LineWidth", 1.5); hold on;  % Standardabweichung Beschleunigung
q = plot(FPR_g, TPR_g, "LineWidth", 1.5);           % mittlere Drehrate
p.DataTipTemplate.DataTipRows(1).Label = "FPR";     % Beschriftung statt X
p.DataTipTemplate.DataTipRows(2).Label = "TPR";     % Beschriftung statt Y
p.DataTipTemplate.DataTipRows(end+1) = dataTipTextRow("Schwelle", s);   % zugehoerige Schwelle anzeigen
q.DataTipTemplate.DataTipRows(1).Label = "FPR";     % Beschriftung statt X
q.DataTipTemplate.DataTipRows(2).Label = "TPR";     % Beschriftung statt Y
q.DataTipTemplate.DataTipRows(end+1) = dataTipTextRow("Schwelle", s);   % zugehoerige Schwelle anzeigen
grid on; xlim([0 0.1]); ylim([0.8 1]);
xlabel("Falsch-Positiv-Rate"); ylabel("Richtig-Positiv-Rate");
legend("Standardabweichung Beschleunigung", "mittlere Drehrate", "Location", "southeast");
%% Kennzahlen im Command Window
fprintf("\nFlaeche unter der Kurve (AUC): Beschleunigung %.3f, Drehrate %.3f\n", trapz(FPR_a, TPR_a), trapz(FPR_g, TPR_g));
fprintf("Stillstand: 99 %% der Werte unter  Beschleunigung %.3f m/s^2,  Drehrate %.3f rad/s\n", prctile(a_still, 99), prctile(o_still, 99));
fprintf("Bewegung:    1 %% der Werte unter  Beschleunigung %.3f m/s^2,  Drehrate %.3f rad/s\n", prctile(a_bew, 1), prctile(o_bew, 1));

%% Histogramm mit TP, FN, FP, TN, Schwellen per Schieberegler verschiebbar
fig_k = figure("Name", "Histogramm Klassifikation");
daten  = {a_still, a_bew; o_still, o_bew};          % Zeile 1 Beschleunigung, Zeile 2 Drehrate
kanten = {0 : 0.01 : 0.3, 0 : 0.01 : 0.3};          % Klassengrenzen je Groesse (Ausschnitt bis 0,3)
titel  = ["Standardabweichung Beschleunigung in m/s^2", "mittlere Drehrate in rad/s"];   % Achsenbeschriftung
ax_k = [axes(fig_k, "Position", [0.08 0.28 0.38 0.62]), ...      % linkes Diagramm (Platz unten fuer Regler)
        axes(fig_k, "Position", [0.57 0.28 0.38 0.62])];         % rechtes Diagramm
schieber(1) = uicontrol(fig_k, "Style", "slider", "Units", "normalized", ...
    "Position", [0.08 0.10 0.38 0.04], "Min", 0, "Max", 0.3, "Value", schwelle_a);   % Regler Schwelle Beschleunigung
schieber(2) = uicontrol(fig_k, "Style", "slider", "Units", "normalized", ...
    "Position", [0.57 0.10 0.38 0.04], "Min", 0, "Max", 0.3, "Value", schwelle_g);   % Regler Schwelle Drehrate
info = uicontrol(fig_k, "Style", "text", "Units", "normalized", ...
    "Position", [0.08 0.02 0.87 0.05], "FontSize", 10);            % Textzeile fuer das kombinierte Ergebnis
aktualisieren = @(~,~) zeichne_klassifikation(ax_k, daten, kanten, titel, ...
    [schieber(1).Value schieber(2).Value], info);                  % neu zeichnen mit aktuellen Reglerwerten
addlistener(schieber(1), "ContinuousValueChange", aktualisieren);  % beim Ziehen sofort aktualisieren
addlistener(schieber(2), "ContinuousValueChange", aktualisieren);  % beim Ziehen sofort aktualisieren
aktualisieren();                                    % einmal mit den Startwerten zeichnen
%% Hilfsfunktion: Log einlesen und die 4 Sensoren auf das Raster fusionieren
function [t, f, om] = einlesen(datei, fs)
    zeilen = readlines(datei);                      % alle Zeilen der Datei
    zeilen = zeilen(count(zeilen, "|") == 4);       % nur BNO-Zeilen behalten (GPS faellt raus)
    S = zeros(numel(zeilen), 18);                   % Speicher fuer die Zahlen
    ok = false(numel(zeilen), 1);                   % merkt, welche Zeilen vollstaendig sind
    for z = 1:numel(zeilen)
        w = sscanf(char(strrep(zeilen(z), "|", " ")), "%f");   % Zeile in Zahlen umwandeln
        if numel(w) == 18, S(z,:) = w'; ok(z) = true; end      % nur vollstaendige Zeilen uebernehmen
    end
    S = S(ok,:);                                    % fehlerhafte Zeilen entfernen
    T = cell(1,4);  A = cell(1,4);  G = cell(1,4);  % Zeit, Acc, Gyro je Sensor
    t0 = 0;  t1 = inf;                              % gemeinsamer Zeitbereich aller Sensoren
    for k = 1:4
        Sk = S(S(:,1) == k, :);                     % Zeilen von Sensor k
        tr = Sk(:,11);                              % Zeitstempel in Mikrosekunden
        tr = tr + cumsum([0; diff(tr) < -2^31]) * 2^32;   % micros()-Ueberlauf korrigieren
        [T{k}, iu] = unique(tr * 1e-6);             % Zeit in s, doppelte Zeitstempel entfernen
        A{k} = Sk(iu, 12:14);                       % Accelerometer von Sensor k
        G{k} = Sk(iu, 3:5);                         % Drehrate von Sensor k
        t0 = max(t0, T{k}(1));                      % spaetester Start aller Sensoren
        t1 = min(t1, T{k}(end));                    % fruehestes Ende aller Sensoren
    end
    t = (t0 : 1/fs : t1)';                          % 100-Hz-Raster
    f = zeros(numel(t), 3);  om = zeros(numel(t), 3);   % fusionierte Werte
    for k = 1:4
        f  = f  + interp1(T{k}, A{k}, t) / 4;       % Mittelwert der 4 Accelerometer
        om = om + interp1(T{k}, G{k}, t) / 4;       % Mittelwert der 4 Gyroskope
    end
    t = t - t0;                                     % Zeit ab 0
end
%% Hilfsfunktion: Klassifikations-Histogramm zeichnen
function zeichne_klassifikation(ax, daten, kanten, titel, schw, info)
    for g = 1:2                                     % g = 1 Beschleunigung, g = 2 Drehrate
        cla(ax(g)); hold(ax(g), "on");              % Diagramm leeren
        mitte = kanten{g}(1:end-1) + diff(kanten{g}) / 2;   % Mitte jedes Balkens
        links = mitte < schw(g);                    % Balken links der Schwelle (als Stillstand erkannt)
        h_s = histcounts(daten{g,1}, kanten{g}) / numel(daten{g,1});   % relative Haeufigkeit Stillstand
        h_b = histcounts(daten{g,2}, kanten{g}) / numel(daten{g,2});   % relative Haeufigkeit Bewegung
        bar(ax(g), mitte, h_s .* links,  1, "FaceColor", [0.2 0.6 0.2]);   % TP: Stillstand richtig erkannt (gruen)
        bar(ax(g), mitte, h_s .* ~links, 1, "FaceColor", [0.6 0.9 0.6]);   % FN: Stillstand verpasst (hellgruen)
        bar(ax(g), mitte, h_b .* links,  1, "FaceColor", [0.8 0.1 0.1], "FaceAlpha", 0.7);   % FP: Bewegung faelschlich als Stillstand (rot)
        bar(ax(g), mitte, h_b .* ~links, 1, "FaceColor", [0.6 0.6 0.6], "FaceAlpha", 0.7);   % TN: Bewegung richtig erkannt (grau)
        xline(ax(g), schw(g), "k--", "LineWidth", 1.5);   % Schwelle
        TP = mean(daten{g,1} < schw(g));  FN = 1 - TP;    % Anteile Stillstand
        FP = mean(daten{g,2} < schw(g));  TN = 1 - FP;    % Anteile Bewegung
        legend(ax(g), sprintf("TP %.1f %%", 100*TP), sprintf("FN %.1f %%", 100*FN), ...
               sprintf("FP %.1f %%", 100*FP), sprintf("TN %.1f %%", 100*TN), "Schwelle");   % Anteile in der Legende
        grid(ax(g), "on"); set(ax(g), "XMinorTick", "on");   % Gitter und Zwischenstriche
        xlabel(ax(g), titel(g)); ylabel(ax(g), "relative Haeufigkeit");
        title(ax(g), sprintf("Schwelle = %.3f", schw(g)));   % aktuelle Schwelle als Titel
    end
    TPk = mean(daten{1,1} < schw(1) & daten{2,1} < schw(2));   % kombiniert: Stillstand erkannt
    FPk = mean(daten{1,2} < schw(1) & daten{2,2} < schw(2));   % kombiniert: Bewegung faelschlich erkannt
    info.String = sprintf("Beide Kriterien kombiniert:  TP %.1f %%   FN %.1f %%   FP %.2f %%   TN %.2f %%", ...
        100*TPk, 100*(1-TPk), 100*FPk, 100*(1-FPk));          % Ergebnis der echten Stillstandserkennung
end