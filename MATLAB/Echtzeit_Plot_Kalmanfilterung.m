%% Live-Auswertung: ESKF mit ZUPT, nach jedem Stillstand RTS-Glaettung des letzten Schwenks
clear; clc; close all;

%% Einstellungen
ip = "192.168.4.1";  port = 5000;                       % Adresse des ESP (eigenes WLAN) und Port
tInit = 5;                                              % Dauer der Ruhephase am Anfang in s (Neigung und g bestimmen)
N = 15;  schwelle_a = 0.03;  schwelle_g = 0.05;         % Stillstandserkennung: Fenster, Schwelle Beschleunigung, Schwelle Drehrate
sa = 0.05;  sg = 0.005;  sba = 1e-3;  sbg = 1e-4;  sz = 0.01;   % Rauschwerte des ESKF
segMax = 5000;                                          % maximale Laenge einer Bewegungsphase in Werten (fuer RTS)
nRuhe = 30;                                             % RTS erst nach so vielen Stillstandswerten (~0,5 s bei 64 Hz)

%% Verbindung und Log-Datei
tc = tcpclient(ip, port, "Timeout", 5);                 % mit dem ESP verbinden
logName = "Live_" + string(datetime("now", "Format", "yyyy-MM-dd_HH-mm-ss")) + ".log";   % Dateiname mit Uhrzeit
fid = fopen(logName, "w");                              % Rohdaten mitschreiben

%% Plot vorbereiten
fig = figure("Name", "Live: ESKF + ZUPT + RTS");        % Fenster schliessen = Messung beenden
hold on; grid on; axis equal;
hF = plot(NaN, NaN, "Color", [0.7 0.7 0.7]);            % ESKF in Echtzeit (grau)
hK = plot(NaN, NaN, "b", "LineWidth", 1.5);             % ESKF + RTS (blau)
hJ = plot(NaN, NaN, "ro", "MarkerFaceColor", "r");      % aktuelle Position
xlabel("x in m"); ylabel("y in m");
legend(["ESKF (Echtzeit)", "ESKF + RTS (nach Stillstand)", "aktuell"], "Location", "best");
titel = title("Initialisierung: Geraet " + tInit + " s ruhig halten");

%% Speicher
fAkt = nan(4,3);  omAkt = nan(4,3);                     % letzter gueltiger Wert je Sensor
M = 200000;  pF = nan(M,3);  pK = nan(M,3);  k = 0;     % Positionen: Echtzeit und korrigiert, Zaehler
fWin = nan(N,3);  omWin = nan(N,1);                     % Fenster: Accelerometer je Achse, Betrag Drehrate
fInit = [];  t0 = NaN;  init = false;                   % Daten der Ruhephase am Anfang
stillAlt = true;  still = true;  L = 0;  zuLang = false;   % Zustand Stillstand und Bewegungsphase
ruheZ = 0;  hatteBewegung = false;                      % Zaehler Stillstandswerte, gab es seit der letzten RTS eine Bewegung?
segPf = zeros(15,15,segMax);  segPp = segPf;  segF = segPf;   % Speicher der Bewegungsphase fuer RTS
segDu = zeros(15,segMax);  segIdx = zeros(segMax,1);
H = [zeros(3) eye(3) zeros(3,9)];  Rz = sz^2*eye(3);    % ZUPT-Messung: Geschwindigkeit = 0
puffer = '';  tPlot = tic;                              % Empfangspuffer, Zeit seit letztem Plot

%% Hauptschleife
while ishandle(fig)
    if tc.NumBytesAvailable == 0                        % nichts angekommen
        pause(0.002);  continue;
    end
    daten = read(tc, tc.NumBytesAvailable, "char");     % alles Angekommene lesen
    fprintf(fid, "%s", daten);                          % in die Log-Datei schreiben
    puffer = [puffer daten];                            % an den Puffer anhaengen
    nl = find(puffer == newline);                       % Zeilenenden suchen
    if isempty(nl), continue; end                       % noch keine komplette Zeile
    zeilen = splitlines(string(puffer(1:nl(end)-1)));   % komplette Zeilen herausnehmen
    puffer = puffer(nl(end)+1:end);                     % Rest fuer das naechste Mal aufheben

    for z = 1:numel(zeilen)
        zl = char(zeilen(z));
        if count(zl, '|') ~= 4, continue; end           % nur BNO-Zeilen (GPS-Zeilen ueberspringen)
        w = sscanf(strrep(zl, '|', ' '), '%f')';        % Zeile in Zahlen umwandeln
        if numel(w) ~= 18, continue; end                % unvollstaendige Zeile ueberspringen
        s = w(1);                                       % Sensornummer
        if s < 1 || s > 4, continue; end
        fS = w(12:14);  omS = w(3:5);                   % Accelerometer und Drehrate dieses Sensors
        if norm(fS) > 40 || norm(omS) > 15, continue; end   % unsinnige Werte (Aussetzer) verwerfen
        fAkt(s,:) = fS;  omAkt(s,:) = omS;              % als letzten gueltigen Wert merken
        if s ~= 1 || any(isnan(fAkt(:))), continue; end % nur bei Sensor 1 rechnen, sobald alle 4 Werte da sind
        t  = w(11) * 1e-6;                              % Zeit in s
        f  = mean(fAkt, 1)';                            % Fusion: Mittelwert der 4 Accelerometer
        om = mean(omAkt, 1)';                           % Fusion: Mittelwert der 4 Drehraten

        % Initialisierung: Neigung und Betrag der Schwerkraft aus der Ruhe am Anfang
        if ~init
            if isnan(t0), t0 = t; end                   % Startzeit merken
            fInit(end+1, :) = f';                       % Ruhewerte sammeln
            if t - t0 >= tInit                          % Ruhephase vorbei
                fm = mean(fInit, 1);                    % mittleres Accelerometer in Ruhe
                g0 = norm(fm);                          % Betrag der Schwerkraft
                roll  = atan2(fm(2), fm(3));            % Start-Rollwinkel
                pitch = atan2(-fm(1), sqrt(fm(2)^2 + fm(3)^2));   % Start-Nickwinkel
                Rx = [1 0 0; 0 cos(roll) -sin(roll); 0 sin(roll) cos(roll)];      % Drehmatrix um x
                Ry = [cos(pitch) 0 sin(pitch); 0 1 0; -sin(pitch) 0 cos(pitch)];  % Drehmatrix um y
                R  = Ry * Rx;                           % Startlage
                p = zeros(3,1);  v = zeros(3,1);  ba = zeros(3,1);  bg = zeros(3,1);   % Startzustand
                P = diag([0 0 0, 1e-4 1e-4 1e-4, deg2rad(1)^2*[1 1 1], 0.05^2*[1 1 1], 0.01^2*[1 1 1]]);   % Startunsicherheit
                tAlt = t;  fAlt = f;  omAlt = om;       % Werte fuer den naechsten Schritt
                init = true;
                titel.String = "Messung laeuft";
            end
            continue;
        end

        dt = t - tAlt;  tAlt = t;                       % Zeitschritt
        if dt <= 0 || dt > 0.2                          % Zeitsprung -> Schritt auslassen
            fAlt = f;  omAlt = om;  continue;
        end


        fWin  = [fWin(2:end,:); f'];                    % Accelerometer (alle 3 Achsen) ins Fenster
        omWin = [omWin(2:end);  norm(om)];              % Betrag Drehrate ins Fenster
        aStd  = sqrt(sum(var(fWin)));                   % Gesamtschwankung ueber alle Achsen (erkennt auch Verschieben ohne Drehen)

        % Hysterese: strenge Schwelle zum Eintreten, lockere zum Verlassen
        ruhigEin  = aStd < schwelle_a   && mean(omWin) < schwelle_g;     % ruhig genug, um Stillstand zu beginnen
        bewegtAus = aStd > 2*schwelle_a || mean(omWin) > 2*schwelle_g;   % deutlich bewegt -> Stillstand beenden
        if stillAlt
            still = ~bewegtAus;                         % im Stillstand bleiben, bis deutliche Bewegung kommt
        else
            still = ruhigEin;                           % in Bewegung bleiben, bis es wirklich ruhig ist
        end

        % ESKF Vorhersage (Strapdown)
        wB = omAlt - bg;  aB = fAlt - ba;               % ohne Biase
        aW = R*aB - [0; 0; g0];                         % ins Weltsystem, Schwerkraft abziehen
        dR = expSO3(wB*dt);                             % Drehung in diesem Schritt
        Fm = eye(15);                                   % Uebergangsmatrix des Fehlerzustands
        Fm(1:3,4:6)   = eye(3)*dt;                      % dp <- dv
        Fm(4:6,7:9)   = -R*skew(aB)*dt;                 % dv <- Neigungsfehler
        Fm(4:6,10:12) = -R*dt;                          % dv <- Accelerometer-Bias
        Fm(7:9,7:9)   = dR';                            % Neigungsfehler mitdrehen
        Fm(7:9,13:15) = -eye(3)*dt;                     % Neigungsfehler <- Gyro-Bias
        if ~still                                       % nur in Bewegung integrieren
            p = p + v*dt + 0.5*aW*dt^2;                 % Position
            v = v + aW*dt;                              % Geschwindigkeit
        end                                             % im Stillstand: Position halten
        R = R*dR;                                       % Lage
        Q = zeros(15);                                  % Prozessrauschen
        Q(4:6,4:6) = sa^2*dt^2*eye(3);  Q(7:9,7:9) = sg^2*dt^2*eye(3);
        Q(10:12,10:12) = sba^2*dt*eye(3);  Q(13:15,13:15) = sbg^2*dt*eye(3);
        P = Fm*P*Fm' + Q;                               % Unsicherheit vorhersagen
        Pvor = P;                                       % fuer RTS merken
        fAlt = f;  omAlt = om;                          % fuer den naechsten Schritt

        % ESKF Update im Stillstand (ZUPT)
        dx = zeros(15,1);
        if still
            K  = P*H' / (H*P*H' + Rz);                  % Kalman-Verstaerkung
            dx = K*(zeros(3,1) - v);                    % Fehler aus v = 0
            P  = (eye(15) - K*H)*P;                     % Unsicherheit verkleinern
            p = p + dx(1:3);  v = v + dx(4:6);  R = R*expSO3(dx(7:9));   % Fehler uebernehmen
            ba = ba + dx(10:12);  bg = bg + dx(13:15);
            v = zeros(3,1);                             % Geschwindigkeit im Stillstand exakt 0
        end

        k = k + 1;  pF(k,:) = p';  pK(k,:) = p';        % Position merken (korrigiert vorerst = Echtzeit)

        % Bewegungsphase fuer RTS sammeln (inklusive Anfang des folgenden Stillstands)
        if still
            ruheZ = ruheZ + 1;                          % Stillstandswerte mitzaehlen
        else
            ruheZ = 0;  hatteBewegung = true;           % Bewegung -> Zaehler zuruecksetzen
        end
        if L < segMax                                   % aktuellen Schritt anhaengen
            L = L + 1;
            segPf(:,:,L) = P;  segPp(:,:,L) = Pvor;  segF(:,:,L) = Fm;  segDu(:,L) = dx;  segIdx(L) = k;
        else
            zuLang = true;                              % Phase zu lang -> ohne RTS
        end
        if still && ruheZ >= nRuhe                      % Stillstand dauert lange genug
            if hatteBewegung && ~zuLang                 % davor war eine Bewegung -> RTS ueber Bewegung + Anfang der Ruhe
                ds = zeros(15,1);                       % geglaetteter Fehler am Ende = 0
                for j = L-1:-1:1                        % rueckwaerts
                    C  = segPf(:,:,j)*segF(:,:,j+1)' / segPp(:,:,j+1);   % Glaettungsverstaerkung
                    ds = C*(ds + segDu(:,j+1));         % geglaetteter Fehler
                    pK(segIdx(j),:) = pF(segIdx(j),:) + ds(1:3)';   % korrigierte Position
                end
                strecke = norm(pK(segIdx(L),1:2) - pK(segIdx(1),1:2));   % Laenge des Schwenks
                titel.String = sprintf("letzter Schwenk: %.2f m", strecke);
            end
            L = 1;  zuLang = false;  hatteBewegung = false;   % neue Phase beginnt beim aktuellen Stillstandswert
            segPf(:,:,1) = P;  segPp(:,:,1) = Pvor;  segF(:,:,1) = Fm;  segDu(:,1) = dx;  segIdx(1) = k;
        end

        stillAlt = still;                               % Zustand fuer die Hysterese im naechsten Schritt merken
    end

    % Plot hoechstens 10x pro Sekunde aktualisieren
    if k > 0 && toc(tPlot) > 0.1
        set(hF, "XData", pF(1:k,1), "YData", pF(1:k,2));    % Echtzeit-Bahn
        set(hK, "XData", pK(1:k,1), "YData", pK(1:k,2));    % korrigierte Bahn
        if still, farbe = "g"; else, farbe = "r"; end   % gruen = Stillstand erkannt, rot = Bewegung
        set(hJ, "XData", pF(k,1), "YData", pF(k,2), "MarkerFaceColor", farbe, "MarkerEdgeColor", farbe);
        xa = pF(1:k,1);  ya = pF(1:k,2);                % bisherige Positionen
        xlim([min(-0.2, min(xa) - 0.1), max(1.2, max(xa) + 0.1)]);   % mindestens -0,2 ... 1,2 m, sonst mitwachsen
        ylim([min(-0.2, min(ya) - 0.1), max(1.2, max(ya) + 0.1)]);   % mindestens -0,2 ... 1,2 m, sonst mitwachsen
        drawnow limitrate;
        tPlot = tic;
    end
end
%% Aufraeumen
fclose(fid);                                            % Log-Datei schliessen
clear tc;                                               % Verbindung trennen
disp("Gespeichert: " + logName);

%% Funktionen

% Kreuzprodukt-Matrix
function S = skew(v)
    S = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
end

% Drehmatrix aus Drehwinkel-Vektor (Rodrigues-Formel)
function R = expSO3(phi)
    w = norm(phi);                                      % Drehwinkel
    if w < 1e-12
        R = eye(3);  return;                            % keine Drehung
    end
    K = skew(phi / w);                                  % Kreuzprodukt-Matrix der Drehachse
    R = eye(3) + sin(w)*K + (1 - cos(w))*K*K;           % Rodrigues
end
