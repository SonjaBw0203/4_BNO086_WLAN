%% Error State Kalman Filter (Echtzeit) mit RTS-Glättung
clear; clc; close all;

%% Festlegungen
% Nominalzustand (direkt aus Messungen berechnet)
p = zeros(3,1);         % Position, zum Startzeitpunkt [0,0,0]
v = zeros(3,1);         % Geschwindigkeit, zum Startzeitpunkt [0,0,0]
R = diag([1 1 1]);      % Rotationsmatrix, Einheitsmatrix, wird in der Initialisierung durch die Startneigung ersetzt
b_a = zeros(3,1);       % Bias Accelerometer, zum Startzeitpunkt unbekannt, deswegen = 0
b_g = zeros(3,1);       % Bias Gyroskop, zum Startzeitpunkt unbekannt, deswegen = 0


% Fehlerzustand (beschreibt wie falsch der Nominalzustand gerade ist)
% delta_x = (delta_p; delta_v; delta_theta; delta_ba; delta_bg)
% (Positionsfehler; Geschwindigkeitsfehler; Lagefehler;
% Fehler des geschätzten Accelerometer-Bias; Fehler des geschätzten Gyro-Bias)

delta_x = zeros(15,1);


% Kovarianz (Unsicherheit des Fehlerzustandes)
% Sigmas aus Ruhemessungen bestimmt:
sigma_p0 = 0;        % Standardabweichung/Startzustand Position
sigma_v0 = 0.01;% ZAHL BESTIMMEN        % Standardabweichung Geschwindigkeit
sigma_theta0 = deg2rad(1);%ZAHL BESTIMMEN    % Standardabweichung Lage
sigma_ba0 = 0.1;%ZAHL BESTIMMEN       % Standardabweichung Accelerometer Offset
sigma_bg0 = 0.01;%ZAHL BESTIMMEN       % Standardabweichung Gyroskop Offset
% Kovarianz P
P = diag([sigma_p0^2 * [0 0 0], ...          % Position (Bei Start Ursprung)
            sigma_v0^2 * [1 1 1], ...       % Geschwindigkeit
            sigma_theta0^2 * [1 1 1], ...   % Lage
            sigma_ba0^2 * [1 1 1], ...      % Accelerometer-Bias
            sigma_bg0^2 * [1 1 1]]);        % Gyro-Bias 


% Eingänge je Zeitschritt n
% einleseschleife
% f(n,:)  : Beschleunigung mit Schwerkraft (Accelerometer, fusioniert), m/s^2
% om(n,:) : Drehrate (Gyroskop, fusioniert), rad/s
% dt      : Zeitschritt, s


% Parameter
% Parameter Prozessrauschen Q
sigma_a = 0.05;%ZAHL BESTIMMEN        % Rauschen Acc
sigma_g = 0.005;%ZAHL BESTIMMEN        % Rauschen Gyro

% Drift Acc Offset und Gyro Offset
sigma_ba = 1e-3;%ZAHL BESTIMMEN       % Bias Acc  
sigma_bg = 1e-4;%ZAHL BESTIMMEN       % Bias Gyro

% Parameter für ZUPT-Messungen
sigma_z = 0.01;%ZAHL BESTIMMEN        % Messunsicherheit wenn Stillstanderkennung Stillstand erkennt
H = [zeros(3,3) diag([1 1 1]) zeros(3,9)];      % H * delta_x = Geschwindigkeitsfehler aus der Fehlerzustandsmatrix
R_z = diag([sigma_z^2, sigma_z^2 sigma_z^2]);   % Messrauschen als Matrix        
sigma_gps = 0.1;%ZAHL BESTIMMEN       % Messunsicherheit GPS-Geschwindigkeit in m/s
v_min_gps = 0.3;%ZAHL BESTIMMEN       % darunter wird GPS nicht genutzt (zu ungenau), in m/s
v_max_gps = 5;                        % darueber ist der Wert unplausibel (Ausreisser), in m/s

% Parameter Stillstandserkennung 
N_fenster = 15;     % Fensterlänge in Werten
schwelle_a = 0.03;%ZAHL BESTIMMEN     % Schwelle Acc in m/s^2
schwelle_g = 0.05;%ZAHL BESTIMMEN     % Schwelle Drehrate in rad/s

% Parameter RTS-Glättung
n_ruhe = 30;        % so viele Stillstands-Schritte nach einer Bewegung, dann wird der Abschnitt geglättet (30 = 0,3 s)
N_seg = 6000;       % maximale Länge eines Abschnitts in Schritten (6000 = 60 s)

%% Echtzeit
% Parameter
ip     = "192.168.4.1";  port = 5000;   % Adresse des ESP (eigenes WLAN) und Port
t_init = 5;                             % Dauer der Ruhephase am Anfang in s
fs = 100;                               % gemeinsames Raster: 100 Hz
dt = 1/fs;                              % Zeitschritt in s

% Verbindung und Log-Datei
tc = tcpclient(ip, port, "Timeout", 5);                                 % mit dem ESP verbinden
log_name = "Live_" + string(datetime("now", "Format", "yyyy-MM-dd_HH-mm-ss")) + ".log";   % Dateiname mit Uhrzeit
fid = fopen(log_name, "w");                                             % Rohdaten mitschreiben

% Plot vorbereiten
fig = figure("Name", "ESKF live");                  % Fenster schliessen = Messung beenden
hold on; grid on; axis equal;
h_bahn  = plot(NaN, NaN, "Color",[0.7 0.7 0.7]);                      % Trajektorie ESKF
h_rts   = plot(NaN, NaN, "k", "LineWidth", 1.5);    % Trajektorie ESKF + RTS
h_punkt = plot(NaN, NaN, "ro", "MarkerFaceColor", "r");   % aktuelle Position
xlabel("x in m"); ylabel("y in m");
legend([h_bahn h_rts], ["ESKF" "ESKF + RTS"]);      % Legende
titel = title("Initialisierung: Geraet " + t_init + " s ruhig halten");

% Speicher
N_letzt = 500;           % Anzahl der letzten Werte je Sensor, die für interp1 aufgehoben werden
zeit = cell(1,4);       % letzte Werte je Sensor: Zeit
acc = cell(1,4);        % letzte Werte je Sensor: Acc
gyr = cell(1,4);        % letzte Werte je Sensor: Drehrate
t_erst = zeros(1,4);    % erster Zeitstempel je Sensor (0 = noch nichts angekommen)
N_max = 1000000;         % maximale Anzahl Rasterpunkte
t = zeros(N_max,1);     % Zeit der Rasterpunkte (ab 0)
f = zeros(N_max,3);     % fusioniertes Accelerometer auf dem Raster
om = zeros(N_max,3);    % fusionierte Drehrate auf dem Raster
pos = zeros(N_max,3);   % Speicher für die berechnete Position (Nominalzustand, aus BNO-Daten integriert und per ZUPT korrigiert)
pos_rts = zeros(N_max,3);   % Speicher für die geglättete Position (ESKF + RTS)
m = 0;                  % Anzahl vorhandene Rasterpunkte
n = 1;                  % letzter berechneter ESKF-Schritt
k_halb = floor(N_fenster/2);                % Werte vor und nach n im zentrierten Fenster (wie movvar/movmean)
tStart = 0;  start = false;  init = false;  % Start des Rasters, Raster gestartet?, Initialisierung erledigt?
I3 = diag([1 1 1]);     % Einheitsmatrix 3*3
I15 = diag(ones(1,15)); % Einheitsmatrix 15*15
puffer = '';            % Empfangspuffer
t_plot = tic;           % Zeit seit letztem Plot
t_ausgabe = tic;        % Zeit seit letzter Ausgabe im Command Window
v_gps = 0;  gps_neu = false;    % letzte GPS-Geschwindigkeit in m/s, noch nicht genutzt?

% Speicher RTS-Glättung (nur fuer den aktuellen Abschnitt)
F_seg      = zeros(15,15,N_seg);    % F je Schritt
P_vor_seg  = zeros(15,15,N_seg);    % P nach der Prediction, vor dem Update
P_nach_seg = zeros(15,15,N_seg);    % P nach dem Update
dx_seg     = zeros(15,N_seg);       % Korrektur delta_x je Schritt (0 wenn kein Update)
P_nach_seg(:,:,1) = P;              % Startwert des ersten Abschnitts
seg_start = 1;                      % Schritt n, bei dem der aktuelle Abschnitt beginnt
ruhe = 0;                           % Anzahl Stillstands-Schritte in Folge
bewegung = false;                   % gab es im aktuellen Abschnitt schon Bewegung?

while ishandle(fig)

    %% Daten Einlesen und fusionieren
    % Acc f (spezifische Kraft), Gyro om (omega)
    if tc.NumBytesAvailable == 0                    % nichts angekommen
        pause(0.002);  continue;
    end
    daten = read(tc, tc.NumBytesAvailable, "char"); % alles Angekommene lesen
    fprintf(fid, "%s", daten);                      % in die Log-Datei schreiben
    puffer = [puffer daten];                        % an den Puffer anhaengen
    nl = find(puffer == newline);                   % Zeilenenden suchen
    if isempty(nl), continue; end                   % noch keine komplette Zeile
    zeilen = strtrim(splitlines(string(puffer(1:nl(end)-1))));   % komplette Zeilen herausnehmen
    puffer = puffer(nl(end)+1:end);                 % Rest fuer das naechste Mal aufheben

    for z = 1:numel(zeilen)
        zl = char(zeilen(z));
        if startsWith(zl, 'G') && contains(zl, 'GSV')                       % GSV-Zeile eines GPS
            feld = split(zl, ',');                                          % in Felder zerlegen
            if numel(feld) >= 4 && strcmp(feld{3}, '1')                     % vollstaendig und erste GSV-Zeile der Gruppe
                fprintf("GPS %c: %s Satelliten sichtbar\n", zl(2), feld{4});
             end   % nur erste GSV-Zeile je Gruppe ausgeben
        end
        if startsWith(zl, 'G') && contains(zl, 'RMC')                       % RMC-Zeile eines GPS
            feld = split(zl, ',');                                          % in Felder zerlegen
            if numel(feld) >= 8 && strcmp(feld{3}, 'A')                     % vollstaendig und gueltiger Fix
                v_gps = str2double(feld{8}) * 0.514444;                     % Geschwindigkeit von Knoten in m/s
                gps_neu = v_gps < v_max_gps;                                % nur plausible Werte freigeben (NaN ergibt false)
            end
        end
        if count(zl, '|') ~= 4, continue; end       % nur BNO-Zeilen (GPS-Zeilen fallen raus)
        w = sscanf(strrep(zl, '|', ' '), '%f')';    % in Zahlen umwandeln
        if numel(w) ~= 18, continue; end            % fehlerhafte Zeilen entfernen
        % Spalten: 1 Sensor | 2 tG 3-5 Gyro | 6 tQ 7-10 Quaternion | 11 tR 12-14 Accelerometer | 15 tGrav 16-18 Gravity
        k = w(1);                                   % Sensornummer
        if k < 1 || k > 4, continue; end            % ungueltige Sensornummer
        tk = w(11) * 1e-6;                          % Zeit in s
        if ~isempty(zeit{k}) && tk <= zeit{k}(end), continue; end   % doppelte Zeitstempel entfernen
        if t_erst(k) == 0, t_erst(k) = tk; end      % ersten Zeitstempel von Sensor k merken
        zeit{k}(end+1,1) = tk;                      % Zeit von Sensor k
        acc{k}(end+1,:)  = w(12:14);                % Accelerometer von Sensor k
        gyr{k}(end+1,:)  = w(3:5);                  % Drehrate von Sensor k
        if numel(zeit{k}) > N_letzt                 % nur die letzten Werte behalten
            zeit{k}(1) = [];  acc{k}(1,:) = [];  gyr{k}(1,:) = [];
        end
    end
    if numel(zeit{1}) < 2 || numel(zeit{2}) < 2 || numel(zeit{3}) < 2 || numel(zeit{4}) < 2, continue; end   % noch nicht von allen 4 Sensoren mindestens 2 Werte
    if ~start                                       % Raster noch nicht gestartet
        tStart = max([zeit{1}(1) zeit{2}(1) zeit{3}(1) zeit{4}(1)]);   % aeltester noch gespeicherter Wert, den alle Sensoren haben
        start = true;
    end

    % neue Rasterpunkte berechnen, sobald alle Sensoren Daten bis dorthin haben
    t_neu = tStart + m*dt;                          % Zeit des naechsten Rasterpunkts
    while zeit{1}(end) >= t_neu && zeit{2}(end) >= t_neu && zeit{3}(end) >= t_neu && zeit{4}(end) >= t_neu
        m = m + 1;                                  % neuer Rasterpunkt
        t(m) = t_neu - tStart;                      % Zeit ab 0
        for k = 1:4
            f(m,:)  = f(m,:)  + interp1(zeit{k}, acc{k}, t_neu) / 4;   % Sensor k aufs Raster legen, Mittelwert
            om(m,:) = om(m,:) + interp1(zeit{k}, gyr{k}, t_neu) / 4;
        end
        t_neu = tStart + m*dt;                      % Zeit des naechsten Rasterpunkts
    end
    if m == 0, continue; end                        % noch kein Rasterpunkt
    
        % alle 10 s Beschleunigungen im Command Window ausgeben
    if toc(t_ausgabe) > 10
        fprintf("t = %.1f s   fusioniert: [%.3f %.3f %.3f] m/s^2\n", t(m), f(m,:));   % Mittelwert der 4 Sensoren
        for k = 1:4
            fprintf("   Sensor %d: [%.3f %.3f %.3f] m/s^2\n", k, acc{k}(end,:));      % letzter Wert je Sensor
        end
        t_ausgabe = tic;                            % Zeit neu starten
    end

    %% Initialisierung (Ruhe am Anfang)
    if ~init
        if t(m) < t_init, continue; end         % warten, bis die Ruhephase komplett ist
        f_mittel = mean(f(t(1:m)<t_init,:))';   % 3*1 Matrix: Mittelwerte Accelerometer x,y,z
        g0 = norm(f_mittel);                     % Betrag der Schwerkraft in m/s^2

        % Startneigung aus der Richtung der Schwerkraft ermitteln
        phi0 = atan2(f_mittel(2), f_mittel(3));     % Roll (Drehung um x) in rad
        theta0 = atan2(-f_mittel(1), sqrt(f_mittel(2)^2 + f_mittel(3)^2));      % Pitch (Drehung um y) in rad
        psi0 = 0;                                     % Yaw (Drehung um z) 

        % Start-Rotationsmatrix (Sensorsystem -> Weltsystem)
        Rx = [1 0 0;                    % Drehung um x (Roll)
            0 cos(phi0) -sin(phi0);
            0 sin(phi0) cos(phi0)];

        Ry = [cos(theta0) 0 sin(theta0);    % Drehung um y (Pitch)
                0 1 0;
                -sin(theta0) 0 cos(theta0)];

        R = Ry*Rx;  % erst Roll, dann Pitch, Yaw fällt weg (weil gleich 0)

        % Kontrolle: R * f_mittel muss ungefähr [0; 0; g0] ergeben
        kontrolle = R * f_mittel;
        fprintf("Kontrolle R*f: [%.3f  %.3f  %.3f]   (soll: [0  0  %.3f])\n", kontrolle, g0);
        fprintf("Startneigung: Roll = %.2f Grad, Pitch = %.2f Grad\n", rad2deg(phi0), rad2deg(theta0));

        init = true;                            % Initialisierung erledigt
        titel.String = "Messung laeuft";
    end


    %% ESKF (Error State Kalman Filter)
    % Schritt n wird gerechnet, sobald das zentrierte Fenster fuer n vollstaendig ist
    while n + 1 + k_halb <= m
        n = n + 1;                              % naechster Zeitschritt
        i = n - seg_start + 1;                  % Index im aktuellen RTS-Abschnitt
        if i > N_seg                            % Abschnitt zu lang: ohne Glättung neu beginnen
            P_nach_seg(:,:,1) = P_nach_seg(:,:,N_seg);  % letzten Wert als Startwert
            seg_start = n - 1;                  % neuer Abschnitt beginnt beim letzten Schritt
            i = 2;                              % aktueller Schritt ist der zweite im neuen Abschnitt
        end

        %% Stillstandserkennung
        bereich   = max(1, n-k_halb) : n+k_halb;                            % zentriertes Fenster um n (wie movvar/movmean)
        a_std     = sqrt(sum(var(f(bereich,:))));                           % Schwankung Accelerometer ueber alle 3 Achsen
        om_betrag = sqrt(om(bereich,1).^2 + om(bereich,2).^2 + om(bereich,3).^2);   % Betrag der Drehrate
        still = a_std < schwelle_a & mean(om_betrag) < schwelle_g;          % Stillstand: ruhig und keine Drehung

        %% 1. Prediction
        % 1.1 Messwerte um die Biase korrigieren
        f_korr  = f(n-1,:)'  - b_a;         % spezifische Kraft ohne Bias (Sensorsystem)
        om_korr = om(n-1,:)' - b_g;         % Drehrate ohne Bias (Sensorsystem)

        % 1.2 Ins Weltsystem drehen und Schwerkraft abziehen
        a_W = R * f_korr - [0; 0; g0];      % echte Beschleunigung im Weltsystem

        % 1.3 F und Q aufstellen (mit dem alten R)
        dR = drehmatrix(om_korr * dt);      % Drehung in diesem Zeitschritt
        f_kreuz = [  0          -f_korr(3)   f_korr(2);     % Kreuzprodukt-Matrix von f_korr
                   f_korr(3)    0           -f_korr(1);
                  -f_korr(2)    f_korr(1)    0        ];
        F = I15;                            % Startpunkt: jeder Fehler bleibt erhalten
        F(1:3,   4:6)   = I3 * dt;          % Geschwindigkeitsfehler -> Positionsfehler
        F(4:6,   7:9)   = -R * f_kreuz * dt;% Lagefehler -> Geschwindigkeitsfehler (Schwerkraft falsch abgezogen)
        F(4:6,  10:12)  = -R * dt;          % Accelerometer-Bias -> Geschwindigkeitsfehler
        F(7:9,   7:9)   = dR';              % Lagefehler dreht sich mit
        F(7:9,  13:15)  = -I3 * dt;         % Gyro-Bias -> Lagefehler
        Q = diag([0 0 0, ...                            % Position: kein direktes Rauschen
                  sigma_a^2  * dt^2 * [1 1 1], ...      % Rauschen Accelerometer -> Geschwindigkeit
                  sigma_g^2  * dt^2 * [1 1 1], ...      % Rauschen Gyro -> Lage
                  sigma_ba^2 * dt   * [1 1 1], ...      % Drift Accelerometer-Bias
                  sigma_bg^2 * dt   * [1 1 1]]);        % Drift Gyro-Bias

        % 1.4 Nominalzustand extrapolieren
        p = p + v * dt + 0.5 * a_W * dt^2;  % Position
        v = v + a_W * dt;                   % Geschwindigkeit
        R = R * dR;                         % Lage

        % 1.5 Kovarianz extrapolieren
        P = F * P * F' + Q;

        % für RTS merken
        F_seg(:,:,i)     = F;               % F dieses Schritts
        P_vor_seg(:,:,i) = P;               % P vor dem Update
        dx_seg(:,i)      = zeros(15,1);     % noch keine Korrektur

        %% 2. Update (Stillstand -> ZUPT, sonst neue GPS-Geschwindigkeit)
        gps_ok = ~still && gps_neu && v_gps > v_min_gps && norm(v(1:2)) > 0.05;  % GPS als Referenzmessung nutzbar?
        gps_neu = false;                                % GPS-Wert ist verbraucht
        if still || gps_ok
            if still                                    % Referenzmessung Stillstand
                y = [0; 0; 0] - v;                      % Innovation: 0 - Geschwindigkeit aus dem Nominalzustand
                H_akt = H;  R_akt = R_z;                % Messmodell ZUPT
            else                                        % Referenzmessung GPS (Betrag)
                v_h = norm(v(1:2));                     % Betrag der horizontalen Geschwindigkeit aus dem Nominalzustand
                y = v_gps - v_h;                        % Innovation: GPS-Betrag - Betrag aus dem Nominalzustand
                H_akt = [0 0 0 v(1)/v_h v(2)/v_h 0 zeros(1,9)];   % waehlt aus dem Fehlerzustand den Geschwindigkeitsfehler in Bewegungsrichtung
                R_akt = sigma_gps^2;                    % Messrauschen GPS
            end
            K = P * H_akt' / (H_akt * P * H_akt' + R_akt);   % Kalman-Gain
            delta_x = K * y;                            % Fehlerzustand schaetzen (15x1)
            P = (I15 - K * H_akt) * P;                  % Kovarianz des Fehlerzustands aktualisieren
            dx_seg(:,i) = delta_x;                      % Korrektur für RTS merken

            %% 3. Injection
            p   = p   + delta_x(1:3);               % Position korrigieren
            v   = v   + delta_x(4:6);               % Geschwindigkeit korrigieren
            R   = R   * drehmatrix(delta_x(7:9));   % Lage korrigieren (drehen statt addieren)
            b_a = b_a + delta_x(10:12);             % Accelerometer-Bias korrigieren
            b_g = b_g + delta_x(13:15);             % Gyro-Bias korrigieren

            %% 4. Reset
            delta_x = zeros(15,1);                  % Fehler ist uebernommen
        end

        P_nach_seg(:,:,i) = P;                      % P nach dem Update für RTS merken
        pos(n,:) = p';                            % Position merken
        pos_rts(n,:) = p';                          % vorerst ungeglättet, wird bei der Glättung überschrieben

        %% 5. RTS-Glättung (abschnittsweise, nach jeder Bewegung)
        if still
            ruhe = ruhe + 1;                        % Stillstands-Schritte zählen
        else
            ruhe = 0;                               % Zähler zurücksetzen
            bewegung = true;                        % in diesem Abschnitt gab es Bewegung
        end
        if bewegung && ruhe >= n_ruhe               % Bewegung vorbei und lange genug still
            ds = zeros(15,1);                       % Glättungs-Korrektur am Abschnittsende = 0
            for j = i-1 : -1 : 1                    % rückwärts durch den Abschnitt
                C = P_nach_seg(:,:,j) * F_seg(:,:,j+1)' / P_vor_seg(:,:,j+1);   % RTS-Gain
                ds = C * (ds + dx_seg(:,j+1));      % Glättungs-Korrektur für Schritt j
                pos_rts(seg_start+j-1,:) = pos(seg_start+j-1,:) + ds(1:3)';   % geglättete Position
            end
            bewegung = false;                       % Abschnitt erledigt
        end
        if ~bewegung && still                       % in Ruhe ohne Bewegung: Abschnitt beginnt am aktuellen Schritt
            P_nach_seg(:,:,1) = P;                  % Startwert des neuen Abschnitts
            seg_start = n;                          % Abschnittsbeginn verschieben
        end
    end

    %% Plot live (hoechstens 10x pro Sekunde aktualisieren)
    if init && toc(t_plot) > 0.1
        set(h_bahn,  "XData", pos(1:n,1),     "YData", pos(1:n,2));       % Trajektorie ESKF
        set(h_rts,   "XData", pos_rts(1:n,1), "YData", pos_rts(1:n,2));   % Trajektorie ESKF + RTS
        set(h_punkt, "XData", pos(n,1),       "YData", pos(n,2));         % aktuelle Position
        drawnow limitrate;
        t_plot = tic;
    end
end

%% Aufraeumen
fclose(fid);                                        % Log-Datei schliessen
clear tc;                                           % Verbindung trennen
disp("Gespeichert: " + log_name);

%% Plot
figure("Name", log_name); hold on; grid on; axis equal;
plot(pos(1:n,1), pos(1:n,2), "Color", [0.7 0.7 0.7]);                          % Trajektorie ESKF
plot(pos_rts(1:n,1), pos_rts(1:n,2), "k", "LineWidth", 1.5);% Trajektorie ESKF + RTS
plot(0, 0, "k+");                                           % Start
plot(pos(n,1), pos(n,2), "ro");                             % Ende
xlabel("x in m"); ylabel("y in m"); title("ESKF");
legend("ESKF", "ESKF + RTS", "Start", "Ende");
fprintf("Endabstand ESKF:       %.2f m\n", norm(pos(n,1:2)));
fprintf("Endabstand ESKF + RTS: %.2f m\n", norm(pos_rts(n,1:2)));
fprintf("Geschaetzter Accelerometer-Bias: [%.3f %.3f %.3f] m/s^2\n", b_a);

%% Hilfsfunktionen
% aus Drehwinkel-Vektor (3 Werte) Drehmatrix
function R = drehmatrix(phi)
    w = norm(phi);                      % Drehwinkel in rad (Laenge von phi)
    if w < 1e-12                        % praktisch keine Drehung
        R = diag([1 1 1]);              % Einheitsmatrix
        return;
    end
    achse = phi /w;         % Drehachse (Länge 1)
    K = [ 0 -achse(3) achse(2);     % Kreuzprodukt-Matrix der Drehachse
            achse(3) 0 -achse(1);
            -achse(2) achse(1) 0];
    R = diag([1 1 1]) + sin(w)*K + (1 - cos(w))*K*K;
end