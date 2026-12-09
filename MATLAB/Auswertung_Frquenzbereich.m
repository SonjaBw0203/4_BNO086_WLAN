%% FFT und Welch fuer alle drei Achsen
 %clear; clc; 
 %close all;
k    = 1;          % Sensor (1-4)
fs   = 100;        % Abtastrate in Hz
nfft = 4096/8;       % Abschnittslaenge fuer Welch (41 s)
achsen = ["a_x" "a_y" "a_z"];                                    % NEU: Achsennamen

% --- Einlesen ---
[datei, pfad] = uigetfile("*.log", "Messung auswaehlen");        % Datei waehlen
txt = strtrim(readlines(fullfile(pfad, datei)));                 % Datei einlesen
txt = txt(count(txt, "|") == 3 & count(txt, " ") == 16);         % nur vollstaendige Datenzeilen
d = str2double(split(replace(txt, "|", " ")));                   % in Zahlen umwandeln
d = d(all(~isnan(d), 2), :);                                     % fehlerhafte Zeilen entfernen
S = d(d(:, 1) == k, :);                                          % nur Sensor k
t = (S(:, 2) - S(1, 2)) * 1e-6;                                  % Zeit in s ab 0
tg = (0 : 1/fs : t(end))';                                       % gleichmaessiges Zeitraster

for i = 1:3                                                      % NEU: Schleife ueber x, y, z
    ag = interp1(t, S(:, 2 + i), tg, "linear");                  % Achse i auf das Raster interpolieren
    ag = ag - mean(ag);                                          % Offset entfernen

    % --- FFT als Dichte ---
    N = numel(ag);                                               % Anzahl Werte
    Y = fft(ag);                                                 % FFT
    P_fft = abs(Y(1 : floor(N/2) + 1)).^2 / (fs * N);            % Leistungsdichte
    P_fft(2:end-1) = 2 * P_fft(2:end-1);                         % einseitig
    f = (0 : floor(N/2))' * fs / N;                              % Frequenzen

    % --- Welch ---
    [P_w, f_w] = welch(ag, nfft, fs);                            % gemitteltes Spektrum

    % --- Darstellen ---
    figure("Name", achsen(i));                                   % NEU: je Achse eine Figure
    loglog(f, sqrt(P_fft), "Color", [0.75 0.75 0.75]); hold on; grid on;
    loglog(f_w, sqrt(P_w), "b", "LineWidth", 1.5);
    xlabel("f in Hz"); ylabel(achsen(i) + " in (m/s^2)/\surdHz");  % NEU: Achse im Label
    legend("FFT (ein Abschnitt)", "Welch (gemittelt)");
    title(datei + " | Sensor " + k + ", " + achsen(i), "Interpreter", "none");

        % NEU: dieselben Kurven mit linearen Achsen
    figure("Name", achsen(i) + " linear");                       % NEU: eigene Figure
    plot(f, sqrt(P_fft), "Color", [0.75 0.75 0.75]); hold on; grid on;   % NEU: FFT (grau), lineare Achsen
    plot(f_w, sqrt(P_w), "b", "LineWidth", 1.5);                 % NEU: Welch (blau)
    xlabel("f in Hz"); ylabel(achsen(i) + " in (m/s^2)/\surdHz");
    legend("FFT (ein Abschnitt)", "Welch (gemittelt)");
    title(datei + " | Sensor " + k + ", " + achsen(i) + " (linear)", "Interpreter", "none");
    xlim([0 fs/2]);                                              % NEU: 0 bis 50 Hz

    df = f_w(2) - f_w(1);                                        % Frequenzabstand
    fprintf("%s: Std Zeitbereich %.4f | aus Welch %.4f m/s^2\n", achsen(i), std(ag), sqrt(sum(P_w) * df));  % Kontrolle
end

%% Hilfsfunktion: Welch-Verfahren
function [P, f] = welch(x, nfft, fs)
    w = 0.5 * (1 - cos(2*pi*(0:nfft-1)' / nfft));   % Hann-Fenster
    U = sum(w.^2);                                  % Energie des Fensters
    starts = 1 : nfft/2 : numel(x) - nfft + 1;      % Startpunkte der Abschnitte (50 % Ueberlappung)
    P = zeros(nfft/2 + 1, 1);                       % Summe der Spektren
    for s = starts
        Y = fft(x(s : s + nfft - 1) .* w);          % Abschnitt fenstern und FFT
        P = P + abs(Y(1 : nfft/2 + 1)).^2;          % Leistung aufsummieren
    end
    P = P / (numel(starts) * fs * U);               % mitteln und skalieren
    P(2:end-1) = 2 * P(2:end-1);                    % einseitig
    f = (0 : nfft/2)' * fs / nfft;                  % Frequenzen
end