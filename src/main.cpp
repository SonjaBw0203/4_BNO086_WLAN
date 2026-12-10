// Vier BNO086 ueber SPI, zwei GPS ueber UART, Ausgabe per WLAN
// Zeile (22 Werte): s | tA lin | tG gyro | tQ quat | tR acc | tGrav grav
#include <Arduino.h>
#include <BNO08x_A.h> // Treiber-Kopie für Sensor 1
#include <BNO08x_B.h> // Treiber-Kopie für Sensor 2
#include <BNO08x_C.h> // Treiber-Kopie für Sensor 3
#include <BNO08x_D.h> // Treiber-Kopie für Sensor 4
#include <WiFi.h>
#include "freertos/ringbuf.h" // Ringpuffer zwischen den beiden Kernen (Kern 1 schreibt, Kern 0 liest)

// sh2-Funktionen der vier Treiber-Kopien bekannt machen (Kalibrierung)
extern "C" {
  int bnoA_sh2_setCalConfig(uint8_t sensors); //int bnoA_sh2_clearDcdAndReset(void); // Sensor 1
  int bnoB_sh2_setCalConfig(uint8_t sensors); // int bnoB_sh2_clearDcdAndReset(void); // Sensor 2
  int bnoC_sh2_setCalConfig(uint8_t sensors); //int bnoC_sh2_clearDcdAndReset(void); // Sensor 3
  int bnoD_sh2_setCalConfig(uint8_t sensors); // int bnoD_sh2_clearDcdAndReset(void); // Sensor 4

  // gelernte Kalibrierung speichern
  int bnoA_sh2_saveDcdNow(void);
  int bnoB_sh2_saveDcdNow(void);   
  int bnoC_sh2_saveDcdNow(void); 
  int bnoD_sh2_saveDcdNow(void);  

  int bnoA_sh2_setDcdAutoSave(bool enabled); int bnoB_sh2_setDcdAutoSave(bool enabled);   // automatisches Speichern der Kalibrierung
  int bnoC_sh2_setDcdAutoSave(bool enabled); int bnoD_sh2_setDcdAutoSave(bool enabled);
  
  int bnoA_sh2_devReset(void); int bnoB_sh2_devReset(void);   // Sensor neu starten (Kalibrierung bleibt erhalten)
int bnoC_sh2_devReset(void); int bnoD_sh2_devReset(void);

  //TEST:
    int bnoA_sh2_getCalConfig(uint8_t *pSensors);  // Kalibrier-Einstellung von Sensor 1 auslesen
}

// Dynamische Eigenkalibrierung: im Normalbetrieb nur Gyro, im Kalibriermodus alle
const uint8_t KALI_NORMAL = SH2_CAL_GYRO;                                 // Messbetrieb: nur Gyro-Offset nachfuehren
const uint8_t KALI_VOLL   = (SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG); // Kalibriermodus: alles lernen
uint8_t KALI = KALI_NORMAL;                                               // aktuelle Einstellung (nach dem Einschalten: Normalbetrieb)

// Pinbelegung: Chip-Select und Interrupt-Leitung je Sensor
#define CS_1 10
#define INT_1 1
#define CS_2 42
#define INT_2 21
#define CS_3 4
#define INT_3 41
#define CS_4 5
#define INT_4 39

// Pinbelegung GPS
#define GPS1_RX 18
#define GPS1_TX 17
#define GPS2_RX 16
#define GPS2_TX 15

HardwareSerial gps1(1); // GPS 1 auf UART 1
HardwareSerial gps2(2); // GPS 2 auf UART 2

char gpsZeile[2][128]; // je GPS ein Puffer f+r die aktuelle NMEA-Zeile
uint8_t gpsLaenge[2] = {0, 0}; // wie viele Zeichen schon im Puffer stehen

void gpsStarten(HardwareSerial &g, int rx, int tx)
{
  g.setRxBufferSize(1024); // großer Empfangspuffer
  g.begin(9600, SERIAL_8N1, rx, tx); // GPS auf 9600 Baud starten (Werkseinstellung)
  delay(100);   // Modul hochfahren lassen
  g.print("$PMTK251,115200*1F\r\n"); // GPS auf 115200 Baud umstellen
  delay(100);   // Umstellung abwarten
  g.end(); // UART schließen
  g.begin(115200, SERIAL_8N1, rx, tx); // GPS auf 115200 Baud starten
  delay(100);  
  g.print("$PMTK314,0,1,0,1,0,5,0,0,0,0,0,0,0,0,0,0,0,0,0*2D\r\n"); // GGA, RMC jede Messung, GSV jede 5. Messung  
  delay(50);
  g.print("$PMTK220,100*2F\r\n"); // 10 Hz Ausgabe
  delay(50);
  g.print("$PMTK386,0*23\r\n"); // static Navigation aus (kleine v nicht auf 0)
}

// Zeichen von einem GPS einsammeln, gibt true zurück, wenn eine Zeile komplett ist
bool gpsLesen(HardwareSerial &g, int nr)
{
  while (g.available())
  {
    char c = g.read();
    if (c == '\n') // Zeilenende
    {
      gpsZeile[nr][gpsLaenge[nr]] = 0; // String terminieren
      gpsLaenge[nr] = 0; // Puffer zurücksetzen
      return true; // Zeile fertig
    }
    else if (c != '\r' && gpsLaenge[nr] < sizeof(gpsZeile[nr]) - 1) // kein Wagenrücklauf und noch Platz im Puffer
    {
      gpsZeile[nr][gpsLaenge[nr]++] = c; // Zeichen in Puffer legen
    }
  }
  return false; // keine Zeile fertig
}

BNO08x_A bno1(2);   // RST Sensor 1
BNO08x_B bno2(47);  // RST Sensor 2
BNO08x_C bno3(40);  // RST Sensor 3
BNO08x_D bno4(6);  // RST Sensor 4    

sh2_SensorValue_t w;  // Zwischenpuffer für ein empfangenes Sensor-Event 
float r[4][3]; // Rohbeschleunigung MIT Schwerkraft je Sensor [Sensor][Achse]
float grav[4][3]; // geschätzte Schwerkraft je Sensor 
float a[4][3], g[4][3], q[4][4]; //a=Beschl., g=Gyro, q=Quaternion, letzte Messwerte je Sensor speichern [Sensor][Achse]
unsigned long tA[4], tG[4], tQ[4], tR[4], tGrav[4];  // Zeitstempel der letzten Werte je Sensor speichern [Sensor]

WiFiServer server(5000);  // TCP-Server auf Port 5000 
WiFiClient client;        // aktuell verbundenen PC-Client (wird nur von Kern 0 benutzt)

RingbufHandle_t ring;   // Ringpuffer für fertige Zeilen (Kern 1 schreibt, Kern 0 liest)
volatile unsigned long verloren = 0;  // Anzahl der verlorenen Zeilen, wenn Ringpuffer voll war

// Rohwerte eines Sensors zu einem Zeitpunkt (Kern 1 legt sie ab, Kern 0 macht Text daraus)
struct Messung {
  uint8_t s;                         // Sensor 0-3
  uint32_t tA, tG, tQ, tR, tGrav;    // Zeitstempel
  float a[3], g[3], q[4];            // Beschleunigung, Drehrate, Quaternion
  float r[3];                         // Rohbeschleunigung MIT Schwerkraft
  float grav[3];                      // geschätzte Schwerkraft
};

// aktivieren der drei benötigten Reports eines Sensors
// Intervall 1000 mikro Sekunden = 100 Hz
// Delays geben dem Sensor Zeit, jeden Befehl zu verarbeiten.
template <class B> void reportsAn(B &b) {
  //b.enableReport(SH2_LINEAR_ACCELERATION, 20000);  delay(100);
 // b.enableReport(SH2_GYROSCOPE_CALIBRATED, 20000); delay(100);
    b.enableReport(SH2_GYROSCOPE_UNCALIBRATED, 20000); delay(100);
    

  b.enableReport(SH2_GAME_ROTATION_VECTOR, 20000); delay(100);
  b.enableReport(SH2_ACCELEROMETER, 20000); delay(100);
  b.enableReport(SH2_GRAVITY, 20000); delay(100);
}

// Sortieren den empfangenen Datenpakets (w) an die richtige Stelle:
// w.sensorId gibt an, um welchen Sensorwert es sich handelt (Beschl., Gyro, Quaternion)
// dann in a, g oder q speichern, Zeitstempel in tA, tG oder tQ
// s gibt an , von welchem Sensor die Daten stammen (0 = bno1 oder 1 = bno2)
// Rückgabe true nur bei neuer Beschleunigung -> löst eine Ausgabezeile aus
bool merke(int s) {
  unsigned long t = micros();
  auto &u = w.un;
  switch (w.sensorId) {
    case SH2_ACCELEROMETER:
      tR[s] = t; r[s][0] = u.accelerometer.x; r[s][1] = u.accelerometer.y; r[s][2] = u.accelerometer.z;
      return true;
      case SH2_GRAVITY:
      tGrav[s] = t; grav[s][0] = u.gravity.x; grav[s][1] = u.gravity.y; grav[s][2] = u.gravity.z;
      break;
    // case SH2_LINEAR_ACCELERATION:
    //   tA[s] = t; a[s][0] = u.linearAcceleration.x; a[s][1] = u.linearAcceleration.y; a[s][2] = u.linearAcceleration.z;
    //   return true;
    // case SH2_GYROSCOPE_CALIBRATED:
    //   tG[s] = t; g[s][0] = u.gyroscope.x; g[s][1] = u.gyroscope.y; g[s][2] = u.gyroscope.z;
    //   break;
      
          case SH2_GYROSCOPE_UNCALIBRATED:
      tG[s] = t; g[s][0] = u.gyroscopeUncal.x; g[s][1] = u.gyroscopeUncal.y; g[s][2] = u.gyroscopeUncal.z;
      break;
    case SH2_GAME_ROTATION_VECTOR:
      tQ[s] = t; q[s][0] = u.gameRotationVector.real; q[s][1] = u.gameRotationVector.i;
      q[s][2] = u.gameRotationVector.j; q[s][3] = u.gameRotationVector.k;
      break;
  }
  return false;
}

// Rohwerte von Sensor s in den Ringpuffer legen (wartet nie)
// Umwandlung in Text passiert erst auf Kern 0
void zeile(int s)
{
  Messung m;
  m.s = s; m.tA = tA[s]; m.tG = tG[s]; m.tQ = tQ[s] ; m.tR = tR[s]; m.tGrav = tGrav[s];
  memcpy(m.a, a[s], sizeof(m.a));
  memcpy(m.g, g[s], sizeof(m.g));
  memcpy(m.q, q[s], sizeof(m.q));
  memcpy(m.r, r[s], sizeof(m.r));
  memcpy(m.grav, grav[s], sizeof(m.grav));
  if (xRingbufferSend(ring, &m, sizeof(m), 0) != pdTRUE) verloren++;  // Puffer voll -> zaehlen statt warten
}

// Sende-Task läuft dauerhaft auf Kern 0
// holt Rohwerte aus dem Ringpuffer, macht daraus Textzeilen und schickt sie über WLAN
void sendeTask(void *)
{
  static char puffer[2048]; // 2048 Byte Puffer für eine Zeile
  int pn = 0; // aktuelle Position im Puffer (Anzahl Zeichen im Puffer)
  unsigned long tSenden = 0, tAus = 0;
  while (true)
  {
    // GPS-Zeilen einsammeln und an den Sendepuffer anhaengen
    for (int nr = 0; nr < 2; nr++) {                                // beide GPS-Module
      HardwareSerial &gps = (nr == 0) ? gps1 : gps2;                // Name gps statt g (g ist schon das Gyro-Array)
      if (gpsLesen(gps, nr)) {                                      // neue NMEA-Zeile komplett?
        pn += snprintf(puffer + pn, sizeof(puffer) - pn,            // an Puffer anhaengen statt direkt senden
                       "G%d %lu %s\n", nr + 1, micros(), gpsZeile[nr]);   // Zeit mit micros() wie bei den BNOs
      }
    }
    // neuen Client annehmen, alte Verbindung dabei trennen
    WiFiClient neuer = server.available();
    if (neuer)
    {
      client.stop();
      client = neuer;
      client.setNoDelay(true);
    }

    // bis zu 1460 Byte aus dem Ringpuffer holen (wartet max 10 ms falls leer)
    size_t len;
    Messung *m = (Messung *)xRingbufferReceive(ring, &len, pdMS_TO_TICKS(10));
    if (m)
    {
      // Rohwerte in Textzeile umwandeln
      pn += snprintf(puffer + pn, sizeof(puffer) - pn,
                     "%d | %lu %.4f %.4f %.4f | %lu %.4f %.4f %.4f %.4f | %lu %.4f %.4f %.4f | %lu %.4f %.4f %.4f\n",
                     m->s + 1, 
                    //  (unsigned long)m->tA, m->a[0], m->a[1], m->a[2],
                     (unsigned long)m->tG, m->g[0], m->g[1], m->g[2],
                     (unsigned long)m->tQ, m->q[0], m->q[1], m->q[2], m->q[3],
                     (unsigned long)m->tR,m->r[0],m->r[1], m->r[2], 
                     (unsigned long)m->tGrav, m->grav[0], m->grav[1], m->grav[2]);
      vRingbufferReturnItem(ring, m); //Platz im Ringpuffer wieder freigeben
    }

    // gesammelte Zeilen senden: alle 10 ms oder wenn der Puffer fast voll ist
    if (pn > 0 && (pn > 1300 || millis() - tSenden >= 10))
    {
      if (client.connected()) client.write((uint8_t *)puffer, pn);
      pn = 0;
      tSenden = millis();
    }

    // einmal pro Sekunden melden, falls Zeit verloren wurde, weil Ringpuffer voll war
    if (millis() - tAus >= 1000)
    {
      if (verloren > 0)
      {
        Serial.printf("Ringpuffer voll, %lu Zeilen verloren\n", verloren);
        verloren = 0;
      }
      tAus = millis();
    }
  }
}

void setup() {
  // ESP32 spannt sein eigenes WLAN auf, der PC verbindet sich damit und kann die Daten empfangen
  WiFi.softAP("ESP32S3_BNO", "12345678"); //Passwort
  server.begin();

  Serial.begin(921600); // für USB hohe Baudrate, damit 100 Hz Zeilen sicher durchpassen
  
  ring = xRingbufferCreate(131072, RINGBUF_TYPE_NOSPLIT);  // 128 kBRingpuffer anlegen (Kern 1 schreibt, Kern 0 liest )

  gpsStarten(gps1, GPS1_RX, GPS1_TX); // GPS 1 starten
  gpsStarten(gps2, GPS2_RX, GPS2_TX); // GPS 2 starten

  // alle CS-Leitungen inaktiv (HIGH), damit sich die Sensoren beim STart nicht gegenseitig stören
  pinMode(CS_1, OUTPUT); digitalWrite(CS_1, HIGH);
  pinMode(CS_2, OUTPUT); digitalWrite(CS_2, HIGH);
  pinMode(CS_3, OUTPUT); digitalWrite(CS_3, HIGH);
  pinMode(CS_4, OUTPUT); digitalWrite(CS_4, HIGH);
  delay(2000);

  // Beide Sensoren über SPI initialisieren, falls einer nicht gefunden wird, Programm anhalten
  if (!bno1.begin_SPI(CS_1, INT_1)) 
    { 
      Serial.println("Sensor 1 nicht gefunden"); 
    }

  if (!bno2.begin_SPI(CS_2, INT_2)) 
    {
    Serial.println("Sensor 2 nicht gefunden");
    } 

  if (!bno3.begin_SPI(CS_3, INT_3)) 
    { 
      Serial.println("Sensor 3 nicht gefunden"); 
    }
    
  if (!bno4.begin_SPI(CS_4, INT_4)) 
    { 
      Serial.println("Sensor 4 nicht gefunden"); 
    }

      // Ablageort fuer Messwerte im Treiber setzen, bevor Daten ankommen koennen (sonst Absturz durch NULL-Zeiger)
    bno1.getSensorEvent(&w); bno2.getSensorEvent(&w); bno3.getSensorEvent(&w); bno4.getSensorEvent(&w);

    bnoA_sh2_devReset(); bnoB_sh2_devReset(); bnoC_sh2_devReset(); bnoD_sh2_devReset();  // Sensoren neu starten, gespeicherte Kalibrierung wird geladen
    //bnoA_sh2_clearDcdAndReset(); bnoB_sh2_clearDcdAndReset(); bnoC_sh2_clearDcdAndReset(); bnoD_sh2_clearDcdAndReset(); // gelernte Offsets löschen

    // Sende-Task auf Kern 0 starten (Funktion, Name, Stackgroesse, Parameter, Prioritaet, Handle, Kern)
    xTaskCreatePinnedToCore(sendeTask, "senden", 4096, NULL, 1, NULL, 0);
  }

void loop() {
  // Nach einem Sensor Reset sind alle Reports aus -> neu aktivieren 
  if (bno1.wasReset()) 
  {
    reportsAn(bno1);
    delay(100);
    bnoA_sh2_setCalConfig(KALI);
    bnoA_sh2_setDcdAutoSave(false);   // nicht automatisch speichern, nur noch mit 's'

    //TEST:
    uint8_t c; bnoA_sh2_getCalConfig(&c); Serial.printf("Kali S1: %u\n", c); // Kontrolle
  }

  if (bno2.wasReset()) 
  {
    reportsAn(bno2);
    delay(100);
    bnoB_sh2_setCalConfig(KALI);
    bnoB_sh2_setDcdAutoSave(false);   // nicht automatisch speichern, nur noch mit 's'
  }
  if (bno3.wasReset()) 
  {
    reportsAn(bno3);
    delay(100);
    bnoC_sh2_setCalConfig(KALI);
    bnoC_sh2_setDcdAutoSave(false);   // nicht automatisch speichern, nur noch mit 's'
  }
  if (bno4.wasReset()) 
  {
    reportsAn(bno4);
    delay(100);
    bnoD_sh2_setCalConfig(KALI);
    bnoD_sh2_setDcdAutoSave(false);   // nicht automatisch speichern, nur noch mit 's'
  }

    // Befehle aus dem seriellen Monitor: 'k' = Kalibriermodus starten, 's' = speichern und zurueck in den Normalbetrieb
  if (Serial.available())
  {
    char befehl = Serial.read();                                          // empfangenes Zeichen lesen
    if (befehl == 'k')                                                    // Kalibriermodus starten
    {
      KALI = KALI_VOLL;                                                   // Accelerometer, Gyro und Magnetometer duerfen lernen
      bnoA_sh2_setCalConfig(KALI); bnoB_sh2_setCalConfig(KALI); bnoC_sh2_setCalConfig(KALI); bnoD_sh2_setCalConfig(KALI);
      Serial.println("Kalibriermodus: Geraet in 6 Lagen ruhig hinlegen, dann 's' senden");
    }
    if (befehl == 's')                                                    // speichern und zurueck in den Normalbetrieb
    {
      bnoA_sh2_saveDcdNow(); bnoB_sh2_saveDcdNow(); bnoC_sh2_saveDcdNow(); bnoD_sh2_saveDcdNow();  // gelernte Offsets in den Flash schreiben
      KALI = KALI_NORMAL;                                                 // ab jetzt nur noch Gyro nachfuehren
      bnoA_sh2_setCalConfig(KALI); bnoB_sh2_setCalConfig(KALI); bnoC_sh2_setCalConfig(KALI); bnoD_sh2_setCalConfig(KALI);
      Serial.println("Kalibrierung gespeichert, Normalbetrieb");
    }
  }


  // INT = LOW bedeutet, dass ein Sensor neue Daten hat -> diese abholen und merken
  //  bei neuer Beschleunigung sofort eine Zeile fuer diesen Sensor schreiben
  while (digitalRead(INT_1) == LOW && bno1.getSensorEvent(&w)) if (merke(0)) zeile(0);
  while (digitalRead(INT_2) == LOW && bno2.getSensorEvent(&w)) if (merke(1)) zeile(1);
  while (digitalRead(INT_3) == LOW && bno3.getSensorEvent(&w)) if (merke(2)) zeile(2);
  while (digitalRead(INT_4) == LOW && bno4.getSensorEvent(&w)) if (merke(3)) zeile(3);

}
