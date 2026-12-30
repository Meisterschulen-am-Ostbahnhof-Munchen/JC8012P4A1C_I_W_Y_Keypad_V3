# JC8012P4A1C_I_W_Y – Testprogramm Tastatur V3

ESP-IDF-Testprogramm für die 12-Tasten-Tastatur V3 am **Guition JC8012P4A1C_I_W_Y**
(ESP32-P4), angeschlossen an FPC3. Es prüft die Tastenmatrix und die LED-Kette, als
Vorstufe für die Tasten in
[espVT](https://github.com/Meisterschulen-am-Ostbahnhof-Munchen/espVT).

## Tastenmatrix

| Signal | GPIO (Platine ALT) | GPIO (Platine NEU) |
|---|---|---|
| OUT0 / OUT1 / OUT2 (nacheinander HIGH) | 45 / 46 / 47 | 2 / 46 / 47 |
| IN0 / IN1 / IN2 / IN3 (Pull-down, Schmitt-Trigger an) | 5 / 4 / 3 / 48 | 5 / 4 / 3 / 48 |
| LED-Daten | 2 | 45 |

Die Platine wählt man im menuconfig („Keypad V3 test“). Die GPIO-Bank 39–48 wird vom
**LDO-Kanal 4** versorgt, der nach dem Reset aus ist: Das Programm schaltet ihn auf 3,3 V.

Belegung (OUT × IN): `{F7, F1, F8, F2}`, `{F9, F3, F10, F4}`, `{F11, F5, F12, F6}`.
F7–F12 ist die innere Spalte am Display, F1–F6 die äußere, jeweils von oben nach unten.

Abfrage alle 2 ms, 20 µs Wartezeit nach dem Umschalten, eine Taste wechselt erst nach
3 gleichen Abfragen. Das Display zeigt jede Taste an ihrem Platz: grau = noch nicht
gedrückt, grün = getestet, gelb = gerade gedrückt, dazu Anzahl der Drücke und Prellen.

## LED-Kette

12 × Würth WL-ICLED 1312121320437 (2121, 48 Bit, je Farbe Gain + 12 Bit PWM) an den
Tasten und 6 × WL-ICLED 1313210530000 (Side View, 24 Bit) in der Mitte. Gesendet wird
mit dem RMT (DMA, 0,05 µs Auflösung), jeder Rahmen ist ein einziger Sendevorgang.

**Befund mit Oszilloskop:** Die 2121 geben ein 1-Bit nur mit ca. 0,60 µs HIGH weiter
(von der P4 kommen 0,90 µs). Die Side Views brauchen mindestens 0,75 µs. Hängen sie
hinter den 2121 (Verdrahtung SERIELL), zeigen sie zufällige Farbfehler.

**Lösung C (Verdrahtung PARALLEL, Standard):** Die Side Views hängen an derselben
Datenleitung wie die erste 2121. Rahmen:

1. Side Views, 6 × 24 Bit
2. 100 µs LOW (die 2121 setzen zurück, die Side Views noch nicht)
3. LED 1–3 mit ihren Werten, 3 × 48 Bit (sonst blitzen F7–F9 kurz in den Side-View-Daten auf)
4. 100 µs LOW
5. alle 12 Tasten-LEDs, 12 × 48 Bit
6. 300 µs LOW

Gemessenes Fenster für die Pause: 50–160 µs (bei 40 µs setzt die erste 2121 nicht
zurück, bei 200 µs setzen die hinteren Side Views schon zurück).

Tasten im LED-Test: F1 Lauflicht, F2/F3/F4 rot/grün/blau, F5 Strommessung in 19 Schritten (jede Farbe einzeln: 2121 bei PWM 256 mit
Gain 0/1/7/15, danach Side Views mit 16 und 32 von 255, zuletzt alle 18 voll weiß
bei Gain 7, ca. 0,45 A), F6 nur
Mitte, F7/F9 Pause −/+, F8 C-Test (Mitte rot, Tasten grün), F10/F11 Helligkeit −/+,
F12 aus, F12 bei „aus“ wechselt zwischen 3- und 2-stufigem Rahmen.

**Nachtmodus (F8):** alle 18 weiß, F10/F11 stellen die Tasten-LEDs (Gain 0, PWM 1–256),
F7/F9 die Side Views (1–16 von 255). Im dunklen Raum geprüft: Auch die kleinsten Stufen
(Gain 0 mit PWM 1–2, Side View 1) leuchten bei allen LEDs gleichmäßig.

**Strom an J2** (Nennstrom 1 A), gemessen: Ruhestrom 6,5 mA; 2121 pro Farbe bei voller
PWM etwa 1,2 mA × (Gain + 1) plus ca. 1 mA Grundlast pro leuchtender Farbe; Side View
ca. 4,9 mA pro Farbe bei 255. Alle 18 voll weiß bei Gain 7: 0,49 A (Gain 15 hochgerechnet
ca. 0,85 A).

Die Helligkeit ist für den Test begrenzt (2121 PWM ≤ 256/4095, Side View ≤ 16/255),
weil Stecker J2 und Kabel noch nicht für den vollen Strom geprüft sind.

## Bauen

```sh
idf.py set-target esp32p4   # einmalig
idf.py menuconfig           # Platine ALT/NEU, Verdrahtung
idf.py -p /dev/ttyUSB0 flash monitor
```

ESP-IDF 6.1. Lizenz: Apache-2.0.
