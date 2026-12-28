# PresenceKLD7

> Dieses Projekt wurde mit Unterstützung von Claude (Anthropic) angefertigt.

Personenerkennung an einer Einfahrt mit dem Doppler-Radar RFbeam K-LD7, ESPHome und Home Assistant. Personen auf der Einfahrt und dem Gehweg sollen erkannt, Fahrzeuge auf der Straße davon unterschieden werden. Die Auswertung läuft vollständig auf dem ESP32.

## Sensoren in Home Assistant

| Sensor | Bedeutung | Verfahren |
|---|---|---|
| **KLD7 Person** | Person auf der eigenen Straßenseite | trainiertes Modell (Random Forest) |
| **KLD7 Fahrzeug** | schnelle Bewegung, mindestens 15 km/h | feste Regel |
| **KLD7 Person gegenüber** | Person quert auf der anderen Straßenseite | feste Regel |

`Detection`, `Filtered detection` und die Rohwerte (`Raw …`) stammen aus der älteren Auswertung. Für Automationen sind die drei Sensoren oben gedacht.

## Dateien

| Pfad | Inhalt |
|---|---|
| `presenceKLD7.yaml` | **ESPHome-Konfiguration** |
| `components/kld7/` | Radarkomponente: Treiber, Detektor (`presence_detector.h`), Modell (`presence_model.h`) |
| `test/` | Detektor auf dem PC gegen Logs prüfen (`harness.cpp`) |
| `test/analyse/` | Auswertung gegen Referenzsensoren |
| `test/train/` | Training des Personen-Modells |
| `3D/` | Gehäuse (FreeCAD, STL, 3MF, G-Code) |
| `K-LD7_Datasheet.pdf` | Datenblatt des Radars |
| `components/kld7-Old-vor-Claude/`, `components/kld6/`, `alt/` | alte Stände, nicht verwendet |
| `Blink.yaml`, `testgpio-lolin.yaml` | Testprogramme |

Zu jedem Testordner gibt es eine `LIESMICH.txt` mit den genauen Aufrufen.

## Hardware

Lolin32 Lite (ESP32) und K-LD7, montiert über dem Garagentor mit Blick quer auf Einfahrt, Gehweg und Straße.

| GPIO | Funktion |
|---|---|
| 17 / 16 | UART TX / RX zum K-LD7 (115200 Baud, gerade Parität) |
| 27, 26, 25, 33 | Schaltausgänge des K-LD7: `pdetect`, `pdirect`, `pangle`, `prange` |
| 19 | 1-Wire, Temperaturfühler |
| 22 | eingebaute LED, leuchtet ohne WLAN |

Der K-LD7 wird beim Start auf 30 m Reichweite und 50 km/h eingestellt. Antwortet er zehnmal in Folge nicht, wird er automatisch neu initialisiert.

## So arbeitet der Detektor

Das Radar liefert je Messung bis zu zwölf Einzelziele mit Abstand, Winkel, Geschwindigkeit und Signalstärke. Daraus werden Positionen berechnet (x quer, negativ = links; y vom Sensor weg). Entschieden wird einmal je Sekunde.

- **Person:** 21 Merkmale aus den letzten Sekunden, darunter die Punkte in der Personenzone (x −10 bis +3 m, y 2,5 bis 10,5 m, 0,8 bis 10 km/h). An ab Wahrscheinlichkeit 0,93, aus nach 4 s unter 0,465.
- **Fahrzeug:** an ab 8 schnellen Punkten in zwei aufeinanderfolgenden Sekunden, aus nach 2 s ohne.
- **Person gegenüber:** langsame Spur in y 12 bis 20 m, die sich in 6 s um mindestens 2 m seitlich bewegt. Unterdrückt bei Fahrzeugen und bei Bewegung auf der eigenen Seite.

Kreuzvalidierung für „Person“ mit den Logs vom 10. bis 30.11.2026: 92 % der Personen erkannt, die der Referenz-Bewegungsmelder sah, dazu 4,5 Meldungen pro Tag ohne Bestätigung durch ihn.

**Die Werte gelten nur für diesen Standort.** Bei anderer Montage oder Umgebung müssen Zonen und Regeln angepasst und das Modell neu trainiert werden.

## Installation

1. `secrets.yaml` anlegen, sie wird nicht eingecheckt. Benötigt werden die WLAN-Einträge wie in `secrets.example.yaml` aus [HolliDolli/Vorlage](https://github.com/HolliDolli/Vorlage).
2. In `presenceKLD7.yaml` unter `sun:` die Koordinaten anpassen.
3. Flashen: `esphome run presenceKLD7.yaml` (das erste Mal per USB, danach per OTA)

Zeigen linke und rechte Seite vertauscht an, `invert_angle` unter `kld7:` umstellen.

## Datenlog

Jede Messung mit mindestens einem Ziel geht als Ereignis `esphome.kld7_frame` an Home Assistant, dort schreibt eine Automation sie als `FRAM`-Zeile in eine CSV-Datei. Nötig ist `homeassistant_services: true` unter `api:`.

| Feld | Inhalt |
|---|---|
| `f` | Frame-Nummer des Sensors |
| `n` | Anzahl der Ziele |
| `t` | Ziele als `[Abstand cm, km/h, Winkel °, Stärke dB]` |
| `td`, `ts`, `ta`, `tm` | vom Sensor selbst verfolgtes Ziel, sonst leer |

Das sind viele Ereignisse. `esphome.kld7_frame` sollte in Home Assistant vom Recorder ausgeschlossen werden, sonst wächst die Datenbank stark.

## Detektor ändern

1. Wer Zone oder Merkmale in `presence_detector.h` ändert, muss das Modell neu trainieren (`test/train/`). Das Training nutzt genau diese Datei.
2. `presence_model.h` wird erzeugt und nie von Hand geändert.
3. `PERSON_ON` und `PERSON_OFF` nach der Kreuzvalidierung setzen (OFF = ON/2).
4. Vor dem Flashen mit `test/harness.cpp` gegen vorhandene Logs prüfen. Die Zeilen müssen nach Zeit sortiert sein.

## Herkunft

Die Ansteuerung des Dopplerradars stammt von [fabianonline/esphome-component-kld7](https://github.com/fabianonline/esphome-component-kld7). Dazu gab es einen Artikel in der Make, auf dem aufbauend ich weitergemacht habe. Da sich auf meine Fragen niemand gemeldet hat, habe ich die Komponente lokal im Projekt eingehängt. Dadurch ist sie leichter zu pflegen.

Falls das irgendwen stört: Bitte einfach melden.
