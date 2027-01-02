# Robotron BIC A5105 Emulator für ESP32 und Fabgl (VGA / PS/2 / SD / Audio)

Ein hardwarenaher Emulator des DDR-Bildungscomputers **Robotron BIC A5105** (K1505 / VIS / DSE K5651) für ESP32-Boards mit VGA- und PS/2-Schnittstelle (z. B. **Olimex ESP32-SBC-FabGL** oder **TTGO VGA32**).

Der Emulator bildet die Zentraleinheit, das Video-Interface-System (VIS), die Diskettenstation (DSE), den Soundgenerator sowie umfangreiche Komfortfunktionen für SD-Karten- und Disk-Image-Verwaltung in Echtzeit nach.

![Start](Screenshots/Start.jpg?raw=true)
![Start](Screenshots/Basic.jpg?raw=true)
![Start](Screenshots/SCP.jpg?raw=true)
![Start](Screenshots/KRONENT.jpg?raw=true)
![Start](Screenshots/TESTBILD.jpg?raw=true)
![Start](Screenshots/FC.jpg?raw=true)
![Start](Screenshots/grafik1.jpg?raw=true)
![Start](Screenshots/grafik2.jpg?raw=true)
![Start](Screenshots/Buran.jpg?raw=true)

---

## Funktionsumfang

* **CPU & Speicher:**
  * U880D / Z80-Emulation mit Originaltakt (**3,75 MHz**) und umschaltbarem Turbo-Modus (**7,5 MHz**)
  * 40 KB System-ROM (`a5105_rom.h`) und 16 KB Disk-ROM DSE K5651 (`a5105_dse_rom.h`)
  * 4-Slot-Speicherbanking (Port `0xA8`) mit 4 × 64 KB RAM/ROM-Zuordnung
* **Video-Interface-System (VIS) & Grafik:**
  * Emulation des **NEC uPD7220 GDC** mit 128 KB Video-RAM
  * Textmodus: **40×25** und **80×25** Zeichen, Hardware-Cursor, 4-KB-Zeichengenerator mit 2 umschaltbaren Zeichensatzbänken (`BLOAD "...", Z` und `Rechte ALT`) sowie automatischer 24/25-Zeilen-Erkennung (`KEY ON` / `KEY OFF`)
  * Grafikmodi: **SCREEN 2** (320×200, 4 Farben), **SCREEN 3** (640×200, 4 Farben) und **SCREEN 5** (320×200, 16 Farben) inkl. Vektor-, Kreis-, Linien- und Zeichengenerator-Befehlen
* **Diskettenstation (DSE K5651 / uPD765 FDC):**
  * Zwei virtuelle Diskettenlaufwerke (**A:** und **B:**) mit Unterstützung für **800-KB-Images** (`.IMG` / `.DSK`) – Lesen, Schreiben, Verify und Formatieren
  * Dauerhafte Speicherung der eingelegten Disketten-Images im ESP32-Flash (NVS)
  * **SCPX 5105** (CP/M-kompatibles Betriebssystem) und **RBASIC** voll lauffähig
* **Soundgenerator (Echtzeit-Synthese):**
  * 3 Rechteck-Tonkanäle + 17-Bit-LFSR-Rauschgenerator + 16-Stufen-Hüllkurvengenerator (`PLAY`, `SOUND`, `BEEP`)
  * Direkte Ausgabe über den internen 8-Bit-DAC des ESP32 auf **GPIO 25**
* **Tastatur & Drucker:**
  * Vollständige Nachbildung der 11×8-Tastaturmatrix des BIC A5105 inkl. deutschem Layout und optionaler CP/M-Navigationsbelegung (Pfeiltasten, `Bild Hoch/Runter`, `Pos1`, `Ende`)
  * Direkte serielle Druckerausgabe (`LLIST`, `LPRINT`, `CTRL+P`, `PIP LST:=...`) über USB-Serial
* **SD-Karten-Dateimanager & Tools:**
  * Integrierter Dateimanager (`F12`) für den Ordner `/A5105`
  * Laden & Speichern von RBASIC-Programmen (`.BAS`), Screenshots (`.SCR` und 24-Bit `.BMP`) sowie Maschinencode (`.BIN`)
  * Erstellen leerer 800-KB-Disketten-Images sowie Einzel- und Batch-Import (`[I]` / `[A]`), Export (`[X]`) und Löschen (`[ENTF]`) von Dateien direkt innerhalb von Disk-Images
  * Integrierter Z80- & GDC-VRAM-Hex-Monitor mit Einzelschritt-Ausführung (`F9`)

---

## Hardware-Voraussetzungen & Pinbelegung

Getestet auf **Olimex ESP32-SBC-FabGL** (nur mit PSRAM lauffähig für 128 KB VRAM + mehrere 64-KB-RAM-Slots):

| Komponente | GPIO / Pin | Hinweis |
| :--- | :--- | :--- |
| **VGA-Ausgabe** | FabGL Standard-Pins | 640×200 @ 70 Hz (VGA16Controller) |
| **PS/2-Tastatur** | CLK: `GPIO 32`, DATA: `GPIO 33` | Deutsches Tastaturlayout |
| **SD-Karte (HSPI)** | CS: `13`, MOSI: `12`, MISO: `35`, SCK: `14` | Bei **TTGO VGA32** ggf. `SD_MISO_PIN` auf `2` ändern |
| **Audio (DAC1)** | `GPIO 25` | Analogausgang (Verstärker / Lautsprecher anschließen) |

### Abhängigkeiten (Arduino IDE / PlatformIO)
* **ESP32 Board Support Package**
* **FabGL** Bibliothek (`fabgl.h` & `emudevs/Z80.h`)
* Standardbibliotheken: `SPI.h`, `SD.h`, `Preferences.h`

---

## Installation & Inbetriebnahme

1. Repository klonen oder herunterladen.
2. Im Sketch prüfen, ob `SD_MISO_PIN` zu deinem Board passt (`35` für Olimex ESP32-SBC-FabGL, `2` für TTGO VGA32).
3. Sketch auf den ESP32 kompilieren und flashen (PSRAM aktivieren).
4. Auf einer FAT32-formatierten SD-Karte einen Ordner **`/A5105`** anlegen und gewünschte Disketten-Images (z. B. `BIC_SYS.img`), `.BAS`-, `.SCR`- oder `.BMP`-Dateien hineinkopieren.
5. Nach dem Einschalten startet der BIC A5105 automatisch von der in **Laufwerk A:** hinterlegten Systemdiskette (oder direkt ins RBASIC, wenn kein Image eingelegt ist).

---

## Tastenkürzel & Bedienung

### Systemsteuerung

| Taste | Funktion |
| :--- | :--- |
| **`F1` – `F5`** | Original A5105-Funktionstasten (`PF1` = `screen`, `PF2` = `auto`, `PF3` = `load"`, `PF4` = `list`, `PF5` = `run`) |
| **`F6` / `Pause`** | `CTRL + C` (RBASIC-Programm unterbrechen / Warmstart) |
| **`F7`** | Pfeiltasten-Modus umschalten: **BIC-Original** ↔ **CP/M-Commander** (`CTRL+K/J/H/I/R/Q/Z`) |
| **`F8`** | CPU-Takt umschalten: **3,75 MHz** (Original) ↔ **7,5 MHz** (Turbo) |
| **`F9`** | Integrierten **Hex-Monitor** (Z80-RAM/ROM & GDC-VRAM) öffnen / schließen |
| **`F10`** | System-Reset (behält die gespeicherte Laufwerksbelegung bei) |
| **`F11`** | Im Grafikmodus live zwischen **SCREEN 5** (16 Farben), **SCREEN 3** (640×200) und **SCREEN 2** (4 Farben) wechseln |
| **`F12`** | **SD-Karten-Dateimanager** (`/A5105`) öffnen / schließen |
| **`Rechte ALT`** | Zwischen 1. Zeichensatz (Deutsch) und 2. Zeichensatz (US-ASCII) umschalten |

### SD-Karten-Dateimanager (`F12`)

| Taste | Funktion |
| :--- | :--- |
| **`Pfeil Hoch / Runter`** | Datei in `/A5105` auswählen |
| **`ENTER`** | `.IMG` / `.DSK` in **Laufwerk A:** einlegen bzw. `.BAS` / `.BIN` / `.SCR` / `.BMP` laden |
| **`2`** | Ausgewähltes `.IMG` / `.DSK` in **Laufwerk B:** einlegen |
| **`1` oder `E`** | Diskette in **Laufwerk A:** auswerfen (ermöglicht Direktstart ins RBASIC) |
| **`0`** | Diskette in **Laufwerk B:** auswerfen |
| **`N`** | Neues leeres **800-KB-Image** (`.IMG`) erstellen und direkt in Laufwerk A: einlegen |
| **`I`** | Ausgewählte SD-Datei in das eingelegte Image in **Laufwerk A:** importieren |
| **`A`** | **Batch-Import:** Alle Dateien aus `/A5105` (außer Images & versteckte Dateien) in Laufwerk A: importieren |
| **`X`** | **Image-Inhalt von Laufwerk A:** öffnen (`ENTER` = Export auf SD, `ENTF` = Datei im Image löschen) |
| **`S`** | Aktuelles RBASIC-Programm als `.BAS` auf der SD-Karte speichern |
| **`G` / `B`** | Aktuellen Bildschirm als `.SCR` (A5105-Grafik) oder `.BMP` (640×400) auf der SD-Karte speichern |
| **`ESC` / `F12`** | Dateimanager schließen |

### Integrierter Hex-Monitor (`F9`)

| Taste | Funktion |
| :--- | :--- |
| **`Pfeil Hoch / Runter`** | Adresse um ± 16 Bytes verschieben |
| **`Bild Hoch / Runter`** | Adresse um ± 256 Bytes verschieben |
| **`0` / `1` / `4` / `8` / `F`** | Direktsprung zu `0x0000`, `0x1790`, `0x4740`, `0x8000` oder `0xFD00` |
| **`V`** | Ansicht umschalten: **Z80-Adressraum** ↔ **uPD7220 GDC-VRAM** |
| **`SPACE`** | Einen einzelnen Z80-Befehl ausführen (Single-Step) |
| **`ESC` / `F9`** | Hex-Monitor beenden |

---
## Lizenz & rechtliche Hinweise

### Quellcode des Emulators
Der eigene Quellcode dieses Projekts steht unter der **MIT-Lizenz** (oder **GPL-3.0**, sofern an die Lizenz von FabGL gekoppelt – siehe `LICENSE`-Datei im Repository). Du darfst den Code frei verwenden, anpassen und weitergeben, solange der Urheberrechtshinweis erhalten bleibt.

### Verwendete Drittanbieter-Bibliotheken
* **FabGL** (VGA-Controller, PS/2-Tastatur, Z80-CPU-Kern): Copyright (c) Fabrizio Di Vittorio, lizenziert unter der **GPL-3.0**.

### Original-ROMs und Systemsoftware (Robotron BIC A5105)
* Die Firmware- und ROM-Inhalte des **VEB Robotron-Meßelektronik „Otto Schön“ Dresden** (System-ROM, RBASIC, DSE-ROM sowie SCPX 5105) unterliegen den jeweiligen Urheber- und Schutzrechten.
* Dieses Projekt dient ausschließlich der **historischen Erhaltung, Bildung und privaten Nutzung**. 
