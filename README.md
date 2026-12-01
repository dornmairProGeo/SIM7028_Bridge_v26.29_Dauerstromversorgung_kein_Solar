# SIM7028 Bridge v26.34 – Konstante Spannungsversorgung (KEIN Solar!)

SIM800 → SIM7028 Translator Bridge (1NCE, APN `iot.1nce.net`)
Hardware: M5Stack ATOM DTU NB-IoT2 v1.1 + AtomS3 Lite

## DTU-Version
Die Board-Version ist fest im Code eingestellt (`DTU_V11` in der .ino):
- `DTU_V11 1` (Standard): v1.1 – SIM7028-Strom (IO9) und Reset (IO11) ueber
  IO-Expander M5IOE1 (I2C 0x6F an G38/G39). Das SIM-Modul ist nach dem
  Einschalten AUS und wird von der Firmware eingeschaltet.
- `DTU_V11 0`: v1.0 – SIM7028-Neustart per Power-Key an G7.

**Achtung v1.1:** Port A (G38/G39) ist zugleich der I2C-Bus des Expanders.
Haengt der µC als UART an Port A, ist der Expander nur in Sendepausen des µC
erreichbar (Firmware wiederholt bis zu 30 s beim Start / 20 s im Betrieb,
sonst Ersatz-Reset per AT+CFUN=1,1). Empfehlung: ca. 1 kΩ in Reihe in die
TX-Leitung des µC (zu G39).

## Neustarts
- Alle 2 h kompletter Neustart von ATOM + SIM-Modul gemeinsam (Modem
  stromlos, 60 s Deep Sleep, Kaltstart). Wartet auf eine Pause des µC
  (mind. 2 min still), max. 30 min.
- Zusaetzlich gestufte Wiederherstellung bei Stoerungen (Stufe 1–4).

**Nur fuer Betrieb an konstanter Spannungsversorgung (Netzteil/Dauerstrom).**
Nicht fuer Solar-/Akkubetrieb geeignet: Modem-Stromsparmodi sind abgeschaltet
(AT+CSCLK=0, AT+CPSMS=0, AT+CEDRXS=0), der ESP32 schlaeft nicht (Ausnahme:
1 min Deep Sleep beim Neustart alle 2 h).

Quelle: `Downloads/SIM7028_Bridge_v26.29/SIM7028_Bridge_v26.29.ino`
