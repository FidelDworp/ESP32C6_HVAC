# Overdracht — HVAC-controller (ESP32C6_HVAC)

*Stand 3 december 2026 (plan warmte per kring toegevoegd) — Filip Delannoy (FiDel), Zarlardinge (BE)*

Dit document start een nieuw gesprek met Claude over de HVAC-controller in de kelder: verwarmingskringen, ventilatie (Begetube 350 R via AnaBoX) en de warmte-uitwisseling met de ECO-boiler. Alle details: [`README.md`](../README.md).

**Werkwijze en afspraken:** zie de [overkoepelende overdracht](https://github.com/FidelDworp/Zarlardinge-Home-Automation/blob/main/docs/ZARLAR_OVERDRACHT.md). Kort: Nederlands · nooit een sketch of script zonder GO · eerst een plan, één stap per versie (versiekop + changelog) en daarna een 48 u-test · alles via OTA · `/json`-keys en bedieningsadressen niet wijzigen zonder akkoord · README en deze overdracht mee bijwerken · na GO compileert Claude en zet de `.bin` in `bin/`.

---

## 1. Wat en waar

| | |
|---|---|
| Adres | `http://192.168.0.70` (vast IP, nog geen mDNS) |
| Sketch | `ESP32C6_HVAC/ESP32C6_HVAC.ino` **v2.2** (23/11/2026), zonder Matter |
| Klaar om te uploaden | `bin/ESP32C6_HVAC_v2.2.ino.bin` |
| Bibliotheken | OneWireNg, Adafruit MCP23X17 (+ BusIO), AsyncTCP + ESPAsyncWebServer, ArduinoJson v7 |
| Sheet | S-HVAC `1LL7swNRIVl2qfREHxAU7nCq9fH9zTUxa37s0IduHTXY` (logging hoort via het Dashboard te lopen) |
| Systeemdocument | Master-document §4 (`Zarlardinge-Home-Automation/docs/`) |

## 2. Stand (23/11)

- **v2.2 getest en in gebruik (23/11):** versie zichtbaar (`HVAC_VERSION`: koptekst, OTA-pagina, `/json` `ver`); herstart na OTA, `/reboot` en opslaan via `scheduleReboot()` in `loop()` (vroeger bleef de herstart uit). **v2.1:** wifi-herstel na stroompanne, NTP ook na herverbinden.
- **23/11 stroompanne:** de controller ging na 5 × 20 s voorgoed in AP-modus. Opgelost in deze versie: blijft de router proberen (elke 30 s), fallback-AP in AP_STA na 3 min, AP uit zodra verbonden, herstart na 10 min zonder netwerk en zonder AP-gebruiker. Zie de lessen "stroompanne" in de overkoepelende overdracht.

- **Testopstelling**, nog niet in productie: de Photon S-HVAC stuurt nog de echte verwarming (`old/HVAC_Photon.cpp`).
- v2.0 getest: 48 u zonder herstart, heap 68 % / grootste blok 247 KB.
- Compileert in de sessie met core 3.3.12 (1,33 MB); heeft automatische prototypes nodig.

## 3. Open punten

1. **v2.1:** eigen Google Sheets-push uit de sketch (het Dashboard logt al). README §10 stap 5.
2. Bij ingebruikname: testinstellingen in `/settings` vervangen (kringnamen, vermogens, room per kring); WiFi-signaal meten op de definitieve plaats.
3. NTP-timeout bij het opstarten (vermoedelijk DNS via de router bij vast IP).
4. Overstap van de Photon naar de AnaBoX: spanning bij 100 % meten, `VENT_VMAX` nakijken.
5. Later: kWh per pompbeurt echt berekenen; mDNS (`hvac.local`); optie harde aan/uit van de Begetube via een vrije MCP-pin.
6. **Plan (3/12): warmte per kamer opvolgen in déze sketch** (niet in de rooms): de HVAC kent per kring de echte relaisstaat (ook via de TSTAT-pinnen), het vermogen (`power_kw`) en de gekoppelde room. Voorstel, telkens na GO:
   - **kWh-teller per kring** = aan-tijd × `power_kw`, opgeteld (zelfde patroon als de branduren in Vakantiehuizen v1.19): bewaard in NVS om het kwartier en vóór elke geplande herstart, knop **op 0** met datum uit de browser; per kring en totaal in de webpagina en `/json` (nieuwe sleutels) → Sheet/Dashboard.
   - Nauwkeurigheid = die van `power_kw` per kring (best één keer nameten).
7. **Let op NTP (les uit Vakantiehuizen, 25/11):** daar gaf SNTP samen met HTTP-verkeer een crash (`sntp_request` → `udp_new` assert "Required to lock TCPIP core functionality", core 3.3.12); opgelost door SNTP weg te laten. De HVAC gebruikt `configTime()`: in het oog houden bij onverklaarde herstarts. Bovendien zet `configTime(3600, 3600, …)` het hele jaar zomertijd (+2 u), ook in de winter: bij een volgende versie nakijken (tijdzone `CET-1CEST,M3.5.0,M10.5.0/3`).

## 4. Praktisch

- Compileren: ESP32C6 Dev Module, Flash 16 MB, Partition Custom, USB CDC On Boot Enabled, Core Debug Level None.
- OTA: enkel `ESP32C6_HVAC.ino.bin` via `/update`. Na een update: hoofdpagina nakijken (kringen en pompen).
