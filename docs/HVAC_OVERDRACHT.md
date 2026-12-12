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

## 3. Plan per versie

**Versienummers tellen gewoon door, zonder letters** (afspraak 3/12): v2.3, v2.4, … Eén stap per versie, telkens na **GO** en met een testperiode; komt er iets tussen, dan schuiven de nummers op. Het oudere plan in README §10 ("Daarna") is hierdoor vervangen.

**Voorbeelden** komen uit de sketch Vakantiehuizen ([repo](https://github.com/FidelDworp/VAKANTIEHUIZEN), `ESP32-C6_VAKANTIEHUIZEN_CONTROLLER.ino`, versiegeschiedenis in `docs/VERSIEGESCHIEDENIS.md`, lessen in `docs/TECHNIEK.md` §11) en de ROOM-sketch.

| # | Versie | Soort werk | Wat | Voorbeeld / bron | Let op |
|---|---|---|---|---|---|
| 1 | **v2.3** | netwerk | **DNS-reserve bij vast IP:** `WiFi.config(ip, gw, mask, gw, 8.8.8.8)` + controle `checkStaticDns()`. Lost vermoedelijk de **NTP-timeout bij het opstarten** op (DNS via de router faalde bij vast IP) | Vakantiehuizen **v1.14d** (DNS-reserve, rij DNS in `/advanced`); ROOM **v3.13** | Eerst met de seriële monitor bevestigen dat het DNS is; zonder vast IP verandert er niets |
| 2 | **v2.4** | tijd | **Tijdzone juist:** `configTime(3600, 3600, …)` telt het hele jaar zomertijd (klok in de winter 1 u voor). Vervangen door de Belgische regel `CET-1CEST,M3.5.0,M10.5.0/3` (`setenv("TZ", …)` + `tzset()`) | ESP-IDF tijdzones; Vakantiehuizen **v1.14c** (les SNTP) | **SNTP-crash:** in Vakantiehuizen gaf SNTP samen met HTTP-verkeer een crash om de paar minuten (`sntp_request` → `udp_new` assert "Required to lock TCPIP core functionality", core 3.3.12). De HVAC draaide wel 48 u stabiel. Treedt het toch op: eerst nagaan **waarvoor de HVAC de klok nodig heeft**, en SNTP eventueel weglaten zoals Vakantiehuizen en ROOM v3.13 |
| 3 | **v2.5** | veiligheid | **OTA-beveiliging:** `/update` weigert bestanden met `VOLLEDIG`, `merged`, `bootloader` of `partitions` in de naam, en elk bestand zonder app-beschrijving op byte 32 (magic `0xABCD5432`) | Vakantiehuizen **v1.18c** (upload-handler van `/update`) | Werkt pas **nadat** v2.5 met het gewone `.ino.bin` geflasht is. Een volledig `.bin` via OTA kan het bord anders onopstartbaar maken |
| 4 | **v2.6** | logging | ~~Eigen Sheets-push weg~~ → **omgekeerd (FiDel 4/12): de HVAC logt weer zelf.** `pushToGoogleSheets()` en `gas_url` (staan nog in de code) gelijkzetten met Vakantiehuizen: loginterval in `/settings` (standaard 10 min), HTTPS-patroon van Vakantiehuizen. Daarna de HVAC-URL in het Dashboard leegmaken (geen dubbele rijen). Zie ZARLAR_OVERDRACHT §4 | Vakantiehuizen (`gas_url`, sheets-interval) | `/json` blijft identiek (het Dashboard leest die nog voor de matrix) · heap meten tijdens de post |
| 5 | **v2.7** | energie | **kWh-teller per kring** (warmte per kamer, beslist 3/12): aan-tijd × `power_kw`, per kring en totaal; bewaard in NVS **om het kwartier en vóór elke geplande herstart**; knop **op 0** met datum uit de browser; in de hoofdpagina en `/json` (nieuwe sleutels, na akkoord) | Vakantiehuizen **v1.19** (`burnTick()`, `burnSave()`, `/burn_reset?t=`) | **NVS-slijtage:** niet vaker dan om het kwartier schrijven · nauwkeurig zo goed als `power_kw` per kring (best één keer nameten) · telt de echte relaisstaat, ook bij override of TSTAT (zo bedoeld) · zinvol pas als de HVAC de Photon vervangt · bij een crash max. 15 min verlies |
| 6 | Sheet | Sheet | **kWh per kring in de HVAC-Sheet**, via de eigen push van de HVAC (v2.6; niet meer via het Dashboard, FiDel 4/12) | Vakantiehuizen Apps Script **v1.4a–v1.7** (kop vanzelf, `herschikKolommen_`, menu) | Nagaan of het Dashboard nieuwe `/json`-sleutels vanzelf doorgeeft of een aanpassing nodig heeft |
| 6b | – | Apple Home | **Aparte toestellen:** **Apple Home: elk element een apart toestel (FiDel 9/12).** Elke lamp, sensor of schakelaar van een room of systeem verschijnt als **apart toestel met eigen naam**, niet als onderdeel van één samengesteld toestel (Apple toont de namen van onderdelen niet). Gedaan: buitenlichten (bridge v0.9.1), B&B (bridge v0.10, `apart: true` in `ROOMS_APPLE`). De bridge staat in de umbrella-repo (`matterbridge-zarlar`). **HVAC: nog om te zetten** (nu één samengesteld toestel met boilertemperaturen, 7 kringen, ventilatie, ECO-pompen). | bridge v0.9.1 (buitenlichten), v0.10 (B&B) | Werk in de umbrella-repo; daarna de toestellen opnieuw aan kamers toewijzen |
| 6c | later | sensoren | **Vloerverwarming en houtkachels: temperaturen van andere controllers (FiDel 12/12).** De HVAC meet ze niet zelf, maar vraagt `/json` op: (a) **collector vloerverwarming** aanvoer/retour = DS18B20-meetpunten op de ROOM van de zitplaats (room81, kort bij zijn RoomSense), sleutels `ah`…`ao`; (b) **beide houtkachels** (schuur en woning van Maarten) aanvoer/retour = 4 extra DS18B20 op de **ECO-boiler** (`.71`), waar ze in de boiler gaan. Zo is ook de woningkachel gemeten, wat met room81 niet lukt | ROOM v3.22 (DS18B20 met rol), [ROOMS TECHNIEK](https://github.com/FidelDworp/ESP32C6_ROOMS/blob/main/docs/TECHNIEK.md), [ECO open punt 5](https://github.com/FidelDworp/ESP32C6_ECO-boiler/blob/main/docs/ECO_OVERDRACHT.md) | Welke sleutel welke sensor is: in de HVAC instelbaar maken (bij room81 verschuiven de meetpunten als je een andere kamersensor kiest; betekenis per room in de README van ESP32C6_ROOMS). `null` of controller onbereikbaar: niets op sturen. Pas na de uitrol van de ZITPL-room en na ECO punt 5 |
| 6d | – | sensoren | **DS18B20 op adres, met naam en rol (FiDel 12/12), naar voorbeeld van ROOM v3.22.** Nu staan de 6 sensoradressen vast in de code (`sensor_addresses[6]`): een sensor vervangen vraagt een nieuwe sketch. Voortaan: naam en rol horen bij het ROM-adres van de sensor, ingesteld in `/settings` en bewaard in NVS. Herscan houdt bekende sensoren op hun nummer, nieuwe komen achteraan, een ontbrekende blijft staan ("geen antwoord", knop "vergeten"); configbestand terugzetten via het adres | [ROOM v3.22](https://github.com/FidelDworp/ESP32C6_ROOMS/blob/main/docs/TECHNIEK.md) (`scanDS18B20`, `dsForget`, `/settings` DS-tabel) | Bestaande adressen bij de eerste opstart overnemen met hun huidige betekenis, zodat `/json` en de Sheet niet verschuiven. Geen `/json`-wijziging zonder akkoord |
| 7 | later | – | **mDNS** (`hvac.local`, enkel met geldig IP) · **kWh per pompbeurt** echt berekenen (nu vast 0,5) · optie **harde aan/uit Begetube** via een vrije MCP-pin · keuze seriële poort UART/USB | Vakantiehuizen/ROOM (mDNS werkt daar zonder problemen) | mDNS gaf vroeger fouten **samen met Matter**; Matter is weg |

## 4. Bij de ingebruikname (geen code)

1. Testinstellingen in `/settings` vervangen: kringnamen, **vermogens** (`power_kw`, nodig voor stap 5), room per kring; WiFi-signaal meten op de definitieve plaats.
2. Overstap van de Photon naar de AnaBoX: spanning bij 100 % meten, `VENT_VMAX` nakijken.

## 5. Praktisch

- Compileren: ESP32C6 Dev Module, Flash 16 MB, Partition Custom, USB CDC On Boot Enabled, Core Debug Level None.
- OTA: enkel `ESP32C6_HVAC.ino.bin` via `/update`. Na een update: hoofdpagina nakijken (kringen en pompen).
