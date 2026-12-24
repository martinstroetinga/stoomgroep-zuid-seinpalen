# 🚂 Stoomgroep Zuid Breda — Blinde Bocht Seinbeveiliging (ESP32)

Interactieve **HTML-simulator** en **Fail-Safe ESP32 (ESP-NOW) firmware** voor het beveiligen van de blinde bocht op de 350 m treinbaan (3,5" / 5" hogebaan) van Stoomgroep Zuid in Breda.

## 🎯 Doel van het systeem
De blinde bocht linksboven op de rode baan wordt beveiligd met **3 wegneembare seinpalen** (Rood / Geel / Groen) en **4 lichtsensoren** (bij elke seinpaal + één uitrijsensor S4 voorbij Blok 3). Elke unit werkt draadloos met een eigen **ESP32** en **USB-powerbank** via **ESP-NOW** (zonder router).

## 🚦 Seinbeelden
| Seinbeeld | Betekenis |
|---|---|
| 🟢 **GROEN** | Blok vrij & volgend blok vrij — normaal doorrijden |
| 🟡 **GEEL (vast)** | Eigen blok vrij, volgend sein staat op Rood — afremmen |
| 🔴 **ROOD (vast)** | **STOP!** Blok bezet (of 60 s herstel-pauze op Sein 1 na storing) |
| 🟡⚡ **GEEL KNIPPER** | Systeem online, bezig met blok-voor-blok zelfherstel (Veegtrein) — stapvoets op zicht (max 4 km/u) |
| 🔴⚡ **ROOD KNIPPER** | **Batterij leeg / Wi-Fi uitval** — seinsysteem buiten bedrijf, stapvoets op zicht (max 4 km/u) |

## 🛡️ Belangrijkste Fail-Safe eigenschappen
- **Treinteller per blok** (geen boolean): rijdt een 2e trein door rood Blok 1 in, dan blijft Sein 1 veilig ROOD tot *alle* treinen het blok uit zijn.
- **Kop-bezet / Staart-vrij (`TAIL_CLEAR_MS`)**: blok springt direct op ROOD bij de locomotiefneus; vorig blok komt pas vrij nadat de lichtstraal 2 s onafgebroken vrij is (overbrugt openingen tussen wagons).
- **Anti-spook (`GLITCH_FILTER_MS` + `MIN_TRANSIT_MS`)**: korte flitsen (<100 ms) worden genegeerd en een vogel/wandelaar op S2 kan een trein in Blok 1 niet voortijdig vrijmelden.
- **ESP-NOW Heartbeat Watchdog**: valt een powerbank of Wi-Fi uit (>2,5 s), dan knipperen alle overige seinen direct **ROOD KNIPPER**.
- **2-laags Zelfherstel**:
  1. **Wi-Fi Auto-Heal**: bij een korte Wi-Fi dip zonder gemiste passages (`bootToken` & `passageCount` ongewijzigd) herstelt het systeem direct met behoud van alle bezette blokken.
  2. **Blok-voor-blok Veegtrein**: na een logische fout houdt Sein 1 eerst 60 s VAST ROOD (bocht leeg laten lopen) en gaat daarna naar **GEEL KNIPPER**; de eerstvolgende voorzichtige trein geeft elk blok direct vrij zodra hij de volgende sensor verlaat.

## 📂 Bestanden
- **`index.html`** — De complete interactieve simulator op de baankaart van Breda (direct te openen in elke browser of via GitHub Pages).
- **`baankaart_breda.jpg`** — Baankaart Stoomgroep Zuid Breda.
- **`esp32_seinpaal_failsafe.ino`** — 1-op-1 vertaalbare ESP32 Arduino/PlatformIO firmware (1 bestand voor alle 4 units via `#define NODE_ID 0..3`).

## 🌐 Live delen via GitHub Pages
1. Open in je GitHub-repository **Settings → Pages**.
2. Kies bij **Source**: `Deploy from a branch`, branch `main`, folder `/ (root)` en klik **Save**.
3. Na ~1 minuut is de simulator live bereikbaar voor alle clubleden via `https://<gebruikersnaam>.github.io/<repo-naam>/`!
