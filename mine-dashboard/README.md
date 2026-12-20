# MINUSZERO | Mine Safety & Rescue Rover dashboard

A single-page dashboard for the rover: gas monitor, overall air status with alarm, 2D cave map,
rover speed/distance, people found and an event log.
Plain HTML + CSS + JavaScript. No build step, no frameworks, **no internet needed** (works offline in a mine).

> This page is a monitor for the project, not a certified gas detector. People going underground
> must carry their own approved detectors.

## Open it

- **Double-click `index.html`**, or
- serve it (recommended for LIVE mode on some browsers):
  ```bash
  cd mine-dashboard
  python3 -m http.server 8090
  # then open http://localhost:8090
  ```

Works on a laptop and on a phone (dark theme, single column on small screens).

## DEMO vs LIVE (toggle in the header, remembered by the browser)

**DEMO (default)**: everything comes from `sim.js`, and the header shows **DEMO DATA (simulated)**.
- A random twisty cave with 5 side chambers (seeded, so it is the same each time; a new cave after each run).
- The rover explores the main tunnel and every chamber, maps the walls it can "see" (7 m), then drives home.
- Gas changes with position: a CO pocket in chamber 1, H2S deeper in (chamber 3), a CO2-rich, oxygen-poor
  pocket ("blackdamp", chamber 4), and methane rising towards the far end (and slowly over time).
- 3 people wait in side chambers and are "found" when the rover gets within 2 m.
- **Sim speed** (1×–10×, default 5×) speeds up the simulation; speeds shown are still real rover m/s.
  Event-log times in DEMO are simulated clock times.

**LIVE**: polls the rover's Pi every 700 ms (address in **Settings**, default `http://raspberrypi.local:8080`):

| URL | used for |
| --- | --- |
| `/status.json` | `pose` = `[x, y, heading_deg]` (m, m, deg; 0° = start direction, clockwise), `time`, `mission`, `status`, `msg` |
| `/view/lidar.jpg` | shown as the live map (pan/zoom works on the picture) |

- **Speed** is computed from consecutive poses (smoothed); any jump faster than 2 m/s is treated as a
  tracking glitch, logged, and not added to the distance.
- **Gas**: the rover has no gas sensors yet, so each card shows **NO SENSOR** and the banner says the air is
  unknown. As soon as `status.json` contains any of `gas_ch4` (%), `gas_co` (ppm), `gas_co2` (ppm),
  `gas_h2s` (ppm), `gas_o2` (%), that card comes alive. No change to this page is needed.
- **People**: read from `status.json` → `"people": [{"id": 1, "x": 4.0, "y": 1.5, "t": <unix seconds>}]`.
  Without that field the panel says *no detector yet*. (The live map is a picture, so people cannot be placed on it.)
- **Battery**: shown if `status.json` has `"battery": <percent>`.
- Switching modes clears the event log, so simulated and real events are never mixed.

For LIVE to work from this page, the Pi's `phone-sensor/tools/webview.py` sends
`Access-Control-Allow-Origin: *` on `/status.json` and `/view/...` (already in this repo; pull it on the Pi).

## The map (DEMO)

Walls (sand colour) and open floor appear as the rover sees them. The path is coloured by the air at each
point: **green** safe, **amber** warning, **red** danger, so you can see *where* the bad air was.
Pink markers are people found, with distance from the entrance and time. The blue house is the entrance.
Drag to pan, scroll or pinch to zoom, **Follow rover** / **Fit**, scale bar in metres. Click a person in the
list to centre the map on them.

## Alarm

When the overall air status turns **DANGER** the banner flashes and the page beeps every 1.5 s
(toggle **Alarm: ON/OFF**). Browsers only allow sound after you have clicked or tapped the page once.

## Thresholds (all in `config.js`)

A worse level shows immediately; a better level must hold for 3 s before it is shown (no log flooding).

| Gas | WARNING | DANGER | Reference |
| --- | --- | --- | --- |
| CH4 methane | ≥ 1.0 % | ≥ 1.25 % | LEL 5 % (explosive 5–15 %) |
| CO carbon monoxide | ≥ 25 ppm | ≥ 50 ppm | IDLH 1200 ppm |
| CO2 carbon dioxide | ≥ 5000 ppm | ≥ 30000 ppm | IDLH 40000 ppm |
| H2S hydrogen sulphide | ≥ 10 ppm | ≥ 20 ppm | IDLH 100 ppm |
| O2 oxygen | < 19.5 % (or ≥ 23.5 %) | < 18 % | normal air 20.9 % |

Where they come from:

- **CH4 1.0 %**: US MSHA [30 CFR 75.323(b)](https://www.ecfr.gov/current/title-30/chapter-I/subchapter-O/part-75/subpart-D/section-75.323):
  at 1.0 % change the ventilation and do no other work until it is below 1.0 %.
  **1.25 %**: India DGMS, Coal Mines Regulations 2017, Reg. 153: inflammable gas not above **1.25 % at any
  place** in the mine and **0.75 % in the general body of return air** of a ventilating district
  ([DGMS](https://www.dgms.gov.in/)). MSHA's withdrawal level is 1.5 % (75.323(c)), so DGMS is stricter.
- **CO 50 ppm**: OSHA PEL 50 ppm TWA ([29 CFR 1910.1000 Table Z-1](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.1000TABLEZ1)).
  NIOSH REL 35 ppm TWA / 200 ppm ceiling, IDLH 1200 ppm ([NIOSH Pocket Guide](https://www.cdc.gov/niosh/npg/npgd0105.html),
  [IDLH](https://www.cdc.gov/niosh/idlh/630080.html)). **25 ppm** warning = ACGIH TLV-TWA (published in the ACGIH TLV booklet, not free online).
- **CO2 5000 ppm**: OSHA PEL / NIOSH REL 5000 ppm TWA; **30000 ppm** = NIOSH STEL; IDLH 40000 ppm
  ([NIOSH Pocket Guide](https://www.cdc.gov/niosh/npg/npgd0103.html), [IDLH](https://www.cdc.gov/niosh/idlh/124389.html)).
  DGMS CMR 2017 Reg. 153: not more than 0.5 % CO2 where persons work or pass (same as 5000 ppm).
- **H2S 10 ppm**: NIOSH REL ceiling 10 ppm (10 min); **20 ppm** = OSHA ceiling (peak 50 ppm for one 10-min period);
  IDLH 100 ppm ([NIOSH Pocket Guide](https://www.cdc.gov/niosh/npg/npgd0337.html), [OSHA H2S standards](https://www.osha.gov/hydrogen-sulfide/standards),
  [IDLH](https://www.cdc.gov/niosh/idlh/7783064.html)). Smell fatigues fast: never rely on it.
- **O2 19.5 %**: OSHA oxygen-deficient atmosphere ([29 CFR 1910.146](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.146));
  MSHA [30 CFR 75.321](https://www.ecfr.gov/current/title-30/chapter-I/subchapter-O/part-75/subpart-D/section-75.321): at least 19.5 %.
  DGMS CMR 2017 Reg. 153 allows down to **19 %** (less strict, so 19.5 % is used). **23.5 %** = OSHA oxygen-enriched (fire risk).

**Not yet verified:** a DGMS carbon-monoxide limit. I could not confirm one in CMR 2017 Reg. 153; check the
official gazette text (DGMS site → Coal Mines Regulations 2017) and add it to `config.js` if it is stricter.
The DGMS figures above were taken from Reg. 153 as quoted in secondary copies; confirm them against the gazette.

## Files

| file | what |
| --- | --- |
| `index.html` | the page |
| `style.css` | dark theme, phone layout |
| `config.js` | thresholds (with sources), Pi address, poll rate, speed-glitch limit |
| `sim.js` | DEMO cave, rover, gas and people simulator |
| `app.js` | UI, map, DEMO/LIVE data, alarm, event log |
