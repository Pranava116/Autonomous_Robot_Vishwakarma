/*
 * config.js : every threshold and setting the dashboard uses lives here.
 *
 * Status rules
 *   direction "high": WARNING when value >= warn, DANGER when value >= danger
 *   direction "low" : WARNING when value <  warn, DANGER when value <  danger   (oxygen)
 *   A worse level shows at once. A better level only shows after it has held for
 *   `downgradeHoldS` seconds, so a reading sitting on a limit does not flood the event log.
 *
 * The limits below are deliberately the STRICTER of the occupational limits, so the page
 * warns early. Change them here only; nothing else in the page hard-codes a limit.
 * Sources are listed per gas, and in README.md with links.
 */
window.MZ_CONFIG = {
  // Rover Pi (LIVE mode). Editable in the page's settings; this is only the default.
  piUrl: "http://raspberrypi.local:8080",
  pollMs: 700,                // status.json poll interval
  maxSpeedMps: 2.0,           // pose jumps faster than this are tracking glitches, not motion
  speedSmoothing: 0.3,        // 0..1, weight of the newest speed sample (exponential smoothing)
  sparkSeconds: 120,          // sparkline window
  downgradeHoldS: 3,          // seconds a better level must hold before the status drops a level
  personFoundRadiusM: 2.0,    // DEMO: a person is "found" when the rover is this close

  gases: [
    {
      key: "ch4", field: "gas_ch4", name: "Methane", formula: "CH₄", unit: "%", decimals: 2,
      direction: "high",
      warn: 1.0,
      // 1.0 %: US MSHA 30 CFR 75.323(b): at 1.0 % in a working place, change ventilation
      //        and do no other work there until it is below 1.0 %.
      danger: 1.25,
      // 1.25 %: India DGMS, Coal Mines Regulations 2017, Reg. 153: inflammable gas must not
      //         exceed 1.25 % at any place in the mine (and 0.75 % in the general body of the
      //         return air of a ventilating district). MSHA's withdrawal level is 1.5 %
      //         (30 CFR 75.323(c)), so 1.25 % is the stricter of the two.
      // Reference: lower explosive limit (LEL) of methane is 5 % by volume (explosive 5 - 15 %).
      reference: "LEL 5 %, explosive 5–15 %",
    },
    {
      key: "co", field: "gas_co", name: "Carbon monoxide", formula: "CO", unit: "ppm", decimals: 0,
      direction: "high",
      warn: 25,
      // 25 ppm: ACGIH TLV-TWA (8 h). Early warning, half the legal limit.
      danger: 50,
      // 50 ppm: OSHA PEL 50 ppm TWA (29 CFR 1910.1000 Table Z-1); MSHA uses the same 50 ppm.
      //         NIOSH REL is 35 ppm TWA, ceiling 200 ppm. NIOSH IDLH: 1200 ppm.
      //         DGMS India: I could not verify a CO figure in CMR 2017 Reg. 153; check the gazette.
      reference: "OSHA PEL 50 ppm · IDLH 1200 ppm",
    },
    {
      key: "co2", field: "gas_co2", name: "Carbon dioxide", formula: "CO₂", unit: "ppm", decimals: 0,
      direction: "high",
      warn: 5000,
      // 5000 ppm (0.5 %): OSHA PEL 5000 ppm TWA; NIOSH REL 5000 ppm TWA.
      //                   DGMS India, CMR 2017 Reg. 153: not more than 0.5 % CO2 where persons work or pass.
      danger: 30000,
      // 30000 ppm (3 %): NIOSH STEL 30000 ppm (15 min). NIOSH IDLH: 40000 ppm.
      reference: "OSHA PEL 5000 ppm · IDLH 40000 ppm",
    },
    {
      key: "h2s", field: "gas_h2s", name: "Hydrogen sulphide", formula: "H₂S", unit: "ppm", decimals: 0,
      direction: "high",
      warn: 10,
      // 10 ppm: NIOSH REL ceiling 10 ppm (10 min).
      danger: 20,
      // 20 ppm: OSHA ceiling 20 ppm (peak 50 ppm for one 10 min period). NIOSH IDLH: 100 ppm.
      //         Smell fatigues quickly: never rely on the "rotten egg" smell.
      reference: "OSHA ceiling 20 ppm · IDLH 100 ppm",
    },
    {
      key: "o2", field: "gas_o2", name: "Oxygen", formula: "O₂", unit: "%", decimals: 1,
      direction: "low",
      warn: 19.5,
      // 19.5 %: OSHA oxygen-deficient atmosphere (29 CFR 1910.146 / 1910.134);
      //         MSHA 30 CFR 75.321: at least 19.5 % O2 where persons work or travel.
      //         DGMS India, CMR 2017 Reg. 153: not less than 19 % O2 (less strict, so 19.5 is used).
      danger: 18.0,
      // 18 %: below this, judgement and coordination start to suffer; leave the area.
      warnHigh: 23.5,
      // 23.5 %: OSHA oxygen-enriched atmosphere (fire risk) -> WARNING.
      reference: "normal air 20.9 %",
    },
  ],
};
