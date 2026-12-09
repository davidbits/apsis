# 0029. NRLMSISE-00 and space weather

Status: accepted
Date: 2026-12-09

## Decision
`nrlmsise00 = { version = "=0.2.0", default-features = false }` (MIT, 2026-10-02, adds `num-dual` 0.15.1, MIT; no
`unsafe`, I/O or mutable state), `gtd7d` density with anomalous oxygen, as Orekit's drag uses. Inputs per
`nrlmsise-00.h`: `geodetic` height km, latitude, longitude deg; UTC day of year, seconds (ADR 0023); mean solar time
s/3600 + lon/15; observed (not 1 au) F10.7 of the previous UTC day, its 81-day mean centred on the day; ap history
(switch 9 = -1: day's Ap, the 3-hour ap of the epoch and three before, means of 12-33 h and 36-57 h before), stepping at
UTC midnight and every 3 h. Dataset `space_weather`: CelesTrak `SW-All.txt` (CSSI v1.2, Orekit's format), rewritten
daily with no dated copy, so pinned as a Wayback raw capture, refreshed by re-pin (ADR 0007). OBSERVED rows only; a day
is usable if 40 days each side are. Outside, density is NaN (ADR 0018); the scenario refuses or takes constants.
```rust
#[derive(Clone, Copy, Debug, PartialEq, Serialize)] // atmosphere.rs; sfu, sfu, Ap 0..=400; daily Ap, switch 9 = 1
pub struct Activity { pub f107: f64, pub f107_average: f64, pub ap: f64 }
pub enum Weather { Constant(Activity), Record(Arc<SpaceWeather>) } // Record: ap history; NaN off its span
pub struct Nrlmsise00 { model: nrlmsise00::Model, weather: Weather } // Atmosphere (ADR 0027): gtd7d total_mass, kg/m^3
impl Nrlmsise00 { pub fn new(weather: Weather) -> Self; } // Model::new(): SI, all switches 1, 9 from the weather
pub struct SpaceWeather { first_day: i64, days: Vec<Day> } // space_weather.rs; first_day: MJD (UTC) of days[0]
pub struct Drivers { pub f107: f64, pub f107_average: f64, pub ap: [f64; 7] } // previous day, centred, history
#[derive(Debug, thiserror::Error)] pub enum SpaceWeatherError { Io(#[from] std::io::Error), Header(&'static str),
    Record(usize) } // line: not 33 fields, or not the next day; a Day keeps AP1..8, Avg, F10.7 Obs, Ctr81 Obs
impl SpaceWeather { pub fn read_cssi(text: impl BufRead) -> Result<Self, SpaceWeatherError>;
    pub fn span(&self) -> (Epoch, Epoch); // UTC midnights: first row + 40 days, last row - 39 days (excluded)
    pub fn drivers(&self, epoch: Epoch) -> Option<Drivers>; } // None outside span
pub fn utc_day(epoch: Epoch) -> (i64, i32, f64); // time.rs: MJD, day of year, s of the UTC day; leaps as format_utc
```
```toml
forces = ["point_mass", { drag = { model = "nrlmsise00" } }] # from `space_weather`; constant: `{ model = "nrlmsise00",
# f107 = 150.0, f107_average = 150.0, ap = 4.0 }`, all three or none, fluxes finite > 0, ap 0..=400. Refused: a record
# start or end outside `span`, naming it and the keys. ForceTerm::Drag { model, activity: Option<Activity> }; datasets
# add space_weather's sha256 after egm2008's. Snapshot VERSION 6 after ADR 0028's 5 (one bump if they land together).
[space_weather]  # crates/apsis-io/datasets.toml
url = "https://web.archive.org/web/20261205174119id_/https://celestrak.org/SpaceData/SW-All.txt"
version = "CelesTrak SW-All.txt, CSSI v1.2, updated 2026-12-05 17:33:07 UTC, observed 1957-10-01 to 2026-12-04"
retrieved = 2026-12-09T16:03:29Z
valid_from = "1957-11-10T00:00:32 ET"
valid_to = "2026-10-26T00:01:09 ET"
sha256 = "fbfe0cb1de5d5944798d36a43a76a8ef5a859a0390635417985a3846dcd212c0"
size_bytes = 3365835
licence = "CelesTrak; Kp, ap, Ap: GFZ Potsdam, CC BY 4.0 (doi:10.5880/Kp.0001); F10.7: NRCan DRAO; attribute both"
```

## Why
Prototype `/home/davidyoung/claude-scratch/apsis-T-0130/`: all 187 values of the 17 cases of `nrlmsise-00_test.c`
(`gtd7`, CGS) equal Brodowski's published 7-digit strings (4.8e-7 relative at worst) and his C (a5f81be, gcc 16 -O2) bit
for bit. 400 km, 45 N, 30 W, 2025-06-01T12:00 UTC, F10.7 150, mean 140, ap [15, 12, 9, 18, 27, 14, 10]: 4.8298566e-12
kg/m^3, 5.0e-15 from Orekit 13.1.9 `NRLMSISE00` (UTC, `MEAN` time, switch 9 = -1), daily Ap too; apparent time 3.2e-3.
The last 40 rows' centred means hold predictions; in the span `Ctr81 Obs` is the observed mean to 0.1 sfu. A density:
3.0 to 3.1 us, `Exponential` 0.15; ADR 0027's 29 ms day near 85 ms. Tests: the 17 cases' strings, exact; Orekit: points
1e-13; `drivers` vs `CssiSpaceWeatherData` on the pin (edges, storm) exact; ITRF93 5e-8; 300 km day not measured.

## Rejected
- `satkit` 0.25.0: its one `nrlmsise` call reads a process-global space-weather table; F10.7 and Ap cannot be passed.
- Porting Brodowski's C: 2199 lines with tables (satkit's port 2190) for what the crate matches bit for bit. `drivers`
  feature: GFZ data pinned by crate version; `fast`: 11778 of 31680 grid values off the reference, per the crate.
- `SW-All.csv`: Orekit reads only text. CelesTrak's url: wrong hash next day. GFZ: no centred mean; NOAA: 30-day files.
  Predicted rows: forecasting. Daily Ap (Orekit's default): storms act hours late. Apparent time: not the fitted lst.
