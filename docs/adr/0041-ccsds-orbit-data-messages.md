# 0041. CCSDS Orbit Data Messages

Status: accepted
Date: 2026-12-12

## Decision
Own code: `apsis_io::ccsds` reads and writes OPM, OEM, OMM in KVN (502.0-B-3; reads 2.0, 3.0; writes 3.0); XML is `Xml`.
Numbers enter SI with one rounding: the reader moves the exponent (`-063.042` km parses as `-063.042e3` m, covariance
by 6); the writer prints the SI value's shortest `{:e}` digits, exponent lowered by 3 or 6: Apsis files re-read to every
f64 bit (NaN, inf: `NonFinite`). Epochs are written as TAI labels with 9 digits, re-read to the ns, and read from
`YYYY-MM-DDThh:mm:ss[.f][Z]` or `YYYY-DDDT...` (digits past 9 must be 0). Writers are pure (`CREATION_DATE` is
`header.created`). Unknown keys, bad numbers or units: `Kvn`. Skipped: Keplerian elements, spacecraft and user-defined
parameters, OMM covariance and other TLE fields, OEM accelerations, `USEABLE_*`, `INTERPOLATION*` (the consumer's).
- `TIME_SYSTEM`: UTC, TAI, TT, GPS via `hifitime`; TDB is ET (NAIF's TDB, ADR 0003). Refused by name (`TimeSystem`):
  UT1, TCB, TCG, GMST, GST, MET, MRT, SCLK, any other. UTC second 60 is `LeapSecond`, as `time::parse_utc`.
- `REF_FRAME`, OPM and OEM: ICRF, GCRF are orientation 1 (ADR 0008; `orekit_arc.py` uses GCRF). EME2000, the one
  conversion: frame bias B (IERS 2010 eq. 5.21, Orekit's EME2000) on r, v, inertial delta-v, covariance. Refused
  (`Frame`): TEME (ADR 0042), TOD, MOD, TDR, GTOD, any ITRF (the BPC's ITRF93 is 14 mas from Orekit's ITRF,
  `orekit_arc.rs`), any other. Written: GCRF for centre 399, else ICRF, else `Unwritable`. OMM: TEME, EARTH, SGP/SGP4.
- `COV_REF_FRAME` absent or `REF_FRAME`, else `CovarianceFrame`. `MAN_REF_FRAME`: RTN is `Axes::Rtn`, `REF_FRAME`
  `Axes::Inertial`, else `ManeuverFrame`. `CENTER_NAME`, both ways, else `Centre`: NAIF names of the `de440s` bodies,
  SOLAR SYSTEM BARYCENTER 0, MERCURY to PLUTO BARYCENTER 1-9, SUN 10, MERCURY 199, VENUS 299, MOON 301, EARTH 399.
```rust
pub struct Header { pub originator: String, pub created: Epoch, pub object_name: String, pub object_id: String }
pub struct OpmManeuver { pub burn: ImpulsiveManeuver, pub duration: Duration, pub delta_mass: f64 } // kg, <= 0
pub struct Opm { pub header: Header, pub state: CartesianState, pub covariance: Option<Covariance>,
    pub maneuvers: Vec<OpmManeuver> } // EstimatedState { state, covariance, Provenance::Given }: the caller's
pub struct OemSegment { pub states: Vec<CartesianState>, pub covariances: Vec<(Epoch, Covariance)> } // one frame
pub struct Oem { pub header: Header, pub segments: Vec<OemSegment> }
pub struct MeanElements { pub epoch: Epoch, pub norad_cat_id: u32, pub mean_motion_rev_per_day: f64, pub eccentricity:
    f64, pub inclination_deg: f64, pub raan_deg: f64, pub arg_of_pericenter_deg: f64, pub mean_anomaly_deg: f64,
    pub bstar_per_earth_radius: f64, pub mean_motion_dot_rev_per_day2: f64, pub mean_motion_ddot_rev_per_day3: f64 }
pub struct Omm { pub header: Header, pub elements: MeanElements } // TEME; file units, as SGP4 takes (ADR 0042)
pub fn read_opm(input: impl Read) -> Result<Opm, CcsdsError>; // read_oem -> Oem, read_omm -> Omm
pub fn write_opm(out: impl Write, m: &Opm) -> Result<(), CcsdsError>; // write_oem(&Oem), write_omm(&Omm)
pub enum CcsdsError { Io(#[from] io::Error), Xml, Version(String), Kvn { line: usize, text: String }, Missing(&'static
    str), LeapSecond { line: usize }, TimeSystem(String), Frame(String), CovarianceFrame(String), ManeuverFrame(String),
    Centre(String), Theory(String), Covariance(#[from] CovarianceError), Unwritable(FrameId), NonFinite } // thiserror
```
`[workspace.dependencies]`: unchanged. Fixtures: annex G-1 to 4, 7 to 9, 11 to 13 (KVN) of the free PDF
https://public.ccsds.org/Pubs/502x0b3e1.pdf (2023, SHA-256 `97d1687b...a49d81`), verbatim but indentation and G-13's
`< intervening ... >`; it states no copyright or licence: committed, figure cited in a `COMMENT`. Orekit 13.1.9 (as
`orekit_arc.py`) reads Apsis-written OPM, OEM, OMM to CSV (TAI labels equal, SI within 1 ulp: it scales after parsing)
and writes the EME2000 OEM checking B (1e-7 m, 1e-10 m/s). Tasks (Rust lines, `crates/apsis-io/`): T1 `tests/ccsds.rs`
(230), `tests/data/ccsds/*`, `tests/data/orekit_ccsds.py`, CSV; T2 `src/ccsds.rs` (200), `src/ccsds/opm.rs` (100),
`src/ccsds/oem.rs` (110), `src/lib.rs`; T3 `tests/ccsds_omm.rs` (90); T4 `src/ccsds/omm.rs` (80).

**Amendment: the OMM is written in UTC.** 502.0-B-3 4.2.4.6: for a TLE-based OMM `TIME_SYSTEM` "shall be 'UTC'", and
readers of SGP4 files may assume it without reading the key (37 s, about 280 km along-track in LEO). `write_omm` writes
`TIME_SYSTEM = UTC` and UTC labels with 9 digits, second 60 inside a leap second; OPM and OEM keep TAI labels. A real
SGP4-XP file (`BTERM`, `AGOM`) is refused as `Theory`, not `Kvn`: the theory is checked before the keys.

## Why
Rule 2. Prototypes `<scratch>/apsis-T-0209/`, annex G-2, G-4 (OPM), G-7 (OMM), G-13 (OEM, 2 covariances): `ccsds-ndm`
0.0.9 read all four right; KVN and XML written back re-read equal to the bit, but G-4 lost its covariance units and text
its zeros (`-063.042`). It takes nonsense frames, time systems, centres and second 60, and fails `cargo deny`:
RUSTSEC-2025-0003 (`fast-float` 0.2.0, segfault, no fix), -2026-0194, -0195 (`quick-xml` 0.39.4), on git main too. Own,
122 lines: all four written back (TAI, exponent form) re-read to equal epoch ns and value bits; text differs in time
system, number form, comments, units. Exponent shift: 0 of 3998018 random f64 lost; dividing by 1e3 and multiplying back
(a crate returning km): 21023 of 1e6. 2e5 ET epochs to labels and back lose 0 ns in TAI, TT, GPS, ET; UTC 2, TDB 160.

## Rejected
- `ccsds-ndm` 0.0.9 (MPL-2.0): a segfault advisory in a parser of downloaded files; 45890 lines for 10 messages.
- `lox-odm` 0.1.0-alpha.6 (MPL-2.0): alpha; `lox-time`, `lox-frames` own time again. `spacelab-ndm` 0.4.1: no OMM.
- XML: `quick-xml` and its advisories; Space-Track, CelesTrak, Orekit offer KVN. UTC, TDB labels: lossy (above).

## Amendment (T-0250): Orekit as second reader, measured
The frame bias keeps IERS 2010 eq. 5.21 as printed (xi0 = -0.016617"). Orekit's EME2000 uses xi0 = psi_bias sin(eps0)
= -0.016617141": 6.8e-13 rad apart, 4.8e-6 m and 4.0e-9 m/s at the fixture's radius (2e-16 with Orekit's digits). The
bound for reading an Orekit-written EME2000 OEM is therefore 1e-5 m and 1e-8 m/s, not 1e-7 m and 1e-10 m/s. Open:
Orekit refuses an Apsis-written SGP4 OMM (`value for key ELEMENT_SET_NO has not been initialized`; `REV_AT_EPOCH` too):
`MeanElements` holds neither, and `read_omm` drops them.
