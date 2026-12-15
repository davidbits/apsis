# Sentinel-1C fixture (ADR 0048)

Contains modified Copernicus Sentinel data 2026. Notice required by the EU legal notice
(https://sentinels.copernicus.eu/documents/247904/690755/Sentinel_Data_Legal_Notice): the data are adapted
(converted from ITRF2020 to GCRF, resampled to 300 s).

- `s1c.py`: the generator; it names the 25 EOF files (22 AUX_RESORB, 3 AUX_POEORB of `s1-orbits`) with URL and SHA-256.
- `observations.jsonl`: 516 ADR 0044 `observe` position lines from RESORB, GCRF, UTC, sigma 0.1 m, source `s1c`.
  JSON cannot hold a comment, so this notice stands for the file.
- `truth.csv`: POEORB in GCRF, the comparison for the test only; `#` lines are comments, then `et_s,kind,...` rows.

Regenerate (`orekit_jpype` 13.1.9.1, Java 21; the EOF files leave the bucket after 90 days, the CDSE keeps them):

    python -I apps/apsis-cli/tests/data/s1c/s1c.py --eof-dir <dir of the 25 files> --orekit-zip <orekit-data-main.zip>

The output is byte-identical on rerun. Every hash is checked first.
