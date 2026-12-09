# Low-Re validation data

Reference data for the validation matrix (`ideas_for_the_future.md`, section 6). Items: 1 sweep
correction, 2 stall / decambering, 3 Ncrit band, 4 BL / bubble. Compare with
`scripts/validation_compare.py` (`--self-test` for a check).

| Files | Content | Validates | Source |
|---|---|---|---|
| `sd7003_re{060,100,200}k_lift.csv` | alpha_deg, cl (Re 61.2k, 102.2k, 203.4k) | 3, 4 (2D xfoil/strip polars) | UIUC LSAT Vol. 1, `LIFT01.TXT` |
| `sd7003_re{060,100,200}k_drag.csv` | alpha_deg, cl, cd (Re 61.1k, 101.6k, 202.2k) | 3, 4 | UIUC LSAT Vol. 1, `DRAG01.TXT` |
| `e387_re{060,100,200}k_lift.csv` | alpha_deg, cl, cm (Re 60.0k, 100.1k, 200.0k) | 3, 4 | UIUC LSAT Vol. 5, `e387_lift.dat` |
| `e387_re{060,100,200}k_drag.csv` | alpha_deg, cl, cd (Re 59.9k, 99.9k, 199.7k) | 3, 4 | UIUC LSAT Vol. 5, `e387_drag.dat` |
| `coords/sd7003.dat`, `coords/e387.dat` | design coordinates (Selig format) | geometry input | UIUC airfoil coordinate database `https://m-selig.ae.illinois.edu/ads/coord/` |

Each CSV has a `#` header block (citation, URL, licence, conditions, units, extraction). Numbers are
copied unchanged by `scripts/extract_uiuc_lsat.py` from the UIUC zip archives
(`https://m-selig.ae.illinois.edu/pd/pub/lsat/volumeNN.zip`); nothing is hand-transcribed.

## Limitations
- Actual Re differ from the nominal 60k/100k/200k by up to 2 %; SD7003 lift and drag runs have different Re.
- Turbulence intensity is not given in the data files. Do not infer an Ncrit from it; treat the Ncrit
  sweep (item 3) as a band against these data.
- Tunnel-interference corrections are as applied by the UIUC reduction; the drag is a wake-rake average
  (spanwise values dropped here).
- SD7003 `cm` in Vol. 1 is a constant placeholder and was not extracted. E387 Vol. 5 `cm` is included.
- Vol. 4 (NREL, Selig and McGranahan 2004) holds a second clean E387 data set plus tripped cases
  (`volume04/e387_*`); not extracted.
- Licence: UIUC LSAT data are copyrighted but free to use and redistribute if the volume is cited and
  the UIUC Low-Speed Airfoil Test program is stated (README0N.TXT in the archives). The archives'
  README states that the coordinate files are NOT covered by the GPL; no explicit licence was found for
  them. They are small, widely distributed design coordinates; owner to decide whether to keep them in
  the repository. The GPL.TXT / manifest should accompany redistribution (not copied here).

## Not obtained
- **LSB x/c positions vs alpha (McGranahan and Selig 2003, AIAA 2003-4067,
  `https://m-selig.ae.illinois.edu/pubs/McGranahanSelig-2003-AIAA-2003-4067-LRN-Airfoils.pdf`)**:
  separation, transition and reattachment locations exist only as plots (Figs. 5-13; Re 200k, 350k,
  500k; E387, SD7003 among them) with no tables. Not digitised (would be estimated values). Option:
  digitise on request, marking values as digitised with an uncertainty.
- **Finite-wing CL/CD tables at low Re**: none found with numeric tables. Candidates (numeric content
  unverified):
  - Ananda, Sukumar, Selig, AIAA 2012-3026 (AR 4 flat-plate wing, Re 60k-160k): text has only
    figures; no tables.
  - Ananda, Sukumar, Selig, Aerosp. Sci. Technol. 2015 (flat-plate wings AR 2-5, Re 70k-200k): only
    Table 1 (test matrix); no numeric data tables.
  - Ananda, thesis, UIUC 2012, `http://hdl.handle.net/2142/42319` (possible appendix data; not
    checked, page needs a browser).
  - McArthur thesis, USC 2008 (Dryden tunnel, low-Re small wings); not checked.
  - Toppings et al. 2021 (NACA 0018 finite wing); no numeric data checked.
  Ask the authors (e.g. UIUC, G. Ananda) for tabulated data.
