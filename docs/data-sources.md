# Data sources

Every number that the models use is in `data/`, next to its source. Most of them also have a 90% range. The range comes from the spread of the sources, or it is a judgement, and the source text says which. A number without a published source starts its text with "Assumption".

| Path | Contents |
|---|---|
| `data/materials.toml` | Materials, stock sizes, and allowances for glue, joints, and landing gear |
| `data/aerodynamics.toml` | Ranges of the aerodynamic model |
| `data/power.toml` | Motors, speed controllers, batteries, and propeller masses |
| `data/propellers.toml` | Propeller shapes, and wind tunnel measurements that the tests use |
| `data/aircraft/` | Published aircraft, with the weights of their parts |

## Airfoils, bodies, and propellers

The aerodynamic and power models, and their tests, use these sources:

- **Airfoils:** M. S. Selig and others, *Summary of Low-Speed Airfoil Data*, volumes 1, 2, 3, and 5, University of Illinois at Urbana-Champaign. Also NACA Report 824.
- **Propellers:** the [UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html), University of Illinois at Urbana-Champaign.
- **Wings, bodies, and V tails:** NACA Technical Notes 614 and 1270, and NACA Reports 540, 586, and 823.
- **Landing gear:** NACA Report 518.
- **Flaps:** NACA Technical Note 763.
- **Whole aircraft in a wind tunnel:** [FliTePlat](https://doi.org/10.1017/aer.2023.61).

## Weighed aircraft

A mass built up from parts needs an allowance for what a drawing leaves out, such as extra glue. That allowance comes from aircraft whose builders weighed the parts and published the result. The table links to each report. The reports belong to their authors, so this repository holds only numbers from them.

| Aircraft | Span | Wing |
|---|---|---|
| [Aetos, first prototype](https://aircargochallenge.de/images/document/26348309/06-xmXxBRwVzn8gRqgyBvuGlQ.pdf) | 2.60 m | Composite shell |
| [Arrow 227](https://ntrs.nasa.gov/api/citations/19930008874/downloads/19930008874.pdf) | 3.05 m | Wood ribs and film |
| [ASAT Daedalus](https://aircargochallenge.de/images/document/26348381/34-cOmSfPGHVplxJe3zsuGDog.pdf) | 2.40 m | Composite shell |
| [AtlantikSolar](https://www.doc.ic.ac.uk/~sleutene/publications/JFR_81hFlight_paper_final-1.pdf) | 5.69 m | Carbon spar, ribs, and film |
| [The Balsa Bullet](https://ntrs.nasa.gov/api/citations/19950006225/downloads/19950006225.pdf) | 2.15 m | Wood ribs and film |
| [Beihang reference solar UAV](https://www.mdpi.com/2226-4310/8/8/228) | 5.70 m | Carbon spar, ribs, and film |
| [Beluga, WPI Design Build Fly 2023](https://digital.wpi.edu/downloads/9s1619481?locale=en) | 1.39 m | Carbon spar, ribs, and film |
| [The Blue Emu](https://ntrs.nasa.gov/api/citations/19940020344/downloads/19940020344.pdf) | 3.05 m | Wood ribs and film |
| [The Bunny](https://ntrs.nasa.gov/api/citations/19940020519/downloads/19940020519.pdf) | 2.81 m | Wood ribs and film |
| [Cajun Jet F2.0](https://aircargochallenge.de/images/document/26348352/28-kXW5mIIV8PG1XNEAmAzrlQ.pdf) | 1.57 m | Composite shell |
| [Cornell Design/Build/Fly 2021-22](https://dbf.engineering.cornell.edu/reports/report_21-22.pdf) | 2.44 m | Carbon spar, ribs, and film |
| [Dawdler](https://ntrs.nasa.gov/api/citations/19900015812/downloads/19900015812.pdf) | 1.52 m | Wood ribs and film |
| [Drag-n-Fly](https://ntrs.nasa.gov/api/citations/19900015814/downloads/19900015814.pdf) | 2.59 m | Wood ribs and film |
| [El Toro](https://ntrs.nasa.gov/api/citations/19920012132/downloads/19920012132.pdf) | 2.54 m | Wood ribs and film |
| [The Elite](https://ntrs.nasa.gov/api/citations/19950006117/downloads/19950006117.pdf) | 2.33 m | Wood ribs and film |
| [Exodus Prime Mover](https://ntrs.nasa.gov/api/citations/19930008614/downloads/19930008614.pdf) | 2.93 m | Wood ribs and film |
| [F-92 Reliant](https://ntrs.nasa.gov/api/citations/19930009197/downloads/19930009197.pdf) | 3.01 m | Wood ribs and film |
| [Georgia Tech fuel cell demonstrator](https://repository.gatech.edu/server/api/core/bitstreams/90d65784-ac48-4d58-bb4d-187cf190a7cf/content) | 6.58 m | Composite shell |
| [Helios '91](https://ntrs.nasa.gov/api/citations/19920011423/downloads/19920011423.pdf) | 3.50 m | Carbon spar, ribs, and film |
| [Hermes CX-7](https://ntrs.nasa.gov/api/citations/19930008867/downloads/19930008867.pdf) | 3.05 m | Wood ribs and film |
| [Icarus Rewaxed](https://ntrs.nasa.gov/api/citations/19950006196/downloads/19950006196.pdf) | 2.24 m | Wood ribs and film |
| [The Initial Guess](https://ntrs.nasa.gov/api/citations/19920010132/downloads/19920010132.pdf) | 2.13 m | Wood ribs and film |
| [Jeff](https://ntrs.nasa.gov/api/citations/19930009161/downloads/19930009161.pdf) | 3.05 m | Wood ribs and film |
| [Julie, WPI fixed wing team 2](https://digital.wpi.edu/downloads/c247dv560?locale=en) | 1.83 m | Composite shell |
| [LEEUAV](https://ubibliorum.ubi.pt/entities/publication/e3c78972-13a3-4e45-8f9b-188449c82c32) | 4.53 m | Carbon spar, ribs, and film |
| [Nood Rider 821](https://ntrs.nasa.gov/api/citations/19920012131/downloads/19920012131.pdf) | 2.13 m | Wood ribs and film |
| [The Pale Horse](https://ntrs.nasa.gov/api/citations/19920017192/downloads/19920017192.pdf) | 2.44 m | Wood ribs and film |
| [The Penguin](https://ntrs.nasa.gov/api/citations/19900015813/downloads/19900015813.pdf) | 2.13 m | Wood ribs and film |
| [Project Phoenix, WPI Design Build Fly 2024](https://digital.wpi.edu/downloads/8336h604j?locale=it) | 1.49 m | Carbon spar, ribs, and film |
| [SunSailor 1](http://www.aerospace.org.il/events/IACAS47-208-final.pdf) | 4.20 m | Carbon spar, ribs, and film |
| [Tina, WPI Goat Works](https://digital.wpi.edu/downloads/h415pc14n?locale=en) | 1.28 m | Wood ribs and film |
| [UBI Aeronautics Team Bock](https://aircargochallenge.de/images/document/26348325/13-WuMIKRcv9tc6bAkWNCo0hw.pdf) | 2.92 m | Composite shell |
| [Xtra2 UPV XTRA28 Lince](https://aircargochallenge.de/images/document/26348297/02-j26SiqGeuvtQe-38uw651Q.pdf) | 2.38 m | Composite shell |

Each aircraft has a folder in `data/aircraft/` with up to three files:

- `inputs.toml` has the dimensions, materials, loads, and equipment as the report prints them.
- `airframe.toml` has the same facts in SI units and in one format, for the weight model. The Cajun Jet does not have this file.
- `measured.toml` has the weights.

Every value in `inputs.toml` and `measured.toml` gives its page in the PDF. Where a report gives two different values for the same thing, the file keeps both.
