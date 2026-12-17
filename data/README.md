# Test data

| File | Contents |
|---|---|
| `crank_data_20rpm.csv` | One recording from the dashboard at a target speed of 20 rpm (219 rows, 22.1 s, about 7.3 crank revolutions) |
| `crank_data_20rpm.xlsx` | The same data as an Excel workbook |
| `test_log.md` | Conditions for each recording |

## Columns

| Column | Meaning | Unit |
|---|---|---|
| `time_ms` | Time since the recording started | ms |
| `rpm` | Crank speed shown on the dashboard | rpm |
| `angle_deg` | Crank angle, 0 at top dead centre (slider farthest from the axle) | degrees |
| `distance_from_axle_mm` | Slider-pin distance from the crank axle, x = r cos(theta) + sqrt(l^2 - r^2 sin^2(theta)) | mm |
| `stroke_displacement_mm` | Slider displacement from top dead centre, d = 358.0 - x | mm |
| `position_on_rail_mm` | Slider position along the rail, x - 60.0 | mm |

## Checks made on this file

- Mean crank speed over the whole run: 19.96 rpm (7.34 revolutions in 22.07 s), against the 20 rpm target.
- `distance_from_axle_mm` agrees with the kinematic equation for r = 88.0 mm and l = 270.0 mm to within 0.12 mm.
  The firmware computes it from the step count, so this confirms the equation is implemented correctly. It is not an independent measurement.
- Logging interval is irregular (4 to 198 ms, mean 101 ms). Do not estimate velocity by differencing this file.

