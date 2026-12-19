# Motorized slider-crank demonstrator

A low-cost teaching mechanism for the Theory of Machines laboratory, University of Ibadan.
A NEMA 17 stepper motor turns an acrylic crank at 20 to 60 rpm. An ESP32 serves a phone dashboard that shows
crank angle, slider displacement, speed, velocity and acceleration, and records a CSV file of angle and displacement values.

| Quantity | Value |
|---|---|
| Crank radius r | 88.0 mm (centre to centre) |
| Connecting-rod length l | 270.0 mm (centre to centre) |
| Stroke 2r | 176.0 mm |
| Slider distance from axle at top dead centre, r + l | 358.0 mm |
| Step mode | 1/16 microstepping, 3200 steps per crank revolution |
Note: "The crank holes in this model are 90.0 mm apart. The built crank is 88.0 mm centre to centre, and the firmware and the paper use 88.0 mm."

## Repository layout

- `firmware/slider_crank_esp32/` - ESP32 sketch (`slider_crank_esp32.ino`) and `secrets.example.h`
- `cad/` - full assembly (`Slider_Crank.step`) and 2D drawing (`slider_crank_2D.pdf`)
- `data/` - recorded 20 rpm test run (CSV and Excel), column description and test log
- `docs/` - dashboard screenshots (`docs/`) and notes

## Hardware

| Item | Detail |
|---|---|
| Frame, links, slider | Clear acrylic (PMMA) sheet |
| Motor | NEMA 17, 17HS4401 |
| Driver | A4988 module |
| Controller | 30-pin ESP32 development module |
| Power | 4-cell Li-ion pack (14.8 V nominal) |
| Logic supply | LM2596 buck converter |
| Decoupling | 220 uF electrolytic capacitor across the driver supply |

Wiring used by the firmware:

| Signal | ESP32 GPIO |
|---|---|
| A4988 STEP | 4 |
| A4988 ENABLE (active low) | 18 |
| A4988 MS1, MS2, MS3 (all driven high for 1/16 step) | 19, 21, 5 |
| A4988 DIR | not driven by this firmware; tied to the ESP32 GND (logic low), so the crank turns in one fixed direction |

A4988 SLEEP and RESET are joined by one jumper wire, which keeps the driver out of sleep and reset. The 4.87 V logic rail enters the ESP32 through its 5 V pin.

Safety notes: join all grounds; set the A4988 current limit from the motor rating using a measured reference voltage;
never feed more than 3.6 V to the ESP32 3V3 pin (use the 5 V / VIN pin for a 5 V logic supply).

## Build and upload

1. Install the Arduino IDE and the ESP32 board package, version 3.x (the sketch uses the 3.x timer functions).
2. Install the library **WebSockets** by Markus Sattler.
3. In `firmware/slider_crank_esp32/`, copy `secrets.example.h` to `secrets.h` and set your own access-point name and password.
   `secrets.h` is ignored by git and must never be uploaded.
4. Select the ESP32 board and upload `slider_crank_esp32.ino`.

## Use

1. With the battery off, turn the crank by hand until the connecting rod and the slider axis form a straight line
   (slider farthest from the axle, x = 358.0 mm). This is the zero position because the motor runs open loop.
2. Power the unit and join the ESP32 access point. Open the address printed on the serial monitor (usually `http://192.168.4.1`).
3. Press "set current position as 0 deg", set the speed (20 to 60 rpm) and press start. The speed ramps up from 15 rpm at 90 rpm per second.
4. Use the record button to download a CSV file of the run (columns are described in `data/README.md`).

Commands sent over the WebSocket on port 81: `S<rpm>` sets the target speed, `T` starts or stops, `Z` sets the current position as 0 deg.
Telemetry is sent every 100 ms as JSON with the fields `rpm`, `ang`, `abs`, `pos`, `rail`, `vy`, `vel`, `acc`.

## Equations used by the firmware

x(theta) = r cos(theta) + sqrt(l^2 - r^2 sin^2(theta)); displacement from top dead centre d = (r + l) - x.
Velocity and acceleration use the exact first and second derivatives of x with respect to theta, scaled by the crank speed.

## Limitations

- The motor runs open loop. A missed step shifts the displayed angle without warning, so the unit is a demonstrator, not a measuring instrument.
- The dashboard values are computed from the step count; they are not independent measurements.

## Licence and citation

Code: MIT (`LICENSE`). Drawings, data and documents: CC BY 4.0 (`LICENSE-DESIGN.md`).
To cite this work, use the DOI shown on the Zenodo record for this repository (or GitHub's "Cite this repository" button).

