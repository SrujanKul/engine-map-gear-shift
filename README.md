# Engine map and gear shift strategy

## Problem

The fuel consumption of a car with a conventional powertrain depends on where the engine operates. The same power can be
delivered at high speed and low torque or at low speed and high torque, and the specific fuel consumption differs widely between
the two. The gear shift strategy selects this operating point, but it must also leave enough torque in reserve for acceleration.

This project builds a fuel map for a 1.7 L naturally aspirated petrol engine from given volumetric and thermal efficiency data, derives a
fuel-optimal gear map for a six-speed transmission, and evaluates both in a vehicle simulation over the FTP-75 cycle.

## Engine model

Intake manifold pressure is swept at each engine speed. Volumetric efficiency gives the trapped air mass, a stoichiometric
mixture gives the fuel mass, and thermal efficiency gives the indicated work. The brake mean effective pressure follows as

```math
\mathrm{BMEP} = \frac{\eta_{th}\, m_f\, Q_{LHV}}{V_d} + (p_{int} - p_{exh}) - \mathrm{FMEP}(N)
```

where the exhaust pressure is a quadratic function of mass flow and the friction term a quadratic function of speed. Torque
and fuel flow are then interpolated onto a regular grid of speed and torque.

## Gear map

For every pedal position and vehicle speed the engine speed and the required torque are computed in all six gears. The required torque
includes a 10 Nm accessory load. Gears outside the speed range or above the torque limit are rejected, and the remaining gear with the
lowest fuel rate is selected. In gears 2 to 4 the limit is 80 % of the full-load torque, which keeps a 20 % reserve. If no gear can
deliver the demanded power, the gear with the highest available power is used.

## Vehicle simulation

The Simulink model is forward-facing. A PID driver tracks the speed profile, the supervisory block looks up the gear, and
the torque passes through the torque converter, transmission and final drive to the wheels. The wheel force is limited by tyre
traction, including load transfer for the rear-wheel-drive layout.

## Implementation

| File | Purpose |
|---|---|
| `run_ftp.m` | Parameters, simulation, fuel economy and plots |
| `engine_map.m` | Torque and fuel maps from the efficiency data |
| `gear_map.m` | Gear selection over pedal position and speed |
| `optimal_line.m` | Operating point with the lowest fuel rate at each power |
| `powertrain_ftp.slx` | Driver, supervisory control, engine, driveline, wheels and vehicle |

## Running the code

Requires MATLAB and Simulink (R2025b). The engine efficiency data belongs to the course and is not included. `engine_map.m` expects
`data/Fall2026_Part_3.mat` with `vol_eff` over `vol_eff_MAP_in_Pa` and `vol_eff_RPM`, and `Thermo_eff` over
`Thermo_eff_cyl_air_in_kg` and `Thermo_eff_RPM`. Then run `run_ftp`.

## Results

| Simulation | |
|---|---|
| Maximum engine power | 74.3 kW |
| Fuel consumption, FTP-75 | 7.46 L/100 km (31.5 mpg) |
| Peak engine power in the cycle | 38.2 kW |
| Speed tracking error, RMS | 0.05 m/s |

<img src="results/bsfc_map.png" width="440" alt="Fuel map with FTP-75 operating points, full-load torque and optimal line">

Most of the cycle is driven at low power, so the engine stays below 2200 rpm and well under its optimal line for much of the time.
The engine is assumed warm, gear changes are instantaneous, and the result has not been compared with test data.

## Credits

Based on coursework in Advanced and Electrified Powertrains (AuE 6610), Clemson University, Fall 2026. The Simulink model was completed from a
template provided in the course, which included the overall structure, the driver and the torque converter.
