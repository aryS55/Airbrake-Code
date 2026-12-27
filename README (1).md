# Model Rocket Active Airbrake System

Three servo-driven drag fins that open during coast to hold a model rocket to a **750 ft (228.6 m)** target apogee. This repository holds the Arduino flight code and the MATLAB simulations.

> **Status: experimental.** See [Known issues](#known-issues) before flying.

## Contents

| Path | Description |
|---|---|
| `Airbrake_code/Airbrake_code.ino` | Flight controller |
| `MATLABTesting/AirbrakeSimulation.m` | Closed-loop airbrake simulation |
| `MATLABTesting/NoAirbrakeTest.m` | Baseline flight without airbrakes |
| `MATLABTesting/predictedApogeeFunction.m` | Apogee prediction by forward integration |
| `MATLABTesting/ThrustFunction.m` | Average-thrust motor model |
| `MATLABTesting/DragFunction.m` | Drag force calculation |

## How the flight code works

1. **Sense:** reads BMP280 altitude, applies a 5-sample moving average, then estimates velocity and acceleration.
2. **Detect launch:** waits for velocity above 15 m/s on 3 readings in a row.
3. **Predict:** while coasting (climbing and slowing), simulates the rest of the climb for different fin angles.
4. **Control:** picks a fin angle (0° to 42.15°) predicted to keep apogee at or below the target, searching near the previous angle first. If none can, it opens fully.
5. **Finish:** after 3 negative velocity readings, saves the maximum altitude to EEPROM, closes the fins and stops.

## Hardware

| Part | Connection |
|---|---|
| BMP280 barometer | I2C, address `0x76` |
| MG90S servo | Pin 9 |
| SD card module | SPI, chip select pin 10 |

The code is written for an Arduino Nano. [Parts spreadsheet](https://docs.google.com/spreadsheets/d/1zvrcIZWPvoYLU8WT9fTJuPD0JaqI2lauf-v_g7fgqz8/edit?usp=sharing)

## Getting started

1. Install the `Adafruit BMP280` library. `Wire`, `Servo`, `EEPROM`, `SPI` and `SD` come with the Arduino IDE or its standard libraries.
2. Set your rocket's values in the sketch: `rocketCd`, `rocketArea`, `rocketDryMass`, `targetApogeeAGL_m` and the fin tables.
3. Upload, then open the Serial Monitor at 115200 baud. The sketch waits for a serial connection on boards with native USB.
4. On startup, check that the servo sweeps through every fin angle.

Each flight is logged to a new `FLTnnn.CSV` file on the SD card.

## Known issues

- **Loop timing:** the code assumes a 0.05 s loop, but sensor reads, calculations and SD writes add to the delay. This affects velocity, logged time and apogee prediction.
- **Simulation and flight code differ:** `AirbrakeSimulation.m` multiplies fin area by 2.5, stops at 38°, models servo lag and uses a 457.2 m (1500 ft) target.
- **Motor values differ** between `AirbrakeSimulation.m` and `NoAirbrakeTest.m`.

## Safety

Follow your rocketry association's safety code, use certified motors within your certification level, and ground test thoroughly before flight.

AI assisted with code and documentation.
