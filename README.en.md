# MODUS

[日本語](README.md)

We’re **TachikawaGlazers**, a high school team in Japan building a CanSat for the autonomous comeback event at the 23rd Tanegashima Rocket Contest. Once the rover lands by parachute, its job is to find its bearings and drive to a red cone on its own.

![3D model of the CanSat rover with spiral-spoke wheels](hardware/images/rover-render.png)

The rover measures 142 mm in diameter when stowed. Spiral spokes help the wheels absorb the impact of landing. Our navigation design uses GPS and a nine-axis motion sensor to approach the target, then a camera to locate the cone.

We’re also exploring how to adapt the rover for field research. Our concept, **MODUS** (Modular Open-source Deployable Utility System), would let us swap sensors and running gear to suit the terrain and the measurements we want to take.

## Design and software

The [technical overview](docs/cansat-overview.md) explains how the rover is designed to navigate and why we increased the parachute diameter from 800 to 1,300 mm. Most of the documentation is in Japanese.

| Resource | What you’ll find |
|---|---|
| [Contest documents](docs/README.md) | Original design proposal and subsequent changes |
| [Hardware](hardware/README.md) | Chassis, prototype tire models, PCB layout and electrical diagrams |
| Parts lists | [Rover](bom/cansat.csv) and [mainboard](bom/mainboard.csv) |
| [Software](software/README.md) | How to configure, run and test the Python code for the Raspberry Pi |
| [Simulation](simulation/README.md) | Simulink models for descent and differential drive |

Read the [safety notes](SAFETY.md) before working on the rover. To share test results or suggest changes, see [Contributing](CONTRIBUTING.md).

## Licenses

We use CERN-OHL-S-2.0 for hardware, MIT for code and CC BY 4.0 for documentation and data. See the [license guide](LICENSE.md) for details and the [third-party notices](NOTICE.md) for exceptions.
