# Betaflight Plus

Betaflight Plus is firmware for flight controllers used in multirotor and fixed-wing aircraft. It builds on Betaflight's flight-control, configuration, and target support, with additional flight modes including **MANUAL** and **CRUISE**.

## Flight modes

- **MANUAL** bypasses the PID controller and drives the mixer directly from the pilot's stick inputs. Assign the `MANUAL` mode to an AUX channel in the Betaflight App and verify the behavior carefully on the ground before flight.
- **CRUISE** combines altitude hold with a forward pitch offset. It requires a target built with altitude-hold support, an accelerometer, and an available altitude source. Assign the `CRUISE` mode to an AUX channel. The mode becomes active when altitude hold is active; altitude hold also requires the throttle to have been raised after arming.

Flight modes and available sensors depend on the flight-controller target and its hardware configuration.

## Build firmware

Build commands run from the repository root. The target name is the board name from its target configuration. For example, to build firmware for the DAKE FPV F405:

```bash
make TARGET=DAKEFPVF405
```

To clean generated build output before rebuilding:

```bash
make clean
make TARGET=DAKEFPVF405
```

The firmware image is written to `obj/` with a filename that includes the firmware version and target, for example `obj/betaflight_<version>_DAKEFPVF405.hex`. Run `make help` for available build options. Build requirements and a container-based setup are described in [.devcontainer/README.md](.devcontainer/README.md).

## Build DAKEFPVF405 with magnetometer support

The DAKEFPVF405 target configuration already assigns the magnetometer bus to I2C1 with `MAG_I2C_INSTANCE I2CDEV_1`. Pass `-DUSE_MAG` through `EXTRA_FLAGS` to compile magnetometer support without editing the target configuration:

```bash
make CONFIG=DAKEFPVF405 EXTRA_FLAGS=-DUSE_MAG
```

When `USE_MAG` is enabled, the common target configuration includes the supported magnetometer drivers. Check that the connected sensor is supported, wired to the configured I2C bus, and enabled/configured in the Betaflight App after flashing. If the sensor is connected to a different bus, update `MAG_I2C_INSTANCE` to match the board wiring. Do not enable this option just because the target has an I2C bus; the board must have a compatible magnetometer connected.

## Configure and flash

Use the [Betaflight App](https://app.betaflight.com) to connect to the flight controller, configure receiver and AUX mode ranges, and flash the firmware image produced by the build. Back up the current configuration before flashing and confirm sensor orientation and motor behavior without propellers before flight.

## Development

The repository contains firmware source, platform support, board configurations, libraries, and unit-test/simulator support. See [AGENTS.md](AGENTS.md) for project structure and local development guidance. Useful commands include:

```bash
make help
make TARGET=DAKEFPVF405
make test
```

Contributions and bug reports are welcome. Consult the project's [development documentation](https://www.betaflight.com/docs/development) and [coding style](https://www.betaflight.com/docs/development/CodingStyle) before submitting changes.

## License

Betaflight is open-source software distributed under the GNU General Public License, version 3 or later. See [LICENSE](LICENSE).
