# ESPHome components for Viessmann Vitocal heat pumps

Three independent [ESPHome](https://esphome.io) components that connect a Viessmann Vitocal heat pump with a Vitotronic
controller to Home Assistant, without a cloud service.

| Component | Connection | What it does |
|---|---|---|
| [`vitotronic`](docs/optolink.md) | Optolink, the infrared port on the controller | reads values; changes settings if you allow it |
| [`kmbus`](docs/km-bus.md) | KM-BUS, plug 145 | acts as a Vitotrol 200-A remote control and gives the controller a room temperature |
| [`modbus_sniffer`](docs/outdoor-unit-modbus.md) | Modbus to the outdoor unit, plug 241 | listens in on fan speed, compressor speed, defrosting, mains current |

This is a private project. It is not affiliated with or endorsed by Viessmann.

## Warning

This controls a heating system. You use it at your own risk.

- Wrong settings can leave a house cold, raise the electricity bill or shorten the life of the heat pump. Write down
  the original value of everything you change.
- Two of the three connections are inside the controller, next to mains voltage. Switch the whole heat pump off first. If
  you are not qualified to work on it, have an installer do it. Opening the unit may affect your warranty.
- The addresses and registers were checked on one installation. On another model they can mean something else.

## Tested with

One installation: a Vitocal 222-A with outdoor unit 221.A04 and a Vitotronic 200 type WO1C (device id 0x204D). Other
Vitotronic controllers speak the same Optolink protocol, but need their own list of addresses.

Built with ESPHome 2026.12.2 and ESP-IDF. Older ESPHome versions were not tested.

## Getting started

```bash
git clone https://github.com/bartvanraalte/esphome-viessmann-vitocal.git
cd esphome-viessmann-vitocal/examples
cp secrets.yaml.example secrets.yaml   # then fill in your own values
esphome run vitocal-optolink.yaml
```

- [examples/vitocal-optolink.yaml](examples/vitocal-optolink.yaml): an ESP32 with an infrared head. Read only until you
  add the writable package and turn on "Writes allowed".
- [examples/vitocal-bus-bridge.yaml](examples/vitocal-bus-bridge.yaml): an M5Stack AtomS3 Lite with a KM-BUS and an RS485
  transceiver. Silent on the KM-BUS until you turn on "Vitotrol respond".

Start with the Optolink node: it needs no work inside the heat pump, and it shows whether the other two do what you expect.

To use the components in your own configuration, copy the `components` folder next to your YAML, or point
`external_components` at this repository.

## Known limitations

- One heating circuit was tested. Heating circuits 2 and 3 are not in the packages.
- Heat output, electrical power and energy are the controller's own calculations, not measurements.
- The KM-BUS part may need a larger capacitor on the MikroE board, see [docs/km-bus.md](docs/km-bus.md).
- The EA1 role in `kmbus` is experimental.
- Many registers of the outdoor unit are not decoded.

## Tests

```bash
tests/run.sh             # unit tests on your computer, and validation of the test configurations
tests/run.sh --compile   # also compiles them for the ESP32
```

Needs a C++ compiler and a Python with ESPHome installed (`PYTHON=/path/to/python3` if it is not the default one).

## Sources

- [openv](https://github.com/openv/openv/wiki): the Optolink protocol and the first KM-BUS captures
  ([issue #387](https://github.com/openv/openv/issues/387)).
- [WiFiVitotrol](https://github.com/dumpfheimer/WiFiVitotrol) (NPOSL-3.0): how a Vitotrol answers on the KM-BUS. Used as
  documentation; no code was copied. Short frame captures from its issues serve as test data.
- Coding numbers and plug numbers are those in Viessmann's service manual. No Viessmann files are included.

## Licence

Not chosen yet. Until there is a LICENSE file, no permission to reuse this code is given.
