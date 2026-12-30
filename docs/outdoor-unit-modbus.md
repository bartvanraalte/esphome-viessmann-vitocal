# Outdoor unit: the `modbus_sniffer` component

The controller reads and commands the outdoor unit over Modbus RTU. This component listens in on that conversation and
decodes the registers the controller reads anyway. **It never sends.** The component itself is generic: it follows the
reads of one server address on any Modbus RTU bus.

## Hardware

Any RS485 transceiver. The example uses the M5Stack RS485 unit on an AtomS3 Lite (GPIO1 receives, GPIO2 idles high so that
the transceiver never drives the bus). Connect it to plug 241 on the controller board; on the tested heat pump that is the
same bus as X18, where the outdoor unit is connected. A and B are not interchangeable, but swapping them only
gives unreadable data. Leave the termination jumper as you found it.

> **Switch the power of the whole heat pump off before opening the controller** and check that it is off.

## Registers

Bus settings: 19200 baud 8E1, server address 30. The controller reads every register about every 10 seconds. Values are
signed 16-bit.

Viessmann does not publish this map. It was worked out on **one** installation (a Vitocal 222-A with outdoor unit
221.A04) by comparing captures with the values the controller reports over Optolink. "Sure" means it matched
exactly, "likely" means its behaviour fits one explanation. Other models may differ.

| Register | Meaning | Unit of one count | Confidence |
|---|---|---|---|
| 0x0102 | suction gas pressure | 0.01 bar(g) | sure |
| 0x0103 | hot gas pressure | 0.01 bar(g) | sure |
| 0x0105 | secondary flow temperature | 0.01 °C | sure |
| 0x0107 | second temperature on the discharge side | 0.01 °C | likely |
| 0x0108 | suction gas temperature | 0.01 °C | sure |
| 0x0106 | compressor body temperature | 0.01 °C | likely |
| 0x011A | expansion valve opening | 0.01 % | likely |
| 0x011B / 0x011C | superheat, actual / set | 0.01 K | sure |
| 0x0123 | compressor speed, actual | 0.02 % | sure |
| 0x0124 | evaporation temperature | 0.01 °C | sure |
| 0x0126 | condensation temperature | 0.01 °C | sure |
| 0x012F | phase: 7 standby, 2 running, 14 or 9 stopping, 0 restart delay, 4 and 5 defrosting |  | sure |
| 0x0130 | hot gas temperature | 0.01 °C | sure |
| 0x0134 | compressor current, mean of three phases | 0.01 A | sure |
| 0x0135 | DC link voltage | 1 V | likely |
| 0x0136 | mains voltage | 1 V | sure |
| 0x0137 | mains current | 0.01 A | sure |
| 0x0144 | heat output | 1 W | sure |
| 0x0146 | heat taken from the air | 1 W | likely |
| 0x015C | state: 0 off, 1 start requested, 5 starting, 3 running |  | sure |
| 0x0164 | pressure ratio | 0.01 | sure |
| 0x0169 | fan speed | 1 rpm | sure |
| 0x016A | minimum compressor speed at this moment | 0.02 % | likely |
| 0x018A | fan speed | 1 % | sure |
| 0x01B2 / 0x01B3 | inverter temperatures | 0.01 °C | likely |
| 0x01B4 | apparent input power (V × A) | 1 VA | sure |
| 0x01DB | air inlet temperature | 0.01 °C | sure |
| 0x01DF–0x01E1 | compressor phase currents | 0.01 A | likely |
| 0x01E3 | speed the controller asks for; keeps its last value while off | 0.02 % | sure |
| 0x01E4 | speed after the unit's own limits | 0.02 % | sure |
| 0x01F5 | defrost timer: counts down from 1800 while the evaporator is below 0 °C | 1 s | sure |
| 0x1003 | defrost time left | 1 s | sure |

The controller also writes to the unit: 0x0224 is the compressor demand in 0.01 %, 0x0203 the mode (3 ready, 2 run,
0 after a stop) and 0x0216 the fan speed in percent. The component shows such frames only in the log.

## Decoding more registers

`id(outdoor_unit).set_log_frames(true)` in a lambda writes every frame to the log at DEBUG level, about 14 per second.
