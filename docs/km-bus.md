# KM-BUS: the `kmbus` component

Answers the controller as a Vitotrol 200-A remote control, so it takes a room temperature from Home Assistant into its
heating curve. Tested on a Vitotronic 200 WO1C. Without `transmit: true` the component only listens.

The protocol knowledge comes from [WiFiVitotrol](https://github.com/dumpfheimer/WiFiVitotrol) and
[openv issue #387](https://github.com/openv/openv/issues/387), checked against captures from a WO1C. The code is new.

## Hardware

- An ESP32. The example uses an M5Stack AtomS3 Lite.
- A TSS721 based M-Bus **slave** transceiver. The example uses the MikroE M-Bus Slave Click (MIKROE-4137).
  **Never use an M-Bus master module**: it puts its own voltage on the bus and fights the controller.
- Power the ESP32 from its own 5 V supply. The bus cannot feed it.

| Click pin | AtomS3 Lite |
|---|---|
| 3.3V | 3V3 (not 5 V) |
| GND | GND |
| RX (output of the Click) | GPIO6, `rx_pin` |
| TX (input of the Click) | GPIO5, `tx_pin` |

The bus side goes to plug 145 on the controller board. The polarity of the two wires doesn't matter.

> **Switch the power of the whole heat pump off before opening the controller**, including the electric heater, and
> check that it is off. The board next to the low-voltage plugs carries mains voltage.

### The Click may need a larger capacitor

On the tested board the Click could not sustain a full answer: its bus-side supply collapsed halfway, which shows as
echo errors and a controller that keeps asking for the id. A 47 µF capacitor across C1 (the storage capacitor on the
TSS721's STC pin, + on the STC side) fixed the Vitotrol role. For the longer EA1 answers 470 µF was needed. Check this
against the schematic of your board revision first.

## Controller settings

| Coding | Value | Meaning |
|---|---|---|
| 2003 | 1 | remote control present, its room sensor is used |
| 200B | not 0 | room influence on; 2 = in normal mode |
| 200A | your choice | how strongly a room temperature difference shifts the flow temperature |

Write down the old values first. To go back, turn `respond` off and set 2003 to 0.

## Fail-safe

The node goes silent when it has had no valid room temperature from a connected Home Assistant for `timeout` (30 minutes
by default), or when the `respond` switch is off. The controller then drops the remote control and runs on its plain
heating curve. In a test this took about four minutes. Values outside 10–30 °C are never sent.

`desired_temperature` is optional. When it is set, the controller takes it over as its own normal room setpoint, in
whole degrees rounded down.

## EA1 (experimental)

The component can also answer as an EA1 extension (external demand, block, 0–10 V input). No capture of a real EA1 was
available; this was found by experiment and is not in use on the tested installation:

- coding 7010 = 1 makes the controller look for an EA1 on slot 0x12;
- it accepts one that reports 0x15 in register 0xF9;
- register 0x21 bit 1 is DE2 (block with the default codings), bit 2 is DE3 (demand), register 0x22 is the 0–10 V input
  as a raw byte whose scale is unknown.

Set registers with `id(kmbus_bus).ea1_set_registers(address, {values})`. The `ea1_respond` switch is off after every boot.

## Frames

`[class to][class from][command][length][slot][01][data…][CRC low][CRC high]`, 1200 baud 8E1. The length counts the whole
frame and the CRC is CRC-16/KERMIT. The controller expects an answer within a few milliseconds, so the bus runs in its own
task. The files `codec.h`, `vitotrol.h` and `ea1.h` describe each frame.
