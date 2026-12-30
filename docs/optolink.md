# Optolink: the `vitotronic` component

Talks to the controller through its infrared service port with the P300 protocol (also called VS2), 4800 baud 8E2.
Checked on a Vitotronic 200 WO1C (device id 0x204D). Protocol background: the
[openv wiki](https://github.com/openv/openv/wiki).

## Hardware

- An ESP32 board.
- An infrared Optolink head with an infrared LED and a phototransistor at 3.3 V logic level, on two free pins of the
  ESP32 (`tx_pin` GPIO17 and `rx_pin` GPIO16 in the example). The openv wiki has building instructions.
- The port takes one device at a time, so a Vitoconnect has to come off.

## Datapoints

A datapoint is an address, a length, and where the value sits in the block that is read:

| Option | Meaning |
|---|---|
| `address`, `length` | the block to read, at most 32 bytes; entities with the same address and length share one read |
| `value_type`, `offset`, `scale` | a whole number (`u8`, `s8`, `u16`, `s16`, `u32`, `s32`, little-endian) at a byte offset |
| `bit_start`, `bit_length` | a bit field, counted from the top bit of the first byte |
| `status_bit_start`, `status_bit_length` | a sensor status next to the value; anything but 0 makes the sensor unknown |
| `update_interval` | per entity |

[packages/vitotronic-204d.yaml](../packages/vitotronic-204d.yaml) has a set that was checked on one Vitocal 222-A.
Addresses differ between controllers. The `read_raw` action in the example reads any address, so you can check a value
against the controller's display before adding it.

Other types: `text_sensor` with `type: raw` (hex), `enum` (with a `map`), `device_info`, `last_write`, `clock` and
`time_program`.

## Write protection

Reading is harmless. Writing can change how the heating runs and wears the controller's memory, so every write goes
through these checks, whatever asked for it:

1. Only addresses that the YAML declares as a writable entity can be written. There is no action that writes a
   free address.
2. A `number` needs explicit limits, a `select` only takes values from its `map`.
3. The controller must report `expected_device_id`. Otherwise writes stay locked.
4. The `writes_allowed` switch must be on. It is off after the first boot.
5. The current value is read first, and an unchanged value is not written. `min_write_interval` limits writes per
   address and `max_writes_per_day` limits all writes together.
6. The value is read back afterwards. A difference counts as a failed write.
7. Every attempt, also a refused one, goes to the log, to the `last_write` sensor and to the `on_write` trigger.

This also holds for the clock (`type: clock`, which corrects the controller's clock when it drifts from `time_id`) and
for time programmes with `writable: true`, which a lambda changes with `request_day_write(day, "05:00-08:00=3, ...")`.

## Start-up behaviour

While the link is down the component only listens. The controller sends a byte every two seconds or so when it is
ready, and only after two of those does the component start talking. The reason: on the tested WO1C, infrared traffic
during the controller's own start-up could keep it from booting until the ESP32 went quiet. There is one exception.
Thirty seconds after its own boot, and every ten minutes after that, the component sends a single byte to wake a
controller that was left in P300 mode.
