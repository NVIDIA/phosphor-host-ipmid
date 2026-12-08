# Sensor identity in SEL responses

A persisted SEL entry can contain a valid `SENSOR_PATH` while its stored
`SENSOR_NUMBER` is unknown. For example, the logger may receive a threshold
assertion before its sensor-number lookup is available. The event and path
remain useful even when the stored number is `0xffff`, which is represented
as `0xff` in the one-byte IPMI SEL sensor-number field.

When serving an entry, resolve every nonempty saved sensor path against the
completed sensor map. A stored `0xff` must not prevent this lookup. This lets
IPMI clients associate the event with the corresponding SDR sensor when the
map becomes available.

Keep the following boundaries:

- A pathless entry retains its stored number.
- An unresolved path or unavailable map produces an unknown number while
  retaining the event.
- Lookup uses completed cached discovery data. Serving a SEL entry must not
  start synchronous discovery.
- Remapping affects the returned sensor number and the IPMB generator's LUN
  bits (9:8), preserving the generator's other bits. It does not rewrite the
  persisted entry, its timestamp, or its event data.
- Software generator IDs do not carry an IPMB LUN. A mapping to LUN 1 or 3
  remains unknown for these generators instead of identifying a LUN 0 sensor.
- Consumers that read persisted `SENSOR_NUMBER` directly still observe the
  original value. They must not assume read-time remapping repaired storage.

The logger and IPMI provider run in separate processes. Warming the provider's
process-local sensor cache does not warm a cache inside the logger. Recovering
the number at read time therefore also covers events whose logger-side lookup
could not resolve the path when the event was created.

Recovery requires the provider's map to be available at the time of the read.
An early read can still return an unknown number; a later read may resolve the
same entry once discovery completes. This does not change the saved record.
