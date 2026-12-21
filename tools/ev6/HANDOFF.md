# EV6 passive handoff audit

Run from the project root with one drive in segment order.

    python -m tools.ev6.export_handoff /path/to/rlog.zst > handoff.csv

The EV6 research process stores handoff_v2 under the existing EV6_XY_V1 envelope. Snapshots repeat events for two seconds so later transmit echoes can update earlier records. Export keeps one record per entry timestamp, side and corner ID. Times use the device monotonic clock in nanoseconds.

- prior_ms is the time since a five-sample run in the provisional side sector group 14–20 under same-side BCW within two seconds. range_m is the last estimated radial range in that run, not longitudinal position.
- echo_ms is the delay to a same-side near-front transmit echo within 500 ms and 1.5 m of the constant-speed prediction. It cannot verify the physical display.
- Empty values mean evidence was missing. A zero delay is valid. object_id belongs only to the corner entry. No shared rear identifier is assumed.

These are timing correlations. They do not establish continuous tracking. No cluster messages or vehicle control outputs are produced by this monitor.
