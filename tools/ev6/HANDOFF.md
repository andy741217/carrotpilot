# EV6 passive handoff audit

Run from the project root with one drive in segment order.

    python -m tools.ev6.export_handoff /path/to/rlog.zst > handoff.csv

The EV6 research process stores handoff_v2 under the existing EV6_XY_V1 envelope. Snapshots repeat events for two seconds so later transmit echoes can update earlier records. Export keeps one record per entry timestamp, side and corner ID. Times use the device monotonic clock in nanoseconds.

- prior_ms is the time since a five-sample run in the provisional side sector group 14–20 under same-side BCW within two seconds. range_m is the last estimated radial range in that run, not longitudinal position.
- echo_ms is the delay to a same-side near-front transmit echo within 500 ms and 1.5 m of the constant-speed prediction. It cannot verify the physical display.
- Empty values mean evidence was missing. A zero delay is valid. object_id belongs only to the corner entry. No shared rear identifier is assumed.

These are timing correlations. They do not establish continuous tracking. No cluster messages or vehicle control outputs are produced by this monitor.

The passive monitor also records id8 (experimental bits 44..51) alongside the original seven-bit object_id. Its short-motion branch accepts three increasing positions over at least 50 ms with a 0.15 m advance and a velocity consistency check. This branch is disabled in the normal display detector.

sweep contains [milliseconds relative to entry, sector index, raw range] for each complete group of sectors 14..48. sweep_ok is a continuity screen for the nearest return, not a vehicle classification or proof of a shared ID. A missing sweep means no eligible prior run. A false result includes gaps, short runs and jumps. A true result can still switch reflectors.
