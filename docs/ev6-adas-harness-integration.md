# EV6 ADAS harness compatibility

Target baseline is sunnypilot `dev-chestnut` at
`ee6d89ef64548ef45e19914f6d0a28256b692c6f`. The Carrot reference is
`ajouatom/openpilot:carrot-wip` at `afc25184a74d5fd6d6706c1d1fb35dbd059614ed`.
The supplied EV6 capture was recorded on the owner's fork at
`ab8ae070b08d6936dd68394a4d29d532b02bcfe1`. Its Carrot configuration used
HDA2, Camera SCC, openpilot longitudinal, cluster display, radar tracks and
Panda/SPAS indicator output.

## Offline verification

From the sunnypilot checkout, with its Python environment active, run

```sh
python -m openpilot.tools.hyundai.ev6_harness_audit /path/to/ev6-rlog.zst
```

The command reads receive frames on Panda buses 0–2. It excludes TX echoes and
forwarded copies and reports fork-specific events that the sunnypilot schema
cannot decode. It tests parameter construction for a known EV6 candidate and
the observed fingerprint. It does not replay ignition-time fingerprinting
or simulated vehicle controls, and it does not transmit CAN or flash hardware.

The supplied capture has LKA on bus 1, LFA and SCC on bus 2, and cruise buttons
on bus 0. The target sunnypilot host selects Camera SCC with E-CAN on 0, A-CAN
on 1 and camera on 2. Its steering path is the LFA path because it does not
observe LKA on the camera bus. Both stock-cruise and alpha-longitudinal
parameter construction succeed. The resulting safety profiles use
`hyundaiCanfd` params `9` and `13`, respectively. Carrot recorded a
different profile, `34845`, so its firmware parameter word cannot be reused.

The target baseline Hyundai CAN-FD safety suite passed 3,210 tests with 554
skips and 3,743 passing subtests. This is a baseline result for the included
SP safety modes.

## Integration still requiring validation

- **Base harness and cruise.** Compare startup fingerprints, stock cruise
  button and pedal transitions, steering address and bus, and disengagement
  results. Verify stock cruise first and test alpha longitudinal separately.
- **Carrot instrument cluster.** The recorded EV6 uses the ADRV display path.
  Instrument messages depend on Carrot template decoding, counters and
  firmware forwarding. This capture includes ADRV 0x1ea on the camera bus.
  Sunnypilot recognizes Camera SCC, but does not set its CCNC flag because
  the capture does not include its expected 0x161/0x162 pair.
- **Corner radar and radar tracks.** The Carrot DBCs and track outputs need to
  be mapped to sunnypilot's radar interface before they can feed production
  planning. Validate decoded readings and freshness before any lead-selection
  changes.
- **Navigation ATC.** If brought over, integrate route guidance separately
  from physical indicator output. Preserve sunnypilot's existing indicator
  behavior.

Carrot's Panda/SPAS automatic indicator output is outside this branch's
scope. The recorded indicator settings describe the reference vehicle.

The branch currently contains the passive audit only. Acceptance requires
host and Panda safety tests plus parked device verification. The capture
alone cannot demonstrate sunnypilot control on the actual vehicle.
