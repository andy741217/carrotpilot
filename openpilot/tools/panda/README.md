# Panda IRQ diagnostics

The report reads a local RLOG and summarizes Panda fault flags, CAN interrupt
rates and error counters. A fault flag may remain set after the event that
triggered it. Counter decreases can indicate a reset or wrap.

Run from the repository root in the openpilot Python environment.

    python3 openpilot/tools/panda/irq_fault_report.py /path/to/rlog.zst

The optional `--irq-limit` compares sampled rates with a supplied threshold.
For the STM32H7 build at the Panda revision below, the configured CAN limit is
16000 calls per second. Samples can miss a short-lived burst.

    python3 openpilot/tools/panda/irq_fault_report.py /path/to/rlog.zst --irq-limit 16000

## Optional firmware diagnostic patch

The patch targets Panda commit `bb6cef0d604324b515f60f48cf1aba281b3f4e9d`.
It adds the configured limit and fault mask to the existing overrun log.
It does not change fault handling, CAN safety limits or steering output.
It does not repair an unknown hardware or bus fault.

Check the Panda revision and working tree before applying the patch in a
development checkout. The patch is not applied automatically.

    git -C panda rev-parse HEAD
    git -C panda status --short
    git -C panda apply --check ../openpilot/tools/panda/patches/bb6cef0-irq-diagnostics.patch

Firmware changes require a separate build and bench validation before any
deployment. This directory does not flash the device.

Run the report unit tests with

    python3 -m unittest discover -s openpilot/tools/panda -p 'test_*.py'
