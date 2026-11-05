#!/usr/bin/env python3
"""D2 rear: set current motor positions to hardware zero with --apply."""
from set_rs06_zero import main
from d2_motor_tools_common import LEG_TARGETS

TARGETS = LEG_TARGETS['rear']

if __name__ == '__main__':
    raise SystemExit(main(fixed_targets=TARGETS))
