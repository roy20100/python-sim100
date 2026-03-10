#!/usr/bin/env python3
"""
sim100.py  –  FPS-100 / AP-120B Simulator  (Python translation of SIM100.FTN)

Original:  SIM100 = FPS-100 SIMULATOR = REL. 1.00 , 09/01/79
           Produced by CROCK for PDP-11 on TUE, DEC 04 1979
           Authors at Floating Point Systems Inc.

Python translation preserves all functional behaviour of the original
Fortran 77 code while replacing:
  - RSX-11 / PDP-11 specific I/O calls (SETTY, AREAD, IREAD, FREAD,
    GTFIL, CLFIL, TERM) with standard Python stdin/stdout/file I/O.
  - Fortran COMMON blocks with a Python SimState object.
  - 16-bit-safe byte-array register representation (unchanged from
    original; each multi-bit quantity is a list of 8-bit ints).

Usage:
    python sim100.py

The simulator starts the interactive debugger.  Type '?' or 'H' for help,
or refer to the command summary in sim100_debugger.py.
"""

import sys

def main():
    # Lazy import so module load errors are reported clearly
    try:
        from sim100_debugger import run_debugger
    except ImportError as e:
        print(f"Import error: {e}")
        sys.exit(1)

    run_debugger()


if __name__ == '__main__':
    main()
