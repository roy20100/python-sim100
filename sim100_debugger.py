"""
sim100_debugger.py  –  Interactive debugger for the AP-120B / FPS-100 simulator.

Replaces the RSX-11 / PDP-11 specific I/O calls (SETTY, AREAD, IREAD, FREAD,
GTFIL, CLFIL, NUMOUT, etc.) with portable Python equivalents that use standard
stdin / stdout.

Command set (matches original APD):
  R <addr>  – run from address
  P         – proceed (continue from breakpoint)
  Q <n>     – set breakpoint counter
  B <type> <addr> – set breakpoint
  D         – delete breakpoints
  S <n>     – step (halt after n instructions)
  F <n>     – floating-point I/O mode
  V <n>     – PS field I/O mode
  L         – list breakpoints
  E <type> <addr> – examine memory/register
  .         – re-examine current location
  +         – increment and examine
  -         – decrement and examine
  I         – reset (IORST)
  C <val>   – change current location
  Z         – zero all memories
  N <radix> – set radix (8/10/16)
  H <radix> – same as N
  O <n>     – set offset register
  M <n>     – set memory speed (1 or 2)
  X         – exit
  T         – show elapsed time
  Y <type> <addr> – yank (load) data from file
  W <type> <start> <end> – write data to file
  G         – load APLOAD binary
  U I1 I2 I3 – set supervisor mode bits
  A <dev> <psa> – set I/O interrupt breakpoint
"""

import sys
import os
import struct
import threading

from sim100_utils import (rmov, movprt, lshft, tcadd, negate, lcom, land,
                           mread, mwrit, split, unpkrg, pakrg,
                           iand16, ior16, inot16, iadd16, irsh16, ilsh16)
from sim100_fp import fpinpt, fpout
import sim100_mem as mem
from sim100_apsim import SimState, run_apsim, intrpt

# ---------------------------------------------------------------------------
# TERM  -  non-blocking Ctrl-E / Ctrl-C interrupt flag
#
# On the PDP-11, TERM polled the hardware terminal status register and the
# front-panel switch register MSB.  Ctrl-E (ASCII ENQ, 0x05) interrupted a
# running program and returned control to the debugger.
#
# Strategy:
#   1. A background daemon thread opens /dev/tty in cbreak mode (characters
#      delivered immediately, but NOT raw -- signals and line-editing on the
#      main stdin are unaffected) and watches for Ctrl-E (0x05).
#   2. While APSIM is running we also install a SIGINT (Ctrl-C) handler so
#      the user can break with Ctrl-C if Ctrl-E is unavailable (Windows, pipe).
#      Outside of a run Ctrl-C retains normal Python behaviour.
# ---------------------------------------------------------------------------

_TERM_FLAG      = False
_TERM_LOCK      = threading.Lock()
_CBREAK_STARTED = False


def _term_cbreak_thread():
    """Watch /dev/tty in cbreak mode for Ctrl-E without affecting input()."""
    global _TERM_FLAG
    try:
        import tty, termios, select
        fd = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK)
        old = termios.tcgetattr(fd)
        new = termios.tcgetattr(fd)
        new[3] &= ~(termios.ICANON | termios.ECHO)
        new[6][termios.VMIN]  = 1
        new[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, new)
        try:
            while True:
                r, _, _ = select.select([fd], [], [], 0.2)
                if r:
                    ch = os.read(fd, 1)
                    if ch == b'\x05':      # Ctrl-E
                        with _TERM_LOCK:
                            _TERM_FLAG = True
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            os.close(fd)
    except Exception:
        pass


def _start_term_thread():
    """Start Ctrl-E listener (cbreak /dev/tty, non-destructive to input)."""
    global _CBREAK_STARTED
    if _CBREAK_STARTED:
        return
    try:
        import tty, termios, select  # noqa
        t = threading.Thread(target=_term_cbreak_thread, daemon=True)
        t.start()
        _CBREAK_STARTED = True
    except (ImportError, OSError, Exception):
        pass   # Windows or no /dev/tty: fall back to Ctrl-C only


def _sigint_handler(sig, frame):
    """SIGINT handler active only while APSIM is running."""
    global _TERM_FLAG
    with _TERM_LOCK:
        _TERM_FLAG = True


def term():
    """
    Return 1 if Ctrl-E or Ctrl-C (during a run) was pressed, else 0.
    Clears the flag on read.
    """
    global _TERM_FLAG
    with _TERM_LOCK:
        if _TERM_FLAG:
            _TERM_FLAG = False
            return 1
    return 0


# ---------------------------------------------------------------------------
# Symbol tables  (from DBGSYM block data)
# ---------------------------------------------------------------------------

# Command characters (26 commands)
COMMANDS = list('RQBDSFVLE.+-ICPZNYWOMXTUAg')  # index 0-25

# Memory / register names (2-char strings, padded to 4 chars in two parts)
REG_NAMES = [
    'PS', 'MD', 'TM', 'DPX','DPY','IO', 'SP', 'SRS',
    'MA', 'TMA','DPA','PSA','SPD','STAT','DA','SWCH',
    'LGTS','MDR','TMR','MI',
    'DPBS','INBS','PNBS','SPFN','FLAG',
    'SRA', 'FA', 'FM', 'M1', 'M2', 'A1', 'A2',
    'DPIX','DPIY','SMA','ST2','ST3','IMSK','CCTR','CCST','CCTL',
]

# Data types per register:  1=16-bit, 2=38-bit, 3=64-bit
REG_TYPES = [
    3,2,2,2,2,2,1,1,1,1,1,1,1,1,1,1,1,2,2,2,2,2,1,1,1,1,
    2,2,2,2,2,2,2,2,1,1,1,1,1,1,1,
]

# Pointers (0-based byte offsets into APREG) for each register past NMEM
# Fortran L(1..33) values were 1-based byte indices; converted here
REG_OFFSETS = [
    0,2,4,6,8,10,12,14,16,18,24,30,36,42,48,
    50,52,54,56,62,68,74,80,86,92,98,104,106,108,110,112,114,116,
]

# Field names (24 per instruction word)
FIELD_NAMES = [
    'D','SOP','SH','SPS','SPD','FADD','A1','A2','COND','DISP',
    'DPX','DPY','DPBS','XR','YR','XW','YW','FM','M1','M2',
    'MI','MA','DPA','TMA',
]

NMEM = 8   # memories addressable by location (PS,MD,TM,DPX,DPY,IO,SP,SRS)
NREG = 41  # total accessible registers including the above

# ---------------------------------------------------------------------------
# Utilities
# ---------------------------------------------------------------------------

def numout(val, radix):
    """Format an integer as a 6-character string in the given radix."""
    if val < 0:
        val += 65536
    if radix == 16:
        return format(val, '06X')
    elif radix == 8:
        return format(val, '06o')
    else:
        return format(val, '6d')


def _read_int(prompt, radix):
    """Read an integer from the user in the given radix."""
    while True:
        try:
            raw = input(prompt).strip()
            if not raw:
                return 0
            return int(raw, radix if radix != 10 else 10)
        except (ValueError, EOFError):
            return 0


def _read_float(prompt):
    """Read a floating-point number from the user."""
    while True:
        try:
            raw = input(prompt).strip()
            if not raw:
                return 0.0
            return float(raw)
        except (ValueError, EOFError):
            return 0.0


def _read_token(prompt):
    """Read a 1-2 character token."""
    try:
        return input(prompt).strip()[:2].upper()
    except EOFError:
        return ''


# ---------------------------------------------------------------------------
# APREG <-> SimState field sync
#
# APSIM keeps live state in named SimState fields.  The debugger accesses
# them directly through _REG_FIELDS -- no intermediate APREG copy needed.
# Derived from the Fortran COMMON block declaration order / L() DATA array.
# ---------------------------------------------------------------------------

# (debugger_name, SimState_field, width_bytes)
# Order matches REG_NAMES[NMEM:] exactly.
_REG_FIELDS = [
    ('MA',   'MA',     2),  # opn=9
    ('TMA',  'TMA',    2),  # opn=10
    ('DPA',  'DPA',    2),  # opn=11
    ('PSA',  'PSA',    2),  # opn=12
    ('SPD',  'SPD',    2),  # opn=13
    ('STAT', 'STATUS', 2),  # opn=14
    ('DA',   'DA',     2),  # opn=15
    ('SWCH', 'SWITCH', 2),  # opn=16  front-panel (read-only)
    ('LGTS', 'LIGHTS', 2),  # opn=17  front-panel lights (read-only)
    ('MDR',  'MDR',    6),  # opn=18
    ('TMR',  'TMR',    6),  # opn=19
    ('MI',   'MI',     6),  # opn=20  MD write register
    ('DPBS', 'DPBS',   6),  # opn=21
    ('INBS', 'INBS',   6),  # opn=22
    ('PNBS', 'PNLBS',  2),  # opn=23
    ('SPFN', 'SPFN',   2),  # opn=24
    ('FLAG', 'FLAG',   2),  # opn=25
    ('SRA',  'SRA',    2),  # opn=26
    ('FA',   'FA',     6),  # opn=27
    ('FM',   'FM',     6),  # opn=28
    ('M1',   'M1',     6),  # opn=29  multiplier input 1
    ('M2',   'M2',     6),  # opn=30  multiplier input 2
    ('A1',   'A1',     6),  # opn=31  adder input 1
    ('A2',   'A2',     6),  # opn=32  adder input 2
    ('DPIX', 'DPXW',   6),  # opn=33  DP X write register
    ('DPIY', 'DPYW',   6),  # opn=34  DP Y write register
    ('SMA',  'AMA',    2),  # opn=35  active MA (supervisor MA address)
    ('ST2',  'STAT2',  2),  # opn=36
    ('ST3',  'STAT3',  2),  # opn=37
    ('IMSK', 'IMASK',  2),  # opn=38
    ('CCTR', 'CCTR',   2),  # opn=39  clock counter (read-only)
    ('CCST', 'CCST',   2),  # opn=40  clock status
    ('CCTL', 'CCTL',   2),  # opn=41  clock control
]

# Registers that are read-only (C silently ignored)
_REG_READONLY = frozenset(['SWCH','LGTS','MDR','TMR','MI','DPBS','INBS',
                            'PNBS','FA','FM','M1','M2','A1','A2',
                            'DPIX','DPIY','CCTR'])


def _reg_field(opn):
    """Return (SimState_field_name, width) for register opn > NMEM."""
    idx = opn - NMEM - 1
    if 0 <= idx < len(_REG_FIELDS):
        _, fname, w = _REG_FIELDS[idx]
        return fname, w
    return None, 0


def _reg_name(opn):
    """Return the debugger name for register opn > NMEM."""
    idx = opn - NMEM - 1
    if 0 <= idx < len(_REG_FIELDS):
        return _REG_FIELDS[idx][0]
    return '??'


# No-op stubs kept so call sites compile without change
def _sync_to_apreg(st):   pass
def _sync_from_apreg(st): pass


# ---------------------------------------------------------------------------
# Register access helpers
# ---------------------------------------------------------------------------

def _get_reg(st, opn, locv, reg):
    """Read a register/memory into reg (list of bytes)."""
    if opn <= NMEM:
        _mem_read(st, opn, locv, reg)
    else:
        fname, w = _reg_field(opn)
        fld = getattr(st, fname, None) if fname else None
        if fld is not None:
            for i in range(min(w, len(reg))):
                reg[i] = fld[i] if i < len(fld) else 0


def _put_reg(st, opn, locv, reg):
    """Write reg into a register/memory."""
    if opn <= NMEM:
        _mem_write(st, opn, locv, reg)
    else:
        dbg_name = _reg_name(opn)
        if dbg_name in _REG_READONLY:
            return   # silently ignore writes to read-only registers
        fname, w = _reg_field(opn)
        fld = getattr(st, fname, None) if fname else None
        if fld is not None:
            for i in range(min(w, len(fld))):
                fld[i] = reg[i] if i < len(reg) else 0


def _dp_effective(st, pad, locv):
    """
    Resolve a DP pad address with the DPA window register.

    The AP-120B exposes 32 floating-point locations per pad (DPX / DPY).
    The debugger address 'locv' is a user-visible offset in the range
    -4 .. +27 (i.e. DPA_window - 4 .. DPA_window + 27 clamped to 0-31).
    The DPA register (bits 1-0 of the 2-byte DPA APREG field) selects a
    base that is a multiple of 8, giving the four possible 8-word windows:
      DPA=0 -> base 0,  DPA=1 -> base 8,  DPA=2 -> base 16, DPA=3 -> base 24
    The small read/write indexes (-4..+3) relative to DPA are handled the
    same way in hardware; here we just present the full 32-word space and
    let the user supply a 0-based absolute address directly in the debugger
    (matching how the original APD displayed DPX/DPY examine output).
    Clamp to valid range 0-31.
    """
    return max(0, min(31, locv))


def _mem_read(st, opn, locv, reg):
    """Read from one of the 8 addressable memories."""
    if opn == 1:   mem.psmem(1, locv, reg)
    elif opn == 2: mem.mdmem(1, locv, reg)
    elif opn == 3: mem.tmmem(1, locv, reg)
    elif opn == 4:                                  # DPX  - 32 x 38-bit
        ea = _dp_effective(st, st.DPX, locv)
        for i in range(6): reg[i] = st.DPX[ea][i]
    elif opn == 5:                                  # DPY  - 32 x 38-bit
        ea = _dp_effective(st, st.DPY, locv)
        for i in range(6): reg[i] = st.DPY[ea][i]
    elif opn == 6: mread(mem.IODEV, locv, reg, mem.IOSIZE, 3, 6)
    elif opn == 7: mread(st.SP, locv, reg, st.SPSIZE, 1, 2)
    elif opn == 8: mread(st.SRS, locv, reg, 16, 1, 2)


def _mem_write(st, opn, locv, reg):
    """Write to one of the 8 addressable memories."""
    if opn == 1:   mem.psmem(2, locv, reg)
    elif opn == 2: mem.mdmem(2, locv, reg)
    elif opn == 3: mem.tmmem(2, locv, reg)
    elif opn == 4:                                  # DPX
        ea = _dp_effective(st, st.DPX, locv)
        for i in range(6): st.DPX[ea][i] = reg[i]
    elif opn == 5:                                  # DPY
        ea = _dp_effective(st, st.DPY, locv)
        for i in range(6): st.DPY[ea][i] = reg[i]
    elif opn == 6: mwrit(reg, mem.IODEV, locv, mem.IOSIZE, 6, 3)
    elif opn == 7: mwrit(reg, st.SP, locv, st.SPSIZE, 2, 1)
    elif opn == 8: mwrit(reg, st.SRS, locv, 16, 2, 1)


def _type_width(typ):
    """Return byte width for a data type."""
    return {1: 2, 2: 6, 3: 8}.get(typ, 2)


# ---------------------------------------------------------------------------
# Display helpers
# ---------------------------------------------------------------------------

def _display_reg(st, opn, locv, reg):
    """Print the current register value."""
    typ = REG_TYPES[opn - 1]
    name = REG_NAMES[opn - 1]
    loc_str = numout(locv - (st.OFF if opn == 1 else 0), st.H)
    print(f" {name:4s}  {loc_str}", end='  ')
    if typ == 1:
        wrk = [0, 0]
        movprt(reg, 1, wrk, 1, 2, 2, 2)
        val = pakrg(wrk)
        print(numout(val, st.H))
    elif typ == 2:
        if st.FP == 2:
            print(f" {numout(_fmt1_decode(reg), st.H)}")
        elif st.FP:
            dec, iov = fpout(reg, st.MAXEX)
            if iov:
                print("OUT OF RANGE")
            else:
                print(f" {dec:.10G}")
        else:
            for i in range(3):
                wrk = [0, 0]
                movprt(reg, i * 2 + 1, wrk, 1, 2, 2, 2)
                val = pakrg(wrk)
                print(numout(val, st.H), end='  ')
            print()
    elif typ == 3:
        if st.FIE:
            fv = split(reg)
            for i in range(24):
                val_str = numout(fv[i], st.H)[-2:]
                print(f" {FIELD_NAMES[i]:5s} {val_str}", end='')
                if (i + 1) % 6 == 0:
                    print()
        else:
            for i in range(4):
                wrk = [0, 0]
                movprt(reg, i * 2 + 1, wrk, 1, 2, 2, 2)
                val = pakrg(wrk)
                print(numout(val, st.H), end='  ')
            print()


# ---------------------------------------------------------------------------
# Zero command
# ---------------------------------------------------------------------------

def _cmd_zero(st):
    """Z – zero all memories and registers."""
    mem.psmem(0, 0, [0]*8)
    mem.mdmem(0, 0, [0]*6)
    mem.tmmem(0, 0, [0]*6)
    for i in range(mem.DPSIZE):
        st.DPX[i] = [0]*6
        st.DPY[i] = [0]*6
    for i in range(mem.SPSIZE):
        st.SP[i] = [0]*2
    for i in range(mem.IOSIZE):
        mem.IODEV[i] = [0, 0, 0]
    for i in range(16):
        st.SRS[i] = [0]*2
    st.APREG = [0] * 118
    st.EXTRA  = [0] * 70
    for i in range(16):
        st.IOINT[i] = 0
    st.INTTYP = [0, 0]


# ---------------------------------------------------------------------------
# File I/O helpers (replacing GTFIL / CLFIL)
# ---------------------------------------------------------------------------

def _get_file(mode='r'):
    """Prompt for filename and open it."""
    fname = input("File: ").strip()
    if not fname:
        return None
    try:
        return open(fname, mode)
    except OSError as e:
        print(f"  Error opening file: {e}")
        return None


# ---------------------------------------------------------------------------
# Load APLOAD binary (G command  –  LODINP)
# ---------------------------------------------------------------------------

def _cmd_load(st):
    """G – load an APLOAD load-module binary into simulated memory."""
    f = _get_file('rb')
    if f is None:
        return
    bufsiz = 200
    buf = [0] * 8
    pg0 = mem.IODEV[24][2] & 0xF
    pgcrnt = pg0

    def read_record():
        raw = f.read(16)  # 8 × 2-byte words
        if not raw or len(raw) < 16:
            return None
        return list(struct.unpack('<8h', raw))

    while True:
        rec = read_record()
        if rec is None:
            break
        k   = rec[0] + 1
        icnt = rec[1]
        iaddr = rec[2]
        pg    = rec[3]
        idest = rec[4]
        if k <= 0 or k > 4:
            break
        if k == 4:   # END block
            if rec[1] == 0:
                continue
            break
        if k == 3:   # unused
            continue
        if k == 1:   # CODE block
            # FTN 5470: a block bigger than BUFSIZ (200) is read and written
            # BUFSIZ words at a time, looping (GOTO 5470) until ICNT is
            # exhausted -- IADDR keeps incrementing across chunks. A single
            # top-of-loop chunk read silently truncated any block over 200
            # words (e.g. an 81-location, 324-word PS program).
            while icnt != 0:
                jj = min(icnt, bufsiz)
                buffer = []
                for _ in range(0, jj, 8):
                    r = read_record()
                    if r is None:
                        break
                    buffer.extend(r)
                if idest == 0:   # PS
                    reg = [0] * 8
                    for i in range(jj):
                        if (i % 4) == 0:
                            reg = [0] * 8
                        wrk = unpkrg(buffer[i])
                        j = (i % 4) * 2
                        movprt(wrk, 1, reg, j + 1, 2, 8, 2)
                        if (i % 4) == 3:
                            mem.psmem(2, iaddr, reg)
                            iaddr += 1
                else:            # MD
                    if pg != pgcrnt:
                        tmp = [0]*6; tmp[5] = pg
                        mwrit(tmp, mem.IODEV, 24, mem.IOSIZE, 6, 3)
                        pgcrnt = pg
                    for i in range(0, jj, 2):
                        reg = [0]*6
                        movprt(unpkrg(buffer[i]),   1, reg, 3, 2, 6, 2)
                        movprt(unpkrg(buffer[i+1]), 1, reg, 5, 2, 6, 2)
                        mem.mdmem(2, iaddr, reg)
                        iaddr += 1
                if jj == icnt:
                    break
                icnt -= jj
        elif k == 2:  # DB INITIALIZED VALUES
            for _ in range(icnt):
                rec2 = read_record()
                if rec2 is None:
                    break
                kk    = rec2[0]
                k_cnt = rec2[2]
                addr  = rec2[2]
                reg   = [0]*6
                if kk == 1:   # integer
                    movprt(unpkrg(rec2[4]), 1, reg, 5, 2, 6, 2)
                    mem.mdmem(2, addr, reg)
                elif kk == 2: # real (IEEE 32-bit -> AP 38-bit via FPINPT)
                    val = struct.unpack('<f', struct.pack('<HH',
                          rec2[4] & 0xFFFF, rec2[5] & 0xFFFF))[0]
                    reg = fpinpt(float(val))
                    mem.mdmem(2, addr, reg)
                elif kk == 4: # triple (IBM hex float passthrough, 32-bit packed)
                    # W6[15:12] -> REG[2], W6[11:8] -> REG[3], W6[7:0] -> REG[4]
                    # W7[15:8]  -> REG[5], W7[7:0]  -> REG[6], REG[1]=0
                    w6 = rec2[5] & 0xFFFF
                    w7 = rec2[6] & 0xFFFF
                    reg[0] = 0
                    reg[1] = (w6 >> 12) & 0xF
                    reg[2] = (w6 >>  8) & 0xF
                    reg[3] =  w6        & 0xFF
                    reg[4] = (w7 >>  8) & 0xFF
                    reg[5] =  w7        & 0xFF
                    mem.mdmem(2, addr, reg)
    # Restore MAE
    tmp = [0]*6; tmp[5] = pg0
    mwrit(tmp, mem.IODEV, 24, mem.IOSIZE, 6, 3)
    f.close()
    print("  Load complete.")


# ---------------------------------------------------------------------------
# Yank / Write data files (Y / W commands)
# ---------------------------------------------------------------------------

def _cmd_yank(st, mem_type, iv):
    """Y – yank (load) data from file."""
    f = _get_file('r')
    if f is None:
        return
    try:
        line = f.readline()
        icnt = int(float(line.strip()))
        ii = iv + 1
        jj = ii + icnt - 1
        for i in range(ii, jj + 1):
            if mem_type >= 2:
                if st.FP == 2:
                    val = int(f.readline().strip())
                    reg = _fmt1_encode(val)
                    if mem_type == 2:
                        mem.mdmem(2, i - 1, reg)
                    else:
                        mem.tmmem(2, i - 1, reg)
                elif st.FP:
                    val = float(f.readline().strip())
                    reg = fpinpt(val)
                    if mem_type == 2:
                        mem.mdmem(2, i - 1, reg)
                    else:
                        mem.tmmem(2, i - 1, reg)
                else:
                    parts = f.readline().split()
                    reg = [0]*6
                    for k, p in enumerate(parts[:3]):
                        v = int(p)
                        wrk = unpkrg(v)
                        movprt(wrk, 1, reg, k * 2 + 1, 2, 6, 2)
                    if mem_type == 2:
                        mem.mdmem(2, i - 1, reg)
                    else:
                        mem.tmmem(2, i - 1, reg)
            else:
                parts = f.readline().split()
                reg = [0]*8
                for k, p in enumerate(parts[:4]):
                    v = int(p, st.H if st.H != 10 else 10)
                    wrk = unpkrg(v)
                    movprt(wrk, 1, reg, k * 2 + 1, 2, 8, 2)
                mem.psmem(2, i - 1, reg)
    finally:
        f.close()


def _cmd_write(st, mem_type, iv, icnt):
    """W – write data to file."""
    f = _get_file('w')
    if f is None:
        return
    try:
        f.write(f" {icnt}.\n")
        for i in range(iv, iv + icnt):
            if mem_type >= 2:
                reg = [0]*6
                if mem_type == 2:
                    mem.mdmem(1, i, reg)
                else:
                    mem.tmmem(1, i, reg)
                if st.FP == 2:
                    f.write(f"{_fmt1_decode(reg)}   \"{numout(i, st.H)}\"\n")
                elif st.FP:
                    dec, iov = fpout(reg, st.MAXEX)
                    if iov:
                        f.write(f"  OUT OF RANGE\n")
                    else:
                        f.write(f"{dec:.10G}   \"{numout(i, st.H)}\"\n")
                else:
                    line = ''
                    for k in range(3):
                        wrk = [0, 0]
                        movprt(reg, k * 2 + 1, wrk, 1, 2, 2, 2)
                        line += numout(pakrg(wrk), st.H) + '  '
                    f.write(f" {line}\"{numout(i, st.H)}\"\n")
            else:
                reg = [0]*8
                mem.psmem(1, i, reg)
                line = ''
                for k in range(4):
                    wrk = [0, 0]
                    movprt(reg, k * 2 + 1, wrk, 1, 2, 2, 2)
                    line += numout(pakrg(wrk), st.H) + '  '
                f.write(f" {line}\"{numout(i, st.H)}\"\n")
    finally:
        f.close()


# ---------------------------------------------------------------------------
# Main command loop
# ---------------------------------------------------------------------------

def run_debugger(st: SimState = None):
    """
    Interactive AP-120B / FPS-100 debugger.
    Creates a fresh SimState if none is provided.
    """
    if st is None:
        st = SimState()
        st.DPSIZE = 32
        st.SPSIZE = 16
        st.MAXEX  = 256
        st.MEMSPD = 1
        st.CYCLES = 0.0
        st.H      = 8
        st.FP     = 1
        st.FIE    = 0
        st.OFF    = 0
        st.OPN    = 0
        st.IORST  = 0
        st.IHLT   = 0
        st.IPROC  = 1
        st.BRKTYP = 0
        st.NIOBPT = 0
        mem.init_tm_rom()
        _cmd_zero(st)

    print(" SIM100   REL.  1.00 , 09/01/79")
    print(" (Python translation)")
    print(" (Press Ctrl-E during execution to interrupt)")
    _start_term_thread()

    opn  = 0   # currently open location index (1-based)
    locv = 0   # current address
    reg  = [0] * 8  # current register buffer

    def re_examine():
        nonlocal reg
        _get_reg(st, opn, locv, reg)
        _display_reg(st, opn, locv, reg)

    while True:
        try:
            cmd = input("* ").strip().upper()
        except EOFError:
            break
        if not cmd:
            continue

        c = cmd[0]

        # ------------------------------------------------------------------
        if c == 'R':  # Run
            try:
                addr = int(cmd[1:].strip() or '0', st.H) + st.OFF
            except ValueError:
                addr = st.OFF
            wrk = unpkrg(addr)
            st.PSA[0] = wrk[0]; st.PSA[1] = wrk[1]
            st.CYCLES = 0.0
            # fall through to P
            c = 'P'

        if c == 'P':  # Proceed
            st.IPRCT = 0
            _sync_from_apreg(st)       # apply any C PSA / C MA changes
            import signal
            old_sigint = signal.signal(signal.SIGINT, _sigint_handler)
            try:
                run_apsim(st)
            finally:
                signal.signal(signal.SIGINT, old_sigint)
            _sync_to_apreg(st)         # reflect updated PSA/MA/etc back
            psa_val = st.PSA[0] * 256 + st.PSA[1] - st.OFF
            elapsed = st.CYCLES / st.CLOCK_R
            print(f" PSA= {numout(psa_val, st.H)} {elapsed:11.2f} US.")
            if 1 <= opn <= NREG:
                re_examine()

        elif c == 'Q':  # Set breakpoint counter
            try:
                st.IPROC = max(1, int(cmd[1:].strip() or '1', 10))
            except ValueError:
                st.IPROC = 1

        elif c == 'B':  # Set breakpoint
            parts = cmd[1:].strip().split()
            if len(parts) < 2:
                print(" ?"); continue
            mem_name = parts[0]
            try:
                addr = int(parts[1], st.H)
            except ValueError:
                print(" ?"); continue
            idx = next((i for i, n in enumerate(REG_NAMES[:3]) if n == mem_name), -1)
            if idx < 0:
                print(" ?"); continue
            st.BRKTYP = idx + 1
            st.BRKLOC = addr + (st.OFF if idx == 0 else 0)
            st.IPROC  = 1

        elif c == 'D':  # Delete breakpoints
            st.BRKTYP = 0; st.IPROC = 1; st.NIOBPT = 0

        elif c == 'S':  # Step -- set halt-after-N counter; user must then type P
            try:
                st.IHLT = max(1, int(cmd[1:].strip() or '1', 10))
            except ValueError:
                st.IHLT = 1
            st.IPROC = 1

        elif c == 'F':  # FP mode
            try:
                st.FP = int(cmd[1:].strip() or '1', 10)
            except ValueError:
                pass

        elif c == 'V':  # PS field mode
            try:
                st.FIE = int(cmd[1:].strip() or '0', 10)
            except ValueError:
                pass

        elif c == 'L':  # List breakpoints
            if st.BRKTYP:
                loc_out = st.BRKLOC - (st.OFF if st.BRKTYP == 1 else 0)
                print(f" {REG_NAMES[st.BRKTYP-1]}  {numout(loc_out, st.H)}")
            for i in range(st.NIOBPT):
                dev = st.IOBKPT[i][0]
                psa = st.IOBKPT[i][1] - st.OFF
                print(f" IO  {numout(dev, st.H)[-2:]}  {numout(psa, st.H)}")

        elif c == 'E':  # Examine
            _sync_to_apreg(st)
            parts = cmd[1:].strip().split()
            if len(parts) < 1:
                print(" ?"); continue
            mem_name = parts[0].upper()
            idx = next((i for i, n in enumerate(REG_NAMES) if n == mem_name), -1)
            if idx < 0:
                print(" ?"); continue
            opn = idx + 1
            st.TYP = REG_TYPES[opn - 1]
            if opn <= NMEM:
                # Memory: location argument required
                if len(parts) < 2:
                    print(" ?"); continue
                try:
                    locv = int(parts[1], st.H)
                    if opn == 1:   # PS: add offset
                        locv += st.OFF
                except ValueError:
                    locv = 0
            # Registers (opn > NMEM): no location argument -- read directly from APREG
            reg = [0] * 8
            re_examine()

        elif c == '.':  # Re-examine
            if not (1 <= opn <= NREG):
                print(" ?"); continue
            re_examine()

        elif c == '+':  # Increment
            if not (1 <= opn <= NMEM):
                print(" ?"); continue
            locv += 1
            re_examine()

        elif c == '-':  # Decrement
            if not (1 <= opn <= NMEM):
                print(" ?"); continue
            locv -= 1
            re_examine()

        elif c == 'I':  # IORST
            st.IORST = 1

        elif c == 'C':  # Change
            if not (1 <= opn <= NREG):
                print(" ?"); continue
            typ = REG_TYPES[opn - 1]
            if typ == 1:
                try:
                    val = int(cmd[1:].strip() or '0', st.H)
                    if opn == NMEM + 4:   # PSA
                        val += st.OFF
                    wrk = unpkrg(val)
                    movprt(wrk, 1, reg, 1, 2, 8, 2)
                except ValueError:
                    print(" ?"); continue
            elif typ == 2:
                if st.FP == 2:
                    try:
                        val = int(cmd[1:].strip() or '0', st.H)
                        new_reg = _fmt1_encode(val)
                        rmov(new_reg, reg, 6)
                    except ValueError:
                        print(" ?"); continue
                elif st.FP:
                    try:
                        val = float(cmd[1:].strip() or '0')
                        new_reg = fpinpt(val)
                        rmov(new_reg, reg, 6)
                    except ValueError:
                        print(" ?"); continue
                else:
                    for i in range(3):
                        try:
                            v = int(input("  > ").strip(), st.H)
                        except (ValueError, EOFError):
                            v = 0
                        wrk = unpkrg(v)
                        movprt(wrk, 1, reg, i * 2 + 1, 2, 6, 2)
            elif typ == 3:
                if st.FIE:
                    print("  (field input not implemented in this mode)")
                else:
                    for i in range(4):
                        try:
                            v = int(input("  > ").strip(), st.H)
                        except (ValueError, EOFError):
                            v = 0
                        wrk = unpkrg(v)
                        movprt(wrk, 1, reg, i * 2 + 1, 2, 8, 2)
            _put_reg(st, opn, locv, reg)

        elif c == 'Z':  # Zero
            _cmd_zero(st)

        elif c in ('N', 'H'):  # Radix
            try:
                r = int(cmd[1:].strip() or '8', 10)
                if r in (8, 10, 16):
                    st.H = r
                else:
                    print(" ?")
            except ValueError:
                print(" ?")

        elif c == 'O':  # Offset
            try:
                st.OFF = int(cmd[1:].strip() or '0', st.H)
            except ValueError:
                print(" ?")

        elif c == 'M':  # Memory speed
            try:
                m = int(cmd[1:].strip() or '1', 10)
                if m in (1, 2):
                    st.MEMSPD = m
                else:
                    print(" ?")
            except ValueError:
                print(" ?")

        elif c == 'X':  # Exit
            print(" Goodbye.")
            sys.exit(0)

        elif c == 'T':  # Time
            elapsed = st.CYCLES / st.CLOCK_R
            print(f" {elapsed:11.2f} US.")

        elif c == 'Y':  # Yank
            parts = cmd[1:].strip().split()
            if len(parts) < 2:
                print(" ?"); continue
            mem_name = parts[0]
            idx = next((i for i, n in enumerate(REG_NAMES[:3]) if n == mem_name), -1)
            if idx < 0:
                print(" ?"); continue
            try:
                iv = int(parts[1], st.H)
            except ValueError:
                print(" ?"); continue
            _cmd_yank(st, idx + 1, iv)

        elif c == 'W':  # Write
            parts = cmd[1:].strip().split()
            if len(parts) < 3:
                print(" ?"); continue
            mem_name = parts[0]
            idx = next((i for i, n in enumerate(REG_NAMES[:3]) if n == mem_name), -1)
            if idx < 0:
                print(" ?"); continue
            try:
                iv_s = int(parts[1], st.H)
                iv_e = int(parts[2], st.H)
                icnt = iv_e - iv_s + 1
            except ValueError:
                print(" ?"); continue
            _cmd_write(st, idx + 1, iv_s, icnt)

        elif c == 'U':  # Set supervisor mode
            parts = cmd[1:].strip().split()
            if len(parts) < 3:
                print(" ?"); continue
            try:
                i1, i2, i3 = int(parts[0]), int(parts[1]), int(parts[2])
            except ValueError:
                print(" ?"); continue
            if not all(v in (0, 1) for v in (i1, i2, i3)):
                print(" ?"); continue
            # Clear bits 2-4 of STAT2[0], then set
            st.STAT2[0] = (st.STAT2[0] & ~0x1C) + (i1 * 4 + i2 * 2 + i3) * 4

        elif c == 'A':  # IO interrupt breakpoint
            parts = cmd[1:].strip().split()
            if len(parts) < 2:
                print(" ?"); continue
            try:
                i1 = int(parts[0], st.H)
                i2 = int(parts[1], st.H) + st.OFF
            except ValueError:
                print(" ?"); continue
            if not (0 <= i1 <= 15) or st.NIOBPT >= 6:
                print(" ?"); continue
            st.IOBKPT[st.NIOBPT] = [i1, i2]
            st.NIOBPT += 1

        elif c == 'G':  # Load APLOAD
            _cmd_load(st)

        else:
            print(" ?")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
if __name__ == '__main__':
    run_debugger()
