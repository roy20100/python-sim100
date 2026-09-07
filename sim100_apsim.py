"""
sim100_apsim.py  –  Core AP-120B / FPS-100 instruction-cycle simulator.

This is a faithful translation of the APSIM Fortran subroutine (the inner
execution loop), plus the PSMEM/MDMEM/TMMEM memory helpers, INTRPT and
CLOCK subroutines.

All state is kept in a single SimState object which is shared between
the simulator engine (this module) and the debugger (sim100_debugger.py).
"""

import math
from sim100_utils import (rmov, movprt, lshft, tcadd, negate, lcom, land,
                           land_scalar, mread, mwrit, split, unpkrg, pakrg)
from sim100_fp import fpmul, fpadd, fpinpt, fpout, normal
import sim100_mem as mem


# ---------------------------------------------------------------------------
# SimState  –  all AP-120B registers and shared variables
# ---------------------------------------------------------------------------
class SimState:
    def __init__(self):
        # --- Data pads (32 × 6 bytes each) ---
        self.DPX  = [[0]*6 for _ in range(32)]
        self.DPY  = [[0]*6 for _ in range(32)]
        # --- S-pad (16 × 2 bytes) ---
        self.SP   = [[0]*2 for _ in range(16)]
        # --- Subroutine Return Stack (16 × 2 bytes) ---
        self.SRS  = [[0]*2 for _ in range(16)]

        # APREG – flat byte array, 118 bytes (register file)
        # Laid out as 59 16-bit registers (2 bytes each)
        # Key register offsets (1-based Fortran → 0-based Python, /2)
        # PSA=7/8 → bytes 6,7  (index 3 in 16-bit words)
        self.APREG = [0] * 118

        # Simulation control
        self.BRKTYP  = 0
        self.BRKLOC  = 0
        self.CYCLES  = 0.0
        self.CLOCK_R = 4.0      # MHz  (renamed to avoid clash with module)
        self.MEMSPD  = 1
        self.DPSIZE  = 32
        self.SPSIZE  = 16

        self.IORST   = 0
        self.IHLT    = 0        # step flag
        self.IPROC   = 1
        self.IPRCT   = 0
        self.FIE     = 0        # field I/O mode
        self.FP      = 1        # floating-point I/O mode
        self.H       = 8        # display radix
        self.OFF     = 0        # program-counter offset
        self.OPN     = 0        # currently-open location pointer
        self.TYP     = 0
        self.LOCV    = 0
        self.MAXEX   = 256
        self.NCMD    = 26
        self.IRS     = 0

        # ITTI/ITTO are replaced by Python stdin/stdout
        # (see debugger module)

        # Interrupt / IO
        self.INTTYP  = [0, 0]
        self.IOINT   = [0] * 16
        self.IOBKPT  = [[0, 0] for _ in range(6)]
        self.NIOBPT  = 0
        self.TMSPEC  = [0] * 6

        # Misc
        self.IHOLD   = [0] * 11
        self.EXTRA   = [0] * 70
        self.IPROC   = 1
        self.ITTI    = 0   # stdin channel (unused in Python)
        self.ITTO    = 0   # stdout channel

        # --- Internal APSIM registers (all byte-arrays) ---
        self._reset_internal()

    # -----------------------------------------------------------------------
    def _reset_internal(self):
        """Initialise all internal pipeline / execution registers."""
        z2 = [0, 0]
        z6 = [0] * 6
        z7 = [0] * 7

        self.PSA    = [0, 0]     # program counter (2 bytes)
        self.SRA    = [0, 0]     # subroutine return address pointer
        self.STATUS = [0, 0]     # APSTAT
        self.STAT2  = [0, 0]     # APSTAT2  (FPS-100)
        self.STAT3  = [0, 0]     # APSTAT3
        self.IMASK  = [0, 0]     # interrupt mask
        self.DA     = [0, 0]     # device address
        self.DPA    = [0, 0]     # DP address register
        self.TMA    = [0, 0]     # TM address register
        self.MA     = [0, 0]     # MD address register (active)
        self.AMA    = [0, 0]     # active MA
        self.IMA    = [0, 0]     # inactive MA
        self.SMA    = [0, 0]     # supervisor MA
        self.SWITCH = [0, 0]     # front-panel switches

        self.FA     = [0] * 6   # FA accumulator
        self.FM     = [0] * 6   # FM accumulator
        self.A1     = [0] * 6   # FP adder A1 input (persistent -- retained
        self.A2     = [0] * 6   # across cycles when A1F/A2F==0, see _fadd)
        self.M1     = [0] * 6   # FP multiplier M1 input (persistent)
        self.M2     = [0] * 6   # FP multiplier M2 input (persistent)
        self.FAB1   = [0] * 7   # FA pipeline stage 1
        self.FAB2   = [0] * 7
        self.FMB1   = [0] * 7
        self.FMB2   = [0] * 7
        self.FMB3   = [0] * 7

        self.MDR    = [0] * 6   # MD read register
        self.TMR    = [0] * 6   # TM read register
        self.MI     = [0] * 6   # MD write register (instruction register)
        self.LIGHTS = [0, 0]    # front-panel lights (reflects DPBS byte 1)
        self.DPXR   = [0] * 6
        self.DPYR   = [0] * 6
        self.DPXW   = [0] * 6
        self.DPYW   = [0] * 6
        self.DPXW1  = [0] * 6
        self.DPYW1  = [0] * 6

        self.INBS   = [0] * 6   # input bus
        self.DPBS   = [0] * 6   # DP bus
        self.PNLBS  = [0, 0]    # panel bus
        self.PSCOMP = [0, 0]
        self.PST    = [0] * 8

        self.SPSR   = [0, 0]    # S-pad source
        self.SPDR   = [0, 0]    # S-pad destination
        self.SPFN   = [0, 0]    # S-pad function result
        self.SPD    = [0, 0]    # SPD register

        self.FLAG   = [0, 0]
        self.NWFLAG = [0, 0]

        self.MDB1   = [0] * 7
        self.MDB2   = [0] * 7
        self.MDB3   = [0] * 7
        self.TMB1   = [0] * 6
        self.TMB2   = [0] * 6

        self.VALUE  = [0, 0]
        self.TA2    = [0, 0]     # temp: SPFN or DPBS for SET* ops
        self.IXNOP  = 0             # IX NOP flag

        self.HALT   = 0
        self.BRANCH = 0
        self.LDSPD  = 0
        self.TWOCYC = 0
        self.SMODE  = 0
        self.RDPI   = 0
        self.PSFLD  = 0
        self.ST3FLG = 0
        self.FPAFLG = 0
        self.CLKINT = 0
        self.CLKSET = 0
        self.CLKFIX = 0
        self.CLKCYC = 0.0
        self.CLCK   = 4.0      # cycles per microsecond

        # Clock registers (FPS-100)
        self.CCTR   = [0, 0]
        self.CCST   = [0, 0]
        self.CCTL   = [0, 0]

        # Pipeline write controls
        self.WRTN   = 6
        self.WRTL   = 1
        self.TMAW   = 0
        self.PSAV   = 0
        self.LASTBK = 0
        self.THISBK = 0

        # Instruction fields (decoded each cycle)
        self.DF = 0; self.SOPF = 0; self.SHF = 0; self.SPSF = 0
        self.SPDF = 0; self.FADDF = 0; self.A1F = 0; self.A2F = 0
        self.CONDF = 0; self.DISPF = 0; self.DPXF = 0; self.DPYF = 0
        self.DPBSF = 0; self.XRF = 0; self.YRF = 0; self.XWF = 0
        self.YWF = 0; self.FMF = 0; self.M1F = 0; self.M2F = 0
        self.MIF = 0; self.MAF = 0; self.DPAF = 0; self.TMAF = 0

        # Condition bits
        self.FACOND = 0; self.SPCOND = 0; self.FPERR = 0
        self.INTRQ = 1; self.IODRDY = 1

        # SFFTSZ (needed for FFT mode)
        self.SFFTSZ = mem.SFFTSZ

        # Frequently needed constants
        self.ZERO2  = [0, 0]
        self.ZERO6  = [0] * 6
        self.ONE2   = [0, 1]
        self.MONE2  = [255, 255]   # -1 as two bytes (two's complement)
        self.M21    = [255, 239]   # -17; PSA is incremented before branching
        self.P512   = [2, 0]       # +512
        self.M512   = [254, 0]     # -512


# ---------------------------------------------------------------------------
# INTRPT  –  interrupt subsystem
# ---------------------------------------------------------------------------
def intrpt(mode, device, st):
    """
    mode=1 → set IO interrupt for DEVICE index
    mode=2 → query: returns nonzero TYPE if interrupt pending
    mode=3 → clear after INTA, returns device index
    """
    IO = 1   # index into INTTYP (0-based: 0=trap, 1=IO)

    if mode == 1:
        i = device
        st.IOINT[i] = 1
        if st.INTTYP[IO] == 0 or st.INTTYP[IO] > i:
            st.INTTYP[IO] = i
        return 0

    if mode == 2:
        # Universal interrupt inhibit?
        if (st.STAT2[0] >> 3) & 1 == 0:
            return 0
        # Fatal?
        if ((st.STATUS[1] >> 5) & 1) and ((st.STAT2[1] >> 5) & 1):
            ibit = 2
            if (st.STAT2[1] // ibit) % 2 == 0:
                st.STAT2[1] += ibit
            return 1
        # Trap?
        if st.INTTYP[0] != 0 and ((st.STAT2[1] >> 4) & 1):
            ibit = 1
            if (st.STAT2[1] // ibit) % 2 == 0:
                st.STAT2[1] += ibit
            return 1
        # Exception?
        if ((st.STATUS[0] >> 5) & 7) != 0 and ((st.STAT2[1] >> 6) & 1):
            ibit = 4
            if (st.STAT2[1] // ibit) % 2 == 0:
                st.STAT2[1] += ibit
            return 1
        # IO?
        if st.INTTYP[IO] == 0 or not ((st.STAT2[1] >> 7) & 1):
            return 0
        ibit = 8
        k = st.INTTYP[IO]
        for i in range(max(k, 0), 16):
            if st.IOINT[i] == 1:
                word = 0 if i < 8 else 1
                bit_pos = 7 - (i % 8)
                if (mem.IODEV[25][word] >> bit_pos) & 1:  # IMASK check
                    if (st.STAT2[1] // ibit) % 2 == 0:
                        st.STAT2[1] += ibit
                    return 1
        return 0

    if mode == 3:
        k = st.INTTYP[IO]
        if k == 0:
            return 0
        for i in range(max(k, 0), 16):
            if st.IOINT[i] == 1:
                word = 0 if i < 8 else 1
                bit_pos = 7 - (i % 8)
                if (mem.IODEV[25][word] >> bit_pos) & 1:
                    device = i - 1
                    st.IOINT[i] = 0
                    st.INTTYP[IO] = 0
                    for j in range(i + 1, 16):
                        if st.IOINT[j]:
                            st.INTTYP[IO] = j
                            break
                    return device
        return 0


# ---------------------------------------------------------------------------
# CLOCK  –  real-time clock simulation
# ---------------------------------------------------------------------------
def sim_clock(fix, set_bit, elapse, st):
    """
    Simulate the FPS-100 real-time clock.
    Returns (cctr, ccst, cctl, intrpt_flag).
    Modifies st.CCTR, st.CCST, st.CCTL in-place.
    """
    st.CLKINT = 0

    if set_bit:
        rmov(st.CCST, st.CCTR, 2)
        return

    if not fix:
        # Check run bit
        if (st.CCTL[1] & 1) == 0:
            return
        # Get rate
        irate = (st.CCTL[1] >> 1) & 0xF
        if irate == 15:
            irate = 0
        if abs(math.fmod(elapse, float(2 ** irate))) > 0.00001:
            return

    # Increment or decrement
    ud = (st.CCTL[1] >> 6) & 1
    if ud == 0:
        incr = [255, 255]
    else:
        incr = [0, 1]
    tcadd(st.CCTR, incr, st.CCTR, 2)

    # Check overflow/underflow
    overflow = (st.CCTR[0] == 0 and st.CCTR[1] == 0 and ud == 0)
    underflow = (st.CCTR[0] == 255 and st.CCTR[1] == 255 and ud == 1)
    if not (overflow or underflow):
        return

    dne = (st.CCTL[0] >> 1) & 1
    if dne:
        st.CCTL[0] = (st.CCTL[0] & 0x7F) | 0x80
    else:
        st.CCTL[0] += 2

    if st.CCTL[0] & 1:
        st.CLKINT = 1

    # Mode bit
    if (st.CCTL[1] >> 5) & 1:
        rmov(st.CCST, st.CCTR, 2)
    else:
        if st.CCTL[1] & 1:
            st.CCTL[1] -= 1


# ---------------------------------------------------------------------------
# Helper: TERM  -  check if user has pressed Ctrl-E (sense switch)
#
# The real implementation lives in sim100_debugger (it owns the background
# thread).  We use a late import to avoid a circular dependency, and fall
# back to a simple flag if the debugger module is not yet loaded.
# ---------------------------------------------------------------------------
_halt_requested = False

def term(st=None):
    """Return 1 if Ctrl-E has been pressed, else 0."""
    global _halt_requested
    # Try to delegate to the debugger's live flag first
    try:
        import sim100_debugger as _dbg
        return _dbg.term()
    except (ImportError, AttributeError):
        pass
    # Fallback: software flag (set externally by test harness etc.)
    if _halt_requested:
        _halt_requested = False
        return 1
    return 0


# ---------------------------------------------------------------------------
# APSIM  –  one instruction cycle
# ---------------------------------------------------------------------------
def apsim_step(st: SimState):
    """
    Execute one complete AP-120B instruction cycle.
    Returns when HALT is set (breakpoint, IHLT step flag, or HLT instruction).
    """
    # Convenience aliases
    dp  = st.DPX
    dpy = st.DPY

    # ------------------------------------------------------------------
    # 10000  INITIALISE / START OF INSTRUCTION
    # ------------------------------------------------------------------
    while True:
        st.HALT = 0

        # Save PSA
        st.PSAV = st.PSA[0] * 256 + st.PSA[1]

        # Update memory address from IMA/SMA
        mamode = (st.STAT2[0] >> 2) & 1    # MAMODE bit (SELSMA)
        smode  = (st.STAT2[0] >> 4) & 1    # supervisor mode bit
        st.SMODE = smode

        if smode == 0:
            rmov(st.AMA, st.MA, 2)
        else:
            if mamode == 0:
                rmov(st.SMA, st.IMA, 2)
                rmov(st.AMA, st.MA, 2)
            else:
                rmov(st.AMA, st.SMA, 2)
                rmov(st.IMA, st.MA, 2)

        # Clock interrupt from previous cycle
        if st.CLKINT:
            intrpt(1, 8, st)
        if st.CLKSET:
            st.CLKCYC = 0.0
        sim_clock(st.CLKFIX, st.CLKSET,
                  (st.CLKCYC + 1.0) / st.CLCK, st)

        # Sense switch
        if term(st):
            st.HALT = 1

        # Fetch instruction
        cb = [0] * 8
        mem.psmem(1, st.PSAV, cb)
        st.WRTN  = 6
        st.WRTL  = 1
        st.TMAW  = 0
        if st.TWOCYC > 0:
            st.TWOCYC -= 1
        st.ST3FLG = 0
        st.INTTYP[0] = 0
        st.CLKSET    = 0
        st.CLKFIX    = 0

        # Decode
        fv = split(cb)
        (st.DF,  st.SOPF, st.SHF,  st.SPSF,  st.SPDF,
         st.FADDF, st.A1F, st.A2F, st.CONDF, st.DISPF,
         st.DPXF,  st.DPYF, st.DPBSF, st.XRF, st.YRF,
         st.XWF,   st.YWF,  st.FMF, st.M1F, st.M2F,
         st.MIF,   st.MAF,  st.DPAF, st.TMAF) = fv

        st.IVAL = 0
        if ((st.SOPF == 1 and 8 <= st.SPSF <= 12 and (st.SPDF % 8) <= 3) or
                st.DPBSF == 2):
            st.IVAL = 1

        st.VALUE[0] = cb[6]
        st.VALUE[1] = cb[7]
        if st.IVAL:
            st.YWF = st.XWF

        # ------------------------------------------------------------------
        # 11000  BRANCH CONDITIONS
        # ------------------------------------------------------------------
        st.BRANCH = 0
        i = st.CONDF
        st.INTRQ  = 1
        st.IODRDY = 1
        st.FPERR  = (st.STATUS[0] >> 5) & 7
        st.FACOND = (st.STATUS[0] >> 3) & 3
        st.SPCOND_saved = st.SPCOND if hasattr(st, 'SPCOND_saved') else 0

        if st.SOPF == 1 and st.SPSF == 8:
            pass  # JUMP: skip branch decode, go to jump logic
        else:
            cond_map = {
                2: lambda: True,
                3: lambda: st.INTRQ == 1,
                4: lambda: st.IODRDY == 1,
                5: lambda: st.IODRDY == 0,
                6: lambda: st.FPERR != 0,
                8: lambda: st.FACOND == 2,
                9: lambda: st.FACOND != 2,
                10: lambda: (st.FACOND % 2) == 0,
                11: lambda: st.FACOND == 0,
                12: lambda: (st.SPCOND // 2) == 2,
                13: lambda: (st.SPCOND // 2) != 2,
                14: lambda: (st.SPCOND // 2) % 2 == 0,
                15: lambda: (st.SPCOND // 2) == 0,
            }
            if i in cond_map:
                if cond_map[i]():
                    st.BRANCH = 1

            # STEST field (SOP=0, SPS=0)
            if st.SOPF == 1 and st.SPSF == 0:
                _stest(st)

        # ------------------------------------------------------------------
        # 12000  FETCH DPX, DPY, TM, MD, FA, FM
        # ------------------------------------------------------------------
        _fetch_dp_tm_md_fa_fm(st, cb)

        # ------------------------------------------------------------------
        # 13000  S-PAD FUNCTIONS
        # ------------------------------------------------------------------
        _spad(st)

        # ------------------------------------------------------------------
        # 20000  BUS SELECTS
        # ------------------------------------------------------------------
        _bus_selects(st)

        # ------------------------------------------------------------------
        # 30000  UPDATE STATUS, MA, TMA, DPA, FLAGS
        # ------------------------------------------------------------------
        _update_status(st, fv, cb)

        # ------------------------------------------------------------------
        # 33000  WRITE DPX, DPY
        # ------------------------------------------------------------------
        _write_dp(st)

        # ------------------------------------------------------------------
        # 34000  FMUL / 35000  FADD
        # ------------------------------------------------------------------
        _fmul(st)
        _fadd(st)

        # ------------------------------------------------------------------
        # 40000  TMA FETCH / 41000  MD CYCLE
        # ------------------------------------------------------------------
        _tma_fetch(st)
        _md_cycle(st)

        # ------------------------------------------------------------------
        # 45000  SPECINT (FPS-100)
        # ------------------------------------------------------------------
        _specint(st)

        # ------------------------------------------------------------------
        # 50000  BRANCHING AND JUMPING
        # ------------------------------------------------------------------
        _branch_jump(st)

        # ------------------------------------------------------------------
        # Post-instruction
        # ------------------------------------------------------------------
        # HALT flag check
        if st.HALT:
            return

        # Active MA / TMA breakpoints
        ama_val = st.AMA[0] * 256 + st.AMA[1]
        tma_val = st.TMA[0] * 256 + st.TMA[1]
        if st.BRKTYP == 2 and st.BRKLOC == ama_val:
            st.HALT = 1
        if st.BRKTYP == 3 and st.BRKLOC == tma_val:
            st.HALT = 1
        if st.HALT:
            return

        # Step mode
        if st.IHLT:
            st.IHLT -= 1
            if st.IHLT == 0:
                st.HALT = 1
                return

        # Normal end of single instruction step
        return


# ---------------------------------------------------------------------------
# Private helpers for each pipeline stage
# ---------------------------------------------------------------------------

def _stest(st):
    """STEST field processing (SOP=1, SPEC=0)."""
    i = st.SPDF
    ta2 = [0, 0]
    if i == 0:
        if (st.FACOND % 2) == 1: st.BRANCH = 1
    elif i == 1:
        if (st.SPCOND // 2) % 2 == 1: st.BRANCH = 1
    elif i == 2:
        if st.SPCOND % 2 == 1: st.BRANCH = 1
    elif i == 3:
        if st.SPCOND % 2 == 0: st.BRANCH = 1
    elif i == 4:
        if st.PSFLD != 1 and (mem.psmem_read_byte(st) >> 3) & 1:
            st.BRANCH = 1
    elif i == 5:
        if (st.DPBS[2] >> 2) & 3 == 0: st.BRANCH = 1
        if st.PSFLD == 1: st.BRANCH = 1
    elif i == 6:
        if (st.STATUS[1] >> 4) & 1: st.BRANCH = 1
    elif i == 7:
        if not ((st.STATUS[1] >> 4) & 1): st.BRANCH = 1
    elif 12 <= i <= 15:
        ta2[0] = 0
        ta2[1] = 2 ** (i % 4)
        land(ta2, st.FLAG, ta2, 2)
        if ta2[1] != 0: st.BRANCH = 1


def _fetch_dp_tm_md_fa_fm(st, cb):
    """Stage 12000: fetch from DPX, DPY, TM pipeline, MD pipeline, FA, FM."""
    # DP address computation
    st.XRA = (st.DPA[1] + st.XRF + 28) % 32
    st.YRA = (st.DPA[1] + st.YRF + 28) % 32
    st.XWA = (st.DPA[1] + st.XWF + 28) % 32
    st.YWA = (st.DPA[1] + st.YWF + 28) % 32

    # RDPI – read from write buffer instead of DP memory
    if st.RDPI:
        st.RDPI = 0
        rmov(st.DPXW1, st.DPXR, 6)
        rmov(st.DPYW1, st.DPYR, 6)
    else:
        # DPX/DPY are stored as lists of 6-byte lists; direct copy
        for _i in range(6): st.DPXR[_i] = st.DPX[st.XRA][_i]
        for _i in range(6): st.DPYR[_i] = st.DPY[st.YRA][_i]

    # TM pipeline
    rmov(st.TMB2, st.TMR, 6)

    # MD spin (SPMEM or LDMA)
    spin = ((st.SOPF == 1 and st.SPSF == 2) or
            (st.FADDF == 7 and st.A1F == 2))
    if spin and st.SMODE == 0:
        while st.MDB1[6] != 0 or st.MDB2[6] != 0:
            rmov(st.MDB2, st.MDB3, 7)
            rmov(st.MDB1, st.MDB2, 7)
            st.MDB1[6] = 0
            st.CYCLES  += 1.0
            st.CLKCYC  += 1.0

    if st.MDB3[6] == 1:
        movprt(st.MDB3, 1, st.MDR, 1, 7, 6, 6)

    # FA / FM from pipeline
    movprt(st.FAB2, 1, st.FA, 1, 7, 6, 6)
    movprt(st.FMB3, 1, st.FM, 1, 7, 6, 6)

    # Update condition bits (unless supervisor mode with no FP op)
    if not (st.SMODE == 1 and
            (st.FADDF == 7 or (st.FADDF == 0 and st.A1F == 0)) and
            (st.FMF == 0 or st.IVAL == 1)):
        st.FACOND = st.FAB2[6] & 3
        if st.FPERR < 4 and (st.FAB2[6] >= 16 or st.FMB3[6] >= 16):
            st.FPERR += 4
        if ((st.FPERR >> 1) & 1) == 0 and (
                ((st.FAB2[6] >> 3) & 1) or ((st.FMB3[6] >> 3) & 1)):
            st.FPERR += 2


def _spad(st):
    """Stage 13000: S-pad function computation."""
    st.IXNOP = 0
    st.IHOLD[5] = st.SPCOND
    if st.SOPF == 1 or (st.SOPF == 0 and st.SPSF < 8):
        st.IXNOP = 1
    if not st.LDSPD:
        st.SPD[0] = 0
        st.SPD[1] = st.SPDF
    st.LDSPD = 0
    if st.IXNOP:
        return   # will be finished after 20000

    st.SPDV = st.SPD[1]
    mem.mread(st.SP, st.SPSF, st.SPSR, st.SPSIZE, 1, 2)

    # Bit-inversion (DF field)
    if st.DF:
        j = 15 - (st.STATUS[1] & 7)
        ta2 = st.SPSR[:]
        st.SPSR = [0, 0]
        lshft(ta2, -1, 2, 0, 0, 0)
        for _ in range(j):
            lshft(st.SPSR, 1, 2, 0, 0, 0)
            _, kc = lshft(ta2, -1, 2, 0, 0, 0)
            if _ == 0 and kc:
                pass
            carry, _ = lshft(ta2, -1, 2, 0, 0, 0)
            if carry:
                tcadd(st.ONE2, st.SPSR, st.SPSR, 2)
        lshft(st.SPSR, 1, 2, 0, 0, 0)

    mem.mread(st.SP, st.SPDV, st.SPDR, st.SPSIZE, 1, 2)
    st.SPCOND = 0

    i = st.SOPF
    if i == 0:           # single operand
        _spad_sop(st)
    elif i == 2:         # SADD
        tcadd(st.SPDR, st.SPSR, st.SPFN, 2)
    elif i == 3:         # SSUB
        negate(st.SPSR, 2)
        tcadd(st.SPDR, st.SPSR, st.SPFN, 2)
    elif i == 4:         # SMOV
        rmov(st.SPSR, st.SPFN, 2)
    elif i == 5:         # SAND
        land(st.SPDR, st.SPSR, st.SPFN, 2)
    elif i == 6:         # NAND
        ta2 = [0, 0]; tb2 = [0, 0]
        lcom(st.SPDR, ta2, 2); lcom(st.SPSR, tb2, 2)
        land(ta2, tb2, st.SPFN, 2); lcom(st.SPFN, st.SPFN, 2)
    elif i == 7:         # XOR
        ta2 = [0, 0]; tb2 = [0, 0]
        lcom(st.SPDR, ta2, 2); land(st.SPSR, ta2, ta2, 2)
        lcom(st.SPSR, tb2, 2); land(st.SPDR, tb2, tb2, 2)
        tcadd(ta2, tb2, st.SPFN, 2)
        lcom(st.SPFN, st.SPFN, 2)

    # Shift
    if st.SHF:
        count = 1
        if st.SHF == 2: count = -2
        elif st.SHF == 3: count = -1
        st.SPCOND, _ = lshft(st.SPFN, count, 2, 0, 0, 0)

    # Update condition bits and write S-pad destination
    if st.SPFN[0] >= 128:
        st.SPCOND |= 2
    if st.SPFN[0] == 0 and st.SPFN[1] == 0:
        st.SPCOND |= 4
    if st.CONDF != 1:
        mem.mwrit(st.SPFN, st.SP, st.SPDV, st.SPSIZE, 2, 1)


def _spad_sop(st):
    """S-pad single-operand (SOP=0)."""
    k = st.SPSF - 7
    if k == 1:    rmov(st.ZERO2, st.SPFN, 2)
    elif k == 2:  tcadd(st.ONE2, st.SPDR, st.SPFN, 2)
    elif k == 3:  tcadd(st.MONE2, st.SPDR, st.SPFN, 2)
    elif k == 4:  lcom(st.SPDR, st.SPFN, 2)
    else:         rmov(st.SPDR, st.SPFN, 2)


def _bus_selects(st):
    """Stages 20000-26000: bus selects."""
    rmov(st.ZERO2, st.PNLBS, 2)

    if st.FADDF == 7:
        # Registers to panel bus (RDREG)
        if st.A1F == 1:
            reg_map = {0: st.PSA, 1: st.SPD, 2: st.AMA, 3: st.TMA,
                       4: st.DPA, 6: st.STATUS, 7: st.DA}
            if st.A2F == 5:
                mem.mread(st.SP, st.SPDV, st.SPDR, st.SPSIZE, 1, 2)
                rmov(st.SPDR, st.PNLBS, 2)
            elif st.A2F in reg_map:
                rmov(reg_map[st.A2F], st.PNLBS, 2)
        elif st.A1F == 3:
            # IOMEM field
            if st.A2F == 0:     # REXIT
                ta2 = [0, 0]
                mem.mread(st.SRS, st.SRA[1], ta2, 16, 1, 2)
                rmov(ta2, st.PNLBS, 2)
            elif st.A2F == 3:   # ROMA
                rmov(st.IMA, st.PNLBS, 2)
        elif st.A1F == 4 and 4 <= st.A2F <= 7:
            # Input bus select (IN / SPININ / INDA / SPINDA)
            i = st.DA[0] * 256 + st.DA[1]
            rmov(st.ZERO6, st.INBS, 6)
            if 248 <= i <= 255:
                # Special device addresses 370-377 (octal)
                j = i - 247
                spec = {1: st.CCTR, 2: st.CCST, 3: st.CCTL,
                        4: st.IMASK, 7: st.STAT3, 8: st.STAT2}
                if j in spec:
                    movprt(spec[j], 1, st.INBS, 5, 2, 6, 2)
            else:
                mem.mread(mem.IODEV, i, st.INBS, mem.IOSIZE, 3, 6)
            if st.A2F in (6, 7):
                rmov(st.SPFN, st.DA, 2)
        elif st.A1F == 7 and st.A2F == 3:
            # INTA
            k = intrpt(3, 0, st)
            rmov(st.ZERO6, st.INBS, 6)
            st.INBS[5] = k
            if k == 8 and (st.CCTL[0] >> 1) & 1:
                st.CCTL[0] -= 2

    # PS-to-DPBS
    if st.SOPF == 1:
        _ps_to_dpbs(st)
        return

    # DB field → DPBS
    _db_to_dpbs(st)

    # Panel bus to lights / switches
    _panel_bus(st)


def _ps_to_dpbs(st):
    """PS / switch → DPBS (SOPF=1 region)."""
    i = (st.SPDF % 8) // 2
    sp_comp_map = [st.VALUE, None, st.TMA, None]
    if i == 0:
        rmov(st.VALUE, st.PSCOMP, 2)
    elif i == 1:
        tcadd(st.PSA, st.VALUE, st.PSCOMP, 2)
    elif i == 2:
        rmov(st.TMA, st.PSCOMP, 2)
    elif i == 3:
        if st.SPSF == 8:
            rmov(st.SWITCH, st.PNLBS, 2)
            rmov(st.PNLBS, st.PSCOMP, 2)
        else:
            tcadd(st.ONE2, st.PSA, st.PSCOMP, 2)
    st.PSCOMP[0] %= 16
    st.PSPTR = st.PSCOMP[0] * 256 + st.PSCOMP[1]

    # PS → DPBS (SPEC=13, PS=0-7)
    if st.SPSF == 11 and st.SPDF <= 7:
        st.TWOCYC = 2
        st.PSFLD  = 1
        mem.psmem(1, st.PSPTR, st.PST)
        k = (st.SPDF % 2) * 4 + 1
        movprt(st.PST, k, st.DPBS, 3, 8, 6, 4)
        st.DPBS[0] = 0
        st.DPBS[1] = st.DPBS[2] >> 4
        st.DPBS[2] %= 16
        if k != 1:
            st.DPBS[0] = (st.PST[3] >> 4) & 3
            st.DPBS[1] += (st.PST[3] & 0xF) * 16
        return

    # SWITCHES → DPBS (SPEC=1, HOSTPNL=8-11)
    if st.SPSF == 1 and 8 <= st.SPDF <= 11:
        rmov(st.ZERO6, st.DPBS, 6)
        k = st.SPDF - 7
        if k == 1:
            movprt(st.SWITCH, 1, st.DPBS, 1, 2, 6, 2)
            st.DPBS[0] %= 4
            movprt(st.SWITCH, 1, st.DPBS, 3, 2, 6, 2)
            st.DPBS[2] %= 16
            movprt(st.SWITCH, 1, st.DPBS, 5, 2, 6, 2)
        elif k == 2:
            movprt(st.SWITCH, 1, st.DPBS, 1, 2, 6, 2)
            st.DPBS[0] %= 4; st.WRTN = 2; st.WRTL = 1
        elif k == 3:
            movprt(st.SWITCH, 1, st.DPBS, 3, 2, 6, 2)
            st.DPBS[2] %= 16; st.WRTN = 2; st.WRTL = 3
        elif k == 4:
            movprt(st.SWITCH, 1, st.DPBS, 5, 2, 6, 2)
            st.WRTN = 2; st.WRTL = 5
        return

    # PN2DBL (SPEC=4, SPECINT=14)
    if st.SPSF == 4 and st.SPDF == 12:
        rmov(st.ZERO6, st.DPBS, 6)
        movprt(st.PNLBS, 1, st.DPBS, 5, 2, 6, 2)
        return

    _db_to_dpbs(st)
    _panel_bus(st)


def _db_to_dpbs(st):
    """DB field → DPBS (stage 23300).
    Fortran: CALL RMOV(ZERO6,DPBS,6); I=DPBSF+1
    GO TO (24000,23301,...,23307), I
      23301 DPBSF=1: INBS → DPBS
      23302 DPBSF=2: VALUE (DB literal) → DPBS, with sign extension at 23316
      23303 DPBSF=3: DPXR → DPBS
      23304 DPBSF=4: DPYR → DPBS
      23305 DPBSF=5: MDR  → DPBS
      23306 DPBSF=6: SPFN+P512 → DPBS[1:2], SPFN → DPBS[5:6], sign-extend
      23307 DPBSF=7: TMR  → DPBS
    """
    rmov(st.ZERO6, st.DPBS, 6)
    i = st.DPBSF
    if i == 0:   # NOP
        pass
    elif i == 1:                        # 23301: IN
        rmov(st.INBS, st.DPBS, 6)
    elif i == 2:                        # 23302: DB literal (VALUE)
        movprt(st.VALUE, 1, st.DPBS, 1, 2, 6, 2)
        st.DPBS[0] %= 4
        movprt(st.VALUE, 1, st.DPBS, 5, 2, 6, 2)
        # 23316: sign-extend if DPBS[5] (byte 5, 1-based) >= 128
        if st.DPBS[4] >= 128:
            st.DPBS[2] = 15
            st.DPBS[3] = 255
    elif i == 3:                        # 23303: DPXR
        rmov(st.DPXR, st.DPBS, 6)
    elif i == 4:                        # 23304: DPYR
        rmov(st.DPYR, st.DPBS, 6)
    elif i == 5:                        # 23305: MDR
        rmov(st.MDR, st.DPBS, 6)
    elif i == 6:                        # 23306: SPFN (as AP fp address)
        ta2 = [0, 0]
        tcadd(st.SPFN, st.P512, ta2, 2)
        ta2[0] %= 4
        movprt(ta2, 1, st.DPBS, 1, 2, 6, 2)
        movprt(st.SPFN, 1, st.DPBS, 5, 2, 6, 2)
        # 23316: sign-extend
        if st.DPBS[4] >= 128:
            st.DPBS[2] = 15
            st.DPBS[3] = 255
    elif i == 7:                        # 23307: TMR
        rmov(st.TMR, st.DPBS, 6)


def _panel_bus(st):
    """Panel bus → lights (stage 24000).  Fortran 24101-24103."""
    i = st.SPDF
    if i == 1:
        movprt(st.DPBS, 1, st.LIGHTS, 1, 6, 2, 2)
        st.LIGHTS[0] = st.DPBS[0] & 0xFF
    elif i == 2:
        movprt(st.DPBS, 3, st.LIGHTS, 1, 6, 2, 2)
    elif i == 3:
        movprt(st.DPBS, 5, st.LIGHTS, 1, 6, 2, 2)


def _update_status(st, fv, cb):
    """Stage 30000: update STATUS, MA, TMA, DPA, flags."""
    # Update APSTAT (STATUS) with new FPERR / FACOND / SPCOND
    st.STATUS[0] = (st.FPERR * 32) | (st.FACOND * 8) | st.SPCOND

    # Fortran 30001: TA2 = SPFN; override with DPBS[4:5] for LDREG (FADDF=7,A1F=0)
    rmov(st.SPFN, st.TA2, 2)
    if st.FADDF == 7 and st.A1F == 0:
        movprt(st.DPBS, 5, st.TA2, 1, 6, 2, 2)
    if not st.IXNOP:
        # Restore IHOLD-sourced values after IXNOP path
        pass

    # MA field
    maf = st.MAF
    if maf > 0 and not st.IVAL:
        _ma_update(st, maf)

    # TMA field
    tmaf = st.TMAF
    if tmaf > 0 and not st.IVAL:
        _tma_update(st, tmaf)

    # DPA field
    dpaf = st.DPAF
    if dpaf > 0 and not st.IVAL:
        _dpa_update(st, dpaf)

    # SOP=0, SPS=12..15: direct S-pad writes (Fortran 31000).
    if st.SOPF == 0 and st.SPSF >= 12:
        ta2 = [0, 0]
        if st.SPSF == 12:
            rmov(st.PNLBS, ta2, 2)
        elif st.SPSF == 13:
            movprt(st.DPBS, 1, ta2, 1, 6, 2, 2)
            tcadd(ta2, st.M512, ta2, 2)
        elif st.SPSF == 14:
            movprt(st.DPBS, 5, ta2, 1, 6, 2, 2)
        else:
            ta2[1] = (st.DPBS[2] % 4) * 32 + (st.DPBS[3] // 8) % 32
        mem.mwrit(ta2, st.SP, st.SPDV, st.SPSIZE, 2, 1)

    # FLAG update
    rmov(st.NWFLAG, st.FLAG, 2)
    st.NWFLAG[0] = 0; st.NWFLAG[1] = 0

    # SPFN → STATUS: push ihold block if IXNOP was set
    if st.IXNOP:
        st.SPCOND = st.IHOLD[5]
        for k in range(5):
            fv[k] = st.IHOLD[k + 6]

    # DA output
    _io_group(st, fv)


def _ma_update(st, maf):
    """MA field operations."""
    if maf == 1:   # INCMA
        tcadd(st.AMA, st.ONE2, st.AMA, 2)
    elif maf == 2: # DECMA
        tcadd(st.AMA, st.MONE2, st.AMA, 2)
    elif maf == 3: # SETMA – load from TA2 (= SPFN, or DPBS[4:5] if LDREG)
        rmov(st.TA2, st.AMA, 2)


def _tma_update(st, tmaf):
    """TMA field operations."""
    if tmaf == 1:
        tcadd(st.TMA, st.ONE2, st.TMA, 2)
    elif tmaf == 2:
        tcadd(st.TMA, st.MONE2, st.TMA, 2)
    elif tmaf == 3:  # SETTMA – load from TA2 (SPFN or DPBS if LDREG)
        rmov(st.TA2, st.TMA, 2)


def _dpa_update(st, dpaf):
    """DPA field operations."""
    if dpaf == 1:
        tcadd(st.DPA, st.ONE2, st.DPA, 2)
    elif dpaf == 2:
        tcadd(st.DPA, st.MONE2, st.DPA, 2)
    elif dpaf == 3:  # SETDPA – load from TA2 (SPFN or DPBS if LDREG)
        rmov(st.TA2, st.DPA, 2)
    st.DPA[0] = 0
    st.DPA[1] %= 64


def _io_group(st, fv):
    """Stage 32000: I/O group fields (FADDF=7).
    Fortran dispatch: I=A1F+1, GO TO (32100,NOP,NOP,32150,32200,32300,32400,32500),I
    """
    if st.FADDF != 7:
        return
    a1f = st.A1F
    a2f = st.A2F

    if a1f == 0:          # LDREG  – store DPBS into AP register
        _ldreg(st, a2f)
    elif a1f == 3:        # IOMEM  – LDOMA / REXIT / ROMA (FPS-100)
        _iomem(st, a2f)
    elif a1f == 4:        # OUTPUT – write to IO device
        if a2f <= 3:
            _output_io(st, a2f)
    elif a1f == 5:        # SENSE  – read SPFN into DA (DA already set earlier)
        pass
    elif a1f == 6:        # FLAGS
        _flags(st, a2f)
    elif a1f == 7:        # CONTROL
        _control(st, a2f)
    # A1F=1 and A1F=2 -> NOP in this stage (RDREG handled at 20000 bus-select)


def _ldreg(st, a2f):
    """Fortran 32100-32107: LDREG field – store DPBS into a register.
    K=A2F+1 dispatch: GO TO (NOP, 32101, 32102, 32103, 32104, 32105, 32106, 32107), K
    """
    if a2f == 0:    # NOP (K=1 -> 33000)
        pass
    elif a2f == 1:  # LDSPD – load SPD low nibble from DPBS(6)
        st.SPD[0] = 0
        st.SPD[1] = st.DPBS[5] & 0xF
        st.LDSPD = 1
    elif a2f == 2:  # LDMA – load active MA from DPBS(5:6)
        movprt(st.DPBS, 5, st.AMA, 1, 6, 2, 2)
            # Also trigger MAE page-select output (same as DA=24 output) unless
        # SOP1=WRTLMN or WRTEXP.
        if not (st.WRTN == 2 and st.WRTL != 3):
            _page_select(st, 24, st.DPBS[3])
    elif a2f == 3:  # LDTMA – load TMA from DPBS(5:6)
        movprt(st.DPBS, 5, st.TMA, 1, 6, 2, 2)
    elif a2f == 4:  # LDDPA – load DPA low 6 bits from DPBS(6)
        st.DPA[0] = 0
        st.DPA[1] = st.DPBS[5] & 0x3F
    elif a2f == 5:  # LDSP – load S-pad entry from DPBS, unless SPAD op
        if not ((st.SOPF == 0 and st.SPSF >= 8) or st.SOPF > 1):
            ta2 = [0, 0]
            movprt(st.DPBS, 5, ta2, 1, 6, 2, 2)
            mem.mwrit(ta2, st.SP, st.SPDV, st.SPSIZE, 2, 1)
    elif a2f == 6:  # LDSTAT – load STATUS (deferred via NWSTAT/LDAPS)
        movprt(st.DPBS, 5, st.NWSTAT, 1, 6, 2, 2)
        st.LDAPS = 1
    elif a2f == 7:  # LDDA – load low byte of DA from DPBS(6)
        st.DA[0] = 0
        st.DA[1] = st.DPBS[5]


def _iomem(st, a2f):
    """Fortran 32150: IOMEM field (A1F=3) – FPS-100 LDOMA/REXIT/ROMA."""
    if a2f == 2:    # LDOMA – load inactive MA
        movprt(st.DPBS, 5, st.IMA, 1, 6, 2, 2)


def _page_select(st, da_addr, byte_val):
    """Write a byte to a page-select IODEV slot (DA=24,25,26).
    Used by LDMA to update MAE at the same time as loading AMA.
    Mirrors the masking logic in _output_io for addresses 24-26.
    """
    ta = [0] * 6
    ta[5] = byte_val
    pst = [0] * 6
    mem.mread(mem.IODEV, 26, pst, mem.IOSIZE, 3, 6)
    mode = (pst[5] >> 5) & 1
    if mode == 1 and da_addr in (25, 26):
        return
    mask = (~pst[5]) & 0xF
    if da_addr in (24, 25):
        ta[5] = ta[5] & mask
    if da_addr == 26:
        ta[5] %= 64
    movprt(st.ZERO6, 1, ta, 1, 6, 6, 5)
    mem.mwrit(ta, mem.IODEV, da_addr, mem.IOSIZE, 6, 3)


def _output_io(st, a2f):
    """Output DPBS to IO device (I/O=3, OUT)."""
    i = st.DA[0] * 256 + st.DA[1]
    ta = [0] * 6
    rmov(st.DPBS, ta, 6)

    # Check for special addresses 370-377
    if 248 <= i <= 255:
        j = i - 247
        spec_w = {1: st.CCTR, 2: st.CCST, 3: st.CCTL, 4: st.IMASK,
                  7: st.STAT3, 8: st.STAT2}
        if j in spec_w:
            movprt(ta, 5, spec_w[j], 1, 6, 2, 2)
        return

    # Masked write to IODEV
    pst = [0] * 6
    mem.mread(mem.IODEV, 26, pst, mem.IOSIZE, 3, 6)
    mode = (pst[5] >> 5) & 1
    if mode == 1 and i in (25, 26):
        return
    mask = (~pst[5]) & 0xF
    if i in (24, 25):
        ta[5] = land_scalar(mask, ta[5])
    if i == 26:
        ta[5] %= 64
    movprt(st.ZERO6, 1, ta, 1, 6, 6, 5)
    mem.mwrit(ta, mem.IODEV, i, mem.IOSIZE, 6, 3)


def _flags(st, a2f):
    """FLAG field operations (I/O=6)."""
    i = 2 ** (a2f % 4)
    j = ((a2f + 4) // 4) % 2 * i
    ta2 = [0, ~i & 0xFF]
    lcom(ta2, ta2, 2)
    land(ta2, st.NWFLAG, st.NWFLAG, 2)
    st.NWFLAG[1] += j


def _control(st, a2f):
    """CONTROL field (I/O=7)."""
    k = a2f
    if k == 0:   st.HALT = 1
    elif k == 1: # IORST
        st.INTTYP[1] = 0
        for i in range(16): st.IOINT[i] = 0
    elif k == 5: st.WRTN = 2; st.WRTL = 1
    elif k == 6: st.WRTN = 4; st.WRTL = 3


def _write_dp(st):
    """Stage 33000: write DPX and DPY."""
    # RDPI: save current write buffers
    if st.SOPF == 1 and st.SPSF == 4 and st.SPDF == 9:
        st.RDPI = 1
        rmov(st.DPXW, st.DPXW1, 6)
        rmov(st.DPYW, st.DPYW1, 6)

    # DPX write
    dpxf = st.DPXF
    if dpxf == 1:
        movprt(st.DPBS, st.WRTL, st.DPXW, st.WRTL, 6, 6, st.WRTN)
    elif dpxf == 2:
        movprt(st.FA, st.WRTL, st.DPXW, st.WRTL, 6, 6, st.WRTN)
    elif dpxf == 3:
        movprt(st.FM, st.WRTL, st.DPXW, st.WRTL, 6, 6, st.WRTN)
    if dpxf != 0:
        if not (st.SOPF == 1 and st.SPSF == 4 and st.SPDF == 10):
            for _i in range(6): st.DPX[st.XWA][_i] = st.DPXW[_i]

    # DPY write
    dpyf = st.DPYF
    if dpyf == 1:
        movprt(st.DPBS, st.WRTL, st.DPYW, st.WRTL, 6, 6, st.WRTN)
    elif dpyf == 2:
        movprt(st.FA, st.WRTL, st.DPYW, st.WRTL, 6, 6, st.WRTN)
    elif dpyf == 3:
        movprt(st.FM, st.WRTL, st.DPYW, st.WRTL, 6, 6, st.WRTN)
    if dpyf != 0:
        if not (st.SOPF == 1 and st.SPSF == 4 and st.SPDF == 10):
            for _i in range(6): st.DPY[st.YWA][_i] = st.DPYW[_i]


def _fmul(st):
    """Stage 34000: floating multiplier."""
    if st.FMF != 1 or st.IVAL:
        return
    src_m1 = {0: st.FM, 1: st.DPXR, 2: st.DPYR, 3: st.TMR}
    src_m2 = {0: st.FA, 1: st.DPXR, 2: st.DPYR, 3: st.MDR}
    rmov(src_m1[st.M1F], st.M1, 6)
    rmov(src_m2[st.M2F], st.M2, 6)
    rmov(st.FMB2, st.FMB3, 7)
    rmov(st.FMB1, st.FMB2, 7)
    fpmul(st.M1, st.M2, st.FMB1)


def _fadd(st):
    """Stage 35000: floating adder.

    A1F==0 and A2F==0 are the FTN's "skip" targets (computed GOTO index 1
    lands straight past the RMOV) -- real hardware just leaves A1/A2 holding
    whatever they last had, since they're COMMON-block state, not locals.
    st.A1/st.A2 must therefore persist across calls; a bare "FADD" (no
    operands -- FADDF set by the mnemonic, A1F=A2F=0), the idiom every one
    of the hand-written .S test programs uses to drain adder-pipeline
    latency, depends on exactly this retention.
    """
    if st.FADDF == 7 or (st.FADDF == 0 and st.A1F == 0):
        return
    st.FPAFLG = 0
    if st.FADDF != 0 and st.A1F in (6, 7):
        st.FPAFLG = 1

    if not st.FPAFLG:
        if st.FADDF != 0:
            src_a1 = {1: st.FM, 2: st.DPXR, 3: st.DPYR, 4: st.TMR}
            if st.A1F in src_a1:
                rmov(src_a1[st.A1F], st.A1, 6)
            elif st.A1F >= 5:
                rmov(st.ZERO6, st.A1, 6)
            # A1F == 0: retain st.A1 unchanged
        src_a2 = {1: st.FA, 2: st.DPXR, 3: st.DPYR, 4: st.MDR, 5: st.ZERO6}
        if st.A2F in src_a2:
            rmov(src_a2[st.A2F], st.A2, 6)
        elif st.A2F == 6:
            movprt(st.DPXR, 3, st.A2, 3, 6, 6, 4)
            ta2 = [0, 0]
            tcadd(st.SPFN, st.P512, ta2, 2)
            ta2[0] %= 4
            movprt(ta2, 1, st.A2, 1, 2, 6, 2)
        elif st.A2F == 7:
            rmov(st.ZERO6, st.A2, 6)
            movprt(st.DPXR, 1, st.A2, 1, 6, 6, 2)
            st.A2[2] = (st.SPFN[1] & 3) * 4
        # A2F == 0: retain st.A2 unchanged

    rmov(st.FAB1, st.FAB2, 7)
    if st.FPAFLG:
        movprt(st.A1, 1, st.FAB1, 1, 6, 7, 6)
        if st.A1F == 7:
            movprt(st.A2, 1, st.FAB1, 1, 6, 7, 6)
        st.FAB1[6] = 0
        if (st.FAB1[2] >> 3) & 1:
            st.FAB1[6] = 1
    else:
        fpadd(st.A1, st.A2, st.FAB1, st.FADDF, st.A1F, st.VALUE)


def _tma_fetch(st):
    """Stage 40000: TM address fetch."""
    if (st.SMODE == 0 or
            (st.IVAL == 0 and st.TMAF > 0) or
            (st.FADDF == 7 and st.A1F == 0 and st.A2F == 3)):
        rmov(st.TMB1, st.TMB2, 6)

    tmav = st.TMA[0] * 256 + st.TMA[1]

    if st.TMAW:
        mem.tmmem(2, tmav, st.DPBS)
        rmov(st.ZERO6, st.TMB1, 6)
        return

    # FFT mode?
    if (st.STATUS[1] >> 3) & 1:
        _fft_fetch(st, tmav)
    else:
        mem.tmmem(1, tmav, st.TMB1)


def _fft_fetch(st, tmav):
    """TM fetch in FFT mode."""
    if tmav < 0:
        tmav += 32768
    iquad = (tmav // (st.SFFTSZ * 2)) % 4
    ics   = tmav % 2
    tmav  = (tmav // 2) % st.SFFTSZ
    i = iquad + ics
    if i in (1, 3):
        tmav = st.SFFTSZ - tmav
    if tmav == st.SFFTSZ:
        rmov(st.ZERO6, st.TMB1, 6)
        return
    mem.tmmem(1, tmav, st.TMB1)
    i = iquad - ics
    if ics == 1 and not ((st.STATUS[1] >> 4) & 1):
        i += 2
    if i in (1, 2):
        ta4 = [0] * 4
        movprt(st.TMB1, 3, ta4, 1, 6, 4, 4)
        negate(ta4, 4)
        movprt(ta4, 1, st.TMB1, 3, 4, 6, 4)


def _md_cycle(st):
    """Stage 41000: main data memory cycle."""
    if st.SMODE == 1:
        pass  # skip time-pushing in supervisor mode
    else:
        rmov(st.MDB2, st.MDB3, 7)
        rmov(st.MDB1, st.MDB2, 7)
        st.MDB1[6] = 0

    do_cycle = ((st.MAF >= 1 and not st.IVAL) or
                (st.FADDF == 7 and st.A1F == 0 and st.A2F == 2) or
                (st.FADDF == 7 and st.A1F == 3 and st.A2F == 1))
    if not do_cycle:
        return

    if st.SMODE == 1:   # supervisor: state-push
        rmov(st.MDB2, st.MDB3, 7)
        rmov(st.MDB1, st.MDB2, 7)

    mav = st.AMA[0] * 256 + st.AMA[1]

    if st.MIF != 0 and not st.IVAL:
        # Write
        st.MDB1[6] = -1
        mem.mdmem(1, mav, st.MI)
        if st.MIF == 1:
            movprt(st.FA, st.WRTL, st.MI, st.WRTL, 6, 6, st.WRTN)
        elif st.MIF == 2:
            movprt(st.FM, st.WRTL, st.MI, st.WRTL, 6, 6, st.WRTN)
        elif st.MIF == 3:
            movprt(st.DPBS, st.WRTL, st.MI, st.WRTL, 6, 6, st.WRTN)
        mem.mdmem(2, mav, st.MI)
    else:
        # Read
        st.MDB1[6] = 1
        ta = [0] * 6
        mem.mdmem(1, mav, ta)
        movprt(ta, 1, st.MDB1, 1, 6, 7, 6)

    # Memory lock-out / bank conflict
    st.LASTBK = st.THISBK
    ta = [0] * 6
    mem.mread(mem.IODEV, 24, ta, mem.IOSIZE, 3, 6)
    st.THISBK = (ta[5] & 0xF) * 32 + mav // 4096 + mav % 2
    if st.MDB2[6] != 0 and st.THISBK != st.LASTBK:
        st.CYCLES  += 1.0
        st.CLKCYC  += 1.0


def _specint(st):
    """Stage 45000: SPECINT field (FPS-100 supervisor instructions)."""
    if not (st.SOPF == 1 and st.SPSF == 4):
        return

    if st.SPDF < 7:
        itmp = (st.STAT2[0] >> 3) & 7
        itmp = land_scalar(itmp, 7) << 3
        st.STAT2[0] = land_scalar(st.STAT2[0], 31) | itmp

    i = st.SPDF
    if i == 0:   # ION
        if not (st.STAT2[0] & 8): st.STAT2[0] |= 8
    elif i == 1: # IOFF
        if st.STAT2[0] & 8: st.STAT2[0] &= ~8
    elif i == 2: # SETMOD
        if not (st.STAT2[0] & 16): st.STAT2[0] |= 16
    elif i == 3: # CLRMOD
        if st.STAT2[0] & 16: st.STAT2[0] &= ~16
    elif i == 4: # ENTINT
        st.STAT2[0] = land_scalar(st.STAT2[0], 227) + 20
    elif i == 5: # SELSMA
        if not (st.STAT2[0] & 4): st.STAT2[0] |= 4
    elif i == 6: # SELMA
        if st.STAT2[0] & 4: st.STAT2[0] &= ~4
    elif i == 7: # CMP2
        itmp = land_scalar(st.STAT2[0], 16) << 3
        st.STAT2[0] = land_scalar(st.STAT2[0], 127) | itmp
    elif i == 8: # ENTINT variant (TRAP already handled as INTTYP(1)=1 at 45110)
        st.INTTYP[0] = 1
    elif i == 11: # DBLSW
        movprt(st.DPBS, 5, st.SWITCH, 1, 6, 2, 2)
    elif i == 15: # EXINT
        itmp = land_scalar(st.STAT2[0], 224) >> 3
        st.STAT2[0] = land_scalar(st.STAT2[0], 227) | itmp


def _branch_jump(st):
    """Stage 50000-60000: branching, jumping, interrupts."""
    # PSA breakpoint
    if st.BRKTYP == 1 and st.BRKLOC == st.PSA[0] * 256 + st.PSA[1]:
        st.HALT = 1

    # IO interrupt breakpoints
    for i in range(st.NIOBPT):
        if st.IOBKPT[i][1] == st.PSAV:
            intrpt(1, st.IOBKPT[i][0], st)

    # Increment PSA
    tcadd(st.ONE2, st.PSA, st.PSA, 2)

    # Short branch
    if st.BRANCH:
        ta2 = [0, st.DISPF]
        tcadd(ta2, st.PSA, st.PSA, 2)
        tcadd(st.M21, st.PSA, st.PSA, 2)

    # JMP / JSR (SOPF=1, SPSF=8)
    if st.SOPF == 1 and st.SPSF == 8:
        if st.SPDF % 2 == 0:   # JMP
            rmov(st.PSCOMP, st.PSA, 2)
        else:                  # JSR
            tcadd(st.SRA, st.ONE2, st.SRA, 2)
            if st.SRA[1] // 15 != 0:
                st.SRA[0] = 0
                st.SRA[1] %= 16
                st.STATUS[1] = (st.STATUS[1] // 64) * 64 + (st.STATUS[1] % 32) + 32
            srav = st.SRA[1]
            mem.mwrit(st.PSA, st.SRS, srav, 16, 2, 1)
            rmov(st.PSCOMP, st.PSA, 2)
        st.PSA[0] %= 16
        _post_branch(st)
        return

    # RETURN (COND=7)
    if st.CONDF == 7:
        srav = st.SRA[1]
        mem.mread(st.SRS, srav, st.PSA, 16, 1, 2)
        tcadd(st.SRA, st.MONE2, st.SRA, 2)
        if st.SRA[1] // 15 != 0:
            st.SRA[0] = 0
            st.SRA[1] %= 16
            st.STATUS[1] = (st.STATUS[1] // 64) * 64 + (st.STATUS[1] % 32) + 32

    st.PSA[0] %= 16
    _post_branch(st)


def _post_branch(st):
    """Post-branch: interrupt action, clock counter, two-cycle push."""
    st.CYCLES += 1.0
    st.CLKCYC += 1.0

    # Interrupt
    k = intrpt(2, 0, st)
    if k:
        itmp = (st.STAT2[0] >> 3) & 7
        itmp <<= 3
        st.STAT2[0] = land_scalar(st.STAT2[0], 31) | itmp
        st.STAT2[0] = land_scalar(st.STAT2[0], 227) + 20
        tcadd(st.SRA, st.ONE2, st.SRA, 2)
        if st.SRA[1] // 16 != 0:
            st.SRA[0] = 0
            st.SRA[1] %= 16
            st.STATUS[1] = (st.STATUS[1] // 64) * 64 + (st.STATUS[1] % 32) + 32
        srav = st.SRA[1]
        mem.mwrit(st.PSA, st.SRS, srav, 16, 2, 1)
        rmov(st.ZERO2, st.PSA, 2)

    # APSTAT3 / SRA sync
    if st.ST3FLG:
        st.SRA[0] = 0
        st.SRA[1] = (st.STAT3[0] & 3) * 4 + (st.STAT3[1] >> 6) & 3
    else:
        st.STAT3[0] = st.SRA[1] >> 2 & 3
        st.STAT3[1] = land_scalar(st.STAT3[1], 63) + (st.SRA[1] & 3) * 64

    # Two-cycle instruction extra cycle
    if st.TWOCYC == 2:
        st.CYCLES += 1.0
        if st.SMODE == 1:
            return
        if st.MDB3[6] == 1:
            movprt(st.MDB3, 1, st.MDR, 1, 7, 6, 6)
        rmov(st.MDB2, st.MDB3, 7)
        rmov(st.MDB1, st.MDB2, 7)
        st.MDB1[6] = 0

    # MA restore
    if (st.STAT2[0] >> 2) & 1 == 0:
        rmov(st.AMA, st.MA, 2)
        rmov(st.IMA, st.SMA, 2)
    else:
        rmov(st.AMA, st.SMA, 2)
        rmov(st.IMA, st.MA, 2)

    # Check halt
    if st.HALT:
        return


# ---------------------------------------------------------------------------
# Public entry: run_apsim  –  run until halt
# ---------------------------------------------------------------------------
def run_apsim(st: SimState):
    """Run the AP-120B simulator until a halt condition."""
    while True:
        apsim_step(st)
        if st.HALT:
            return
