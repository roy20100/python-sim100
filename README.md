# SIM100 – FPS-100 / AP-120B Simulator (Python)

## Overview

This is a complete Python translation of **SIM100.FTN**, a Fortran 77
simulator for the Floating Point Systems **AP-120B** / **FPS-100** array
processor, originally written for the PDP-11 under RSX-11M in 1979
(SIM100 REL. 1.00, 09/01/79).

The simulator faithfully reproduces the internal data transfers of the
AP-120B pipeline, including the 38-bit floating-point unit, table memory
ROM, program store, main data memory, and I/O device register file.

---

## File layout

| File | Description |
|------|-------------|
| `sim100.py` | Entry point – start the interactive debugger |
| `sim100_debugger.py` | Command interpreter (APD subroutine + LODINP loader) |
| `sim100_apsim.py` | Core instruction-cycle engine (APSIM subroutine) |
| `sim100_mem.py` | Memory subsystems: PS, MD, TM ROM+RAM, IODEV (PSMEM, MDMEM, TMMEM, TMROM block data) |
| `sim100_fp.py` | Floating-point arithmetic: add, multiply, normalise, convert (FPADD, FPMUL, NORMAL, FPINPT, FPOUT) |
| `sim100_utils.py` | Low-level byte-register primitives (RMOV, MOVPRT, LAND, LCOM, LSHFT, TCADD, NEGATE, MREAD, MWRIT, PAKRG, UNPKRG, SPLIT, INCODE, NUMOUT) |
| `asm2lm.py` | Assembler: octal PS/MD source → APLOAD binary load module |
| `APLOAD_Format.docx` | APLOAD binary load-module format reference |

---

## Running

```
python sim100.py
```

The simulator prints the banner `SIM100   REL.  1.00 , 09/01/79` and
presents a `*` prompt.  All addresses and values default to **octal**
unless changed with `N`.

---

## Command reference

### Notation

- `<addr>` — address in the current radix (default octal)
- `<n>` — integer in the current radix unless otherwise noted
- `<val>` — value in the current radix (or a float if `F 1` is active)
- Square brackets `[…]` denote optional parts
- All command letters are case-insensitive

---

### Execution

| Command | Syntax | Description |
|---------|--------|-------------|
| `R` | `R <addr>` | Set PSA to `<addr>` (offset added), reset cycle counter, then proceed |
| `P` | `P` | Proceed from current PSA until a halt condition |
| `S` | `S [<n>]` | Set step count to `<n>` (default 1) — **does not run**; follow with `P` |
| `Q` | `Q <n>` | Set breakpoint pass count; halt after breakpoint is hit `<n>` times (default 1) |
| `I` | `I` | Assert IORST: reset the AP-120B state before the next `P` or `R` |

**Step workflow:** `S 1` then `P` executes one instruction and returns to
the `*` prompt.  `S 5` then `P` executes five instructions.  `Q 3` then
`P` passes through a breakpoint twice before halting on the third hit.

After every `P` / `R` return the simulator prints the PSA and elapsed time:
```
 PSA= 000401      0.25 US.
```
If a memory location was previously examined with `E`, its current
contents are also re-displayed automatically.

---

### Breakpoints

| Command | Syntax | Description |
|---------|--------|-------------|
| `B` | `B PS\|MD\|TM <addr>` | Set a memory breakpoint |
| `D` | `D` | Delete all breakpoints and I/O interrupt breakpoints |
| `L` | `L` | List current breakpoint and all I/O interrupt breakpoints |
| `A` | `A <dev> <psa>` | Add I/O interrupt breakpoint: halt when device `<dev>` interrupts at PSA `<psa>` (up to 6 entries) |

---

### Examine and change

| Command | Syntax | Description |
|---------|--------|-------------|
| `E` | `E <name> [<addr>]` | Examine a register or memory location. Memories require an address; registers do not. Sets the "currently open" location for `.`, `+`, `-`, `C`. |
| `.` | `.` | Re-examine the currently open location |
| `+` | `+` | Increment address by 1 and re-examine |
| `-` | `-` | Decrement address by 1 and re-examine |
| `C` | `C <val>` | Change the currently open location. For 38-bit registers: float if `F 1`, else three octal words (exp, hi-mant, lo-mant) prompted on separate lines. For PS words: four 16-bit octal words if `V 0`; field-name + value if `V 1`. |
| `Z` | `Z` | Zero all memories (PS, MD, TM RAM, DPX, DPY, SP, IODEV, SRS) and all registers. Executed once at startup. |

---

### Register and memory names

Memories (require an address with `E`):

```
PS    MD    TM    DPX   DPY   IO    SP    SRS
```

Registers (no address needed):

```
MA    TMA   DPA   PSA   SPD   STAT  DA    SWCH
LGTS  MDR   TMR   MI
DPBS  INBS  PNBS  SPFN  FLAG
SRA   FA    FM    M1    M2    A1    A2
DPIX  DPIY  SMA   ST2   ST3   IMSK  CCTR  CCST  CCTL
```

| Register | Width | Description |
|----------|-------|-------------|
| `PSA` | 16-bit | Program counter (Program Store Address) |
| `MA` | 16-bit | Active MD address register |
| `TMA` | 16-bit | Table memory address register |
| `DPA` | 16-bit | Data pad address register |
| `SPD` | 16-bit | S-pad destination address |
| `STAT` | 16-bit | AP status word (APSTAT) |
| `ST2` | 16-bit | APSTAT2 (FPS-100) |
| `ST3` | 16-bit | APSTAT3 |
| `DA` | 16-bit | Device address |
| `SWCH` | 16-bit | Switch register (front panel) |
| `LGTS` | 16-bit | Lights register (front panel) |
| `SRA` | 16-bit | Subroutine return address |
| `IMSK` | 16-bit | Interrupt mask |
| `CCTR` | 16-bit | Clock counter |
| `CCST` | 16-bit | Clock status |
| `CCTL` | 16-bit | Clock control |
| `FA` | 38-bit | FP adder accumulator |
| `FM` | 38-bit | FP multiplier accumulator |
| `M1` | 38-bit | Multiplier input 1 |
| `M2` | 38-bit | Multiplier input 2 |
| `A1` | 38-bit | Adder input 1 |
| `A2` | 38-bit | Adder input 2 |
| `MDR` | 38-bit | MD data register |
| `TMR` | 38-bit | TM data register |
| `MI` | 38-bit | Multiplier intermediate |
| `DPBS` | 38-bit | DP bus register |
| `INBS` | 38-bit | Input bus register |
| `PNBS` | 38-bit | Panel bus register |
| `SPFN` | 38-bit | S-pad function register |
| `FLAG` | 38-bit | Flag register |
| `DPIX` | 38-bit | DPX index register |
| `DPIY` | 38-bit | DPY index register |
| `SMA` | 38-bit | Supervisor MA register (FPS-100) |

---

### Display flags

| Command | Syntax | Description |
|---------|--------|-------------|
| `F` | `F <0\|1>` | 38-bit register display/input mode. `0` = three octal integers (exp, hi-mant, lo-mant). `1` = decimal floating-point. Default is `1`. |
| `V` | `V <0\|1>` | PS word display/input mode. `0` = four raw 16-bit octal words. `1` = decoded 24-field instruction listing. Default is `0`. |
| `N` | `N <8\|10\|16>` | Set display and input radix (argument always decimal). `H` is an alias. Default is `8` (octal). |
| `O` | `O <n>` | Set PS offset register. All PS and PSA addresses displayed to the user have this subtracted; it is added back internally. Allows working with relocatable programs using link-time addresses. |

---

### PS instruction fields (`V 1` mode)

When `V 1` is active, `E PS <addr>` decodes the 64-bit instruction word
into 24 named fields displayed six per line:

```
Field  Bits  Description
-----  ----  -----------
D        1   Destination select (0 = DPX, 1 = DPY)
SOP      3   S-pad operation code
SH       2   Shift amount
SPS      4   S-pad source select
SPD      4   S-pad destination select
FADD     3   FP adder operation
A1       3   FP adder A1 input select
A2       3   FP adder A2 input select
COND     4   Branch condition select
DISP     5   Branch displacement (two's complement, in instruction words)
DPX      2   DPX address (within active pad)
DPY      2   DPY address (within active pad)
DPBS     3   DP bus source select
XR       2   X-path read address
YR       2   Y-path read address
XW       3   X-path write address
YW       3   Y-path write address
FM       1   Multiplier FM input select
M1       2   Multiplier M1 input select
M2       2   Multiplier M2 input select
MI       2   MI register select
MA       2   MD address source
DPA      2   DPA load select
TMA      2   TMA load select
```

In `V 1` mode, `C` prompts for a field name (e.g. `FADD`) followed by a
new value; only that field is modified in the instruction word.

---

### File I/O

| Command | Syntax | Description |
|---------|--------|-------------|
| `Y` | `Y PS\|MD\|TM <start>` | Yank (read) data from a text file into memory starting at `<start>`. Prompts for filename. |
| `W` | `W PS\|MD\|TM <start> <end>` | Write memory contents to a text file. Prompts for filename. |
| `G` | `G` | Load an APLOAD binary load module. Prompts for filename. Handles all record types (code, DB init, skip, end). See `APLOAD_Format.docx`. |

**Y/W text file format (PS):** first line is the count; subsequent lines
each hold four 16-bit octal words and the address.

**Y/W text file format (MD/TM):** first line is the count.  With `F 0`:
three octal words + address per line.  With `F 1`: one decimal float +
address per line.  Y reads back in the same format W wrote.

---

### Miscellaneous

| Command | Syntax | Description |
|---------|--------|-------------|
| `T` | `T` | Print elapsed simulated time in microseconds since last `R` |
| `M` | `M <1\|2>` | Memory speed: `1` = 250 ns/cycle (default), `2` = 500 ns/cycle |
| `U` | `U <i1> <i2> <i3>` | FPS-100: set supervisor/interrupt/MA bits in APSTAT2. `i1` = supervisor mode, `i2` = universal interrupt enable, `i3` = supervisor MAR (each 0 or 1) |
| `X` | `X` | Exit the simulator |

---

### Interrupting a running program

Press **Ctrl-C** (any platform) or **Ctrl-E** (Unix with a real terminal)
while the simulator is executing to interrupt it and return to the `*`
prompt.  The PSA at the point of interruption is printed.

---

## Typical debug session

```
* G                        load a program (APLOAD binary)
 File: prog.lm

* E PSA                    check current program counter
 PSA  000000

* C 400                    set PSA to octal 400

* S 1                      arm step-by-one
* P                        execute one instruction
 PSA= 000401      0.25 US.

* E PS 400                 examine instruction at 400 (V 0 mode: raw words)
 PS    000400  000000  010000  000000  000000

* V 1                      switch to field display
* E PS 400                 re-examine in field mode
 PS    000400
   D  00   SOP  00   SH  00   SPS  00   SPD  00   FADD  00
   A1  00   A2  00   COND  00   DISP  00   DPX  00   DPY  00
   ...

* B PS 410                 set breakpoint at 410
* Q 1                      halt on first hit
* P                        run to breakpoint
 PSA= 000410      2.00 US.

* E MD 0                   examine MD[0]
 MD    000000  000400  000000  000000

* F 1                      switch to float display
* .
 MD    000000      1.0000000000

* C 3.14159                change MD[0] to pi

* E FA                     examine FP adder accumulator (no address needed)
 FA      1.0000000000

* E TM 4451                examine TM function coefficient (16.0)
 TM    004451      16.0000000000

* T                        show elapsed time
       2.50 US.

* X                        exit
```

---

## asm2lm.py — Assembler

Converts octal assembly listings and data to APLOAD binary load modules.

```
python asm2lm.py [-p ps_file] [-m md_file] [-o out.lm] [--vtype {1,2,4}] [-v]
```

**PS source** — four octal 16-bit words per line, optional leading address:

```
; addr   w1      w2      w3      w4
000     000000  000000  000000  000000
001     010000  000000  000000  000001
```

**MD source** depends on `--vtype`:

| `--vtype` | Format | Notes |
|-----------|--------|-------|
| `1` | `<addr>  <signed-integer>` | Integer → AP fixed-point (exponent 528) |
| `2` (default) | `<addr>  <float>` | Decimal float → AP 38-bit via FPINPT (IEEE 32-bit intermediate) |
| `4` | `<addr>  <octal-w1>  <octal-w2>` | IBM System/360 32-bit hex float passthrough — exact AP bits |

`--vtype 2` loses ~4 mantissa bits for irrational values (π, 1/√2, etc.)
due to the IEEE 32-bit intermediate.  Use `--vtype 4` with pre-computed
IBM hex values for exact AP bit patterns.

---

## AP-120B / FPS-100 memory map

| Region | Hardware address (octal) | Size | Description |
|--------|--------------------------|------|-------------|
| PS | 000000 – 000777 | 512 × 64-bit | Program store |
| MD | per MAE page (IO[24]) | 32768 × 38-bit per page (`PAGSIZ` in `sim100_mem.py`) | Main data memory, `PAGNUM`=1 page configured |
| TM FFT table | 000000 – 000077 | 64 × 38-bit | FFT cosine coefficients |
| *(hole)* | 000100 – 003777 | — | Unmapped |
| TM function coefficients | 004000 – 004454 | 301 × 38-bit | Reciprocals, trig, math constants |
| *(hole)* | 004455 – 017777 | — | Unmapped |
| TM RAM | 020000 – 020222 | 147 × 38-bit | Read/write table memory |
| TM special register | 177777 | 38-bit | FPS-100 hardware register |

The MD page is selected by IODEV[24] bits 3–0 (MAE register).

---

## TM function coefficient table (04000–04454)

Three contiguous sections:

**Reciprocal table (04000–04202, 131 entries):** Values `2/(n+1)` for n = 255
down to 1, plus 1.0 and 2.0.  Used by the AP's Newton-Raphson division.

**Sine/cosine quarter-table (04203–04306, 100 entries):** cos(k·π/200) for
k = 0–99, covering 0 to π/2.  The FFT hardware reconstructs the full
period using quadrant symmetry.

**Mathematical constants (04307–04454, 70 entries):** Polynomial coefficients
for sin, cos, exp, log, sqrt, and cbrt; plus π, e, ln 2, log₁₀ 2, √2,
√3, √5, √10, 1/√2, 1/√3, 1/√5, Euler γ, the golden ratio φ, powers of
two from 1/16 to 16, and the small integers 1–10.

Selected addresses:

```
04000  1/256    04001  1.0      04002  2.0      04203  √2
04206  1/√2     04230  √3/2     04262  2/π      04307  2/π (alt)
04312  π/2      04322  π        04323  e        04333  ln 2
04338  √3       04339  √5       04400  -1/3     04402  π
04430  1/2      04431  3.0      04440  1/16     04451  16.0
04452  1/√3     04453  1/√5     04454  1/√10
```

---

## Translation notes

### Changes from the original Fortran

| Original Fortran construct | Python replacement |
|----------------------------|-------------------|
| `CALL SETTY(ITTI,ITTO)` — get console channel numbers | `sys.stdin` / `sys.stdout` |
| `CALL AREAD` / `IREAD` / `FREAD` — read from console on next line | values read from the same command line (e.g. `C 400` not `C` ↵ `400` ↵) |
| `CALL GTFIL / CLFIL` — RSX-11 file channel management | `open()` / `close()` with filename prompt |
| `CALL NUMOUT` — format integer to character array | `format(val, ...)` |
| `CALL TERM(I)` — poll hardware sense switch | background thread on `/dev/tty` (cbreak) + SIGINT fallback |
| `RETURN` from APD overlay | direct `run_apsim(st)` call |
| Fortran `COMMON` blocks | `SimState` dataclass |
| Computed `GO TO` | `if/elif` chains |
| 16-bit arithmetic (`IAND16`, `IRSHFT`, etc.) | `& 0xFFFF`, `>>`, `<<` with masking |

### What stayed the same

- Register byte-list representation (MSB first, 8-bit elements) — the
  original design to avoid 16-bit sign overflow in Fortran 77
- All arithmetic: `TCADD`, `NEGATE`, `LAND`, `LCOM`, `LSHFT`, `NORMAL`,
  `FPMUL`, `FPADD` translated instruction-for-instruction
- All 365 TM ROM entries from the original `DATA` statements
- Cycle-timing constants and instruction latency model
- `SPLIT` / `INCODE` field decode/encode — exact 24-field bit layout
- `LODINP` binary record parsing — reads real APLOAD output files

### Python-only additions

- `G` command — LODINP was a standalone RSX-11 program; here it is an
  integrated debugger command
- `_sync_to/from_apreg` — bridges the named `SimState` fields and the
  flat `APREG` byte array used by the original for both debugger and APSIM
- `asm2lm.py` — no equivalent in the original distribution

---

## Known limitations

1. `C` in `V 1` (field input) mode — changing individual instruction
   fields interactively is partially stubbed.
2. Panel bus / front-panel lights — SWCH and LGTS are present but no
   GUI is attached.
3. Some `FPADD` edge cases (FIX/SCALE single-operand modes) may need
   verification against hardware reference values.
4. DPA window register in `_dp_effective()` currently clamps to 0–31;
   full DPA windowing is not yet implemented.
