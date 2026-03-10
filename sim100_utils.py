"""
sim100_utils.py  –  Low-level register / memory primitives for SIM100.

SIM100 = FPS-100 / AP-120B simulator, originally written in PDP-11 Fortran 77.

The original code represents every multi-bit quantity as an array of 8-bit
bytes (INTEGERs in range 0-255) so that it could run on 16-bit PDP-11 minis
without sign-bit overflow problems in Fortran arithmetic.  That convention is
preserved here verbatim: a "register" is just a list of ints, one int per
byte, most-significant byte first.
"""

# ---------------------------------------------------------------------------
# ADUTIL.MAC equivalents  –  16-bit host utilities
#
# On the PDP-11 these were hand-written assembly routines (ADUTIL.MAC).
# On a >16-bit host (like Python) the only subtlety is keeping results
# masked to 16 bits and using zero-fill shifts (the MAC code uses CLC/ROR
# and CLC/ROL, i.e. the carry is always cleared before each shift step).
# ---------------------------------------------------------------------------

def int16(val):
    """Truncate to unsigned 16 bits (INT16 / IP16 in the MAC file)."""
    return val & 0xFFFF

def iand16(a, b):
    """16-bit logical AND  (IAND16 in ADUTIL.MAC: BIC ~a,b → b&a)."""
    return int16(a & b)

def ior16(a, b):
    """16-bit logical OR  (IOR16: BIS a,b)."""
    return int16(a | b)

def inot16(a):
    """16-bit logical NOT  (INOT16: COM)."""
    return int16(~a)

def iadd16(a, b):
    """16-bit wrapping add  (IADD16: ADD, result wraps mod 65536)."""
    return int16(a + b)

def irsh16(val, n):
    """
    16-bit logical right shift with zero fill, N places.
    The MAC code loops doing  CLC / ROR  so the carry fed in each step is 0.
    Equivalent to (val & 0xFFFF) >> n  for 0 <= n <= 15.
    """
    return int16(int16(val) >> n)

def ilsh16(val, n):
    """
    16-bit logical left shift with zero fill, N places.
    The MAC code loops doing  CLC / ROL.
    Equivalent to (val << n) & 0xFFFF.
    """
    return int16(val << n)


# ---------------------------------------------------------------------------
# rmov  –  register copy
# ---------------------------------------------------------------------------
def rmov(src, dst, w):
    """Copy W bytes from src into dst (in-place)."""
    for i in range(w):
        dst[i] = src[i]


# ---------------------------------------------------------------------------
# movprt  –  partial register transfer
# ---------------------------------------------------------------------------
def movprt(src, s1, dst, d1, sw, dw, n):
    """
    Copy N bytes from src starting at byte index s1-1 (1-based)
    into dst starting at byte index d1-1.
    src is sw bytes wide, dst is dw bytes wide (unused here but kept for
    signature compatibility).
    """
    for i in range(n):
        dst[d1 - 1 + i] = src[s1 - 1 + i]


# ---------------------------------------------------------------------------
# land  –  logical AND (byte-by-byte)
# ---------------------------------------------------------------------------
def land(rega, regb, regc, w):
    """
    Bitwise AND of rega and regb into regc, W bytes wide.
    rega/regb may be plain ints (treated as single-byte scalars) or lists.
    """
    if isinstance(rega, int):
        rega = [rega]
    if isinstance(regb, int):
        regb = [regb]
    if isinstance(regc, int):
        # caller passed a scalar; we can't mutate it – return result instead
        # (callers using scalar form re-assign themselves)
        return rega[0] & regb[0]
    for i in range(w):
        ka = rega[i] & 0xFF
        kb = regb[i] & 0xFF
        kc = 0
        for j in range(8):
            kc >>= 1
            if (ka & 1) and (kb & 1):
                kc |= 0x80
            ka >>= 1
            kb >>= 1
        regc[i] = kc
    return regc


def land_scalar(a, b):
    """AND two single-byte values the 'bit-by-bit' way (same result as a&b)."""
    return a & b & 0xFF


# ---------------------------------------------------------------------------
# lcom  –  logical complement (bitwise NOT, byte-by-byte)
# ---------------------------------------------------------------------------
def lcom(rega, regb, w):
    """Bitwise NOT of rega → regb, W bytes wide."""
    if isinstance(rega, int):
        # scalar form used in some callers
        return (~rega) & 0xFF
    for i in range(w):
        ka = rega[i] & 0xFF
        kb = 0
        for j in range(8):
            kb >>= 1
            if not (ka & 1):
                kb |= 0x80
            ka >>= 1
        regb[i] = kb


# ---------------------------------------------------------------------------
# lshft  –  arithmetic / logical shift
# ---------------------------------------------------------------------------
def lshft(rega, count, w, signed, carry_out, bucket_out):
    """
    Shift REGA COUNT positions left (positive) or right (negative).
    signed=1 → arithmetic (sign-extend on right shift), 0 → logical.
    Returns (carry, bucket) where bucket is OR of bits shifted off.

    Modifies rega in-place.  The original Fortran returned carry/bucket
    through the last two arguments; here we return them as a tuple.
    """
    bucket = 0
    carry = 0
    icnt = abs(count)
    if count == 0:
        return 0, 0

    if count > 0:  # left shift
        for _ in range(icnt):
            carry = (rega[0] >> 7) & 1
            if carry:
                bucket = 1
            for i in range(w - 1):
                rega[i] = ((rega[i] * 2) + ((rega[i + 1] >> 7) & 1)) & 0xFF
            rega[w - 1] = (rega[w - 1] * 2) & 0xFF
    else:  # right shift
        for _ in range(icnt):
            carry = rega[w - 1] & 1
            if carry:
                bucket = 1
            sign_bit = (rega[0] >> 7) & 1 if signed else 0
            for i in range(w - 2, -1, -1):
                rega[i + 1] = (rega[i + 1] >> 1) | ((rega[i] & 1) << 7)
            rega[0] = (rega[0] >> 1) | (sign_bit << 7)
    return carry, bucket


# ---------------------------------------------------------------------------
# tcadd  –  two's-complement addition
# ---------------------------------------------------------------------------
def tcadd(rega, regb, regc, w, _carry=0):
    """
    Add REGA + REGB → REGC, all W bytes wide (big-endian byte arrays).
    Returns carry-out (0 or 1).
    """
    carry = 0
    for i in range(w - 1, -1, -1):
        s = rega[i] + regb[i] + carry
        regc[i] = s & 0xFF
        carry = 1 if s >= 256 else 0
    return carry


# ---------------------------------------------------------------------------
# negate  –  two's complement negate
# ---------------------------------------------------------------------------
def negate(rega, w, _over=0):
    """
    Two's complement negate REGA in-place.  Returns overflow flag.
    """
    one = [0] * w
    one[w - 1] = 1
    is_sign = (rega[0] >> 7) & 1
    lcom(rega, rega, w)
    carry = tcadd(rega, one, rega, w)
    over = is_sign if ((rega[0] >> 7) & 1) == is_sign else 0
    return over


# ---------------------------------------------------------------------------
# mread / mwrit  –  generic memory access
# ---------------------------------------------------------------------------
def mread(mem, ma, reg, msize, mw, rw):
    """
    Fetch location MA of memory MEM into register REG.
    MEM is a list of lists: mem[location][word_index] (0-based).
    mw  = words per memory location
    rw  = bytes in REG
    """
    mar = ma  # 0-based here (original used 1-based Fortran arrays; adjusted)
    if mar < 0 or mar >= msize:
        for i in range(rw):
            reg[i] = 0
        return
    for i in range(mw):
        j = i * 2          # byte index in reg (0-based)
        itmp = mem[mar][i]
        inf = 0
        if itmp < 0:       # 16-bit sign-bit set (stored as Python negative)
            inf = 1
            itmp += 32768
        reg[j]     = (itmp >> 8) | (inf << 7)
        reg[j + 1] = itmp & 0xFF


def mwrit(reg, mem, ma, msize, rw, mw):
    """
    Store register REG into memory MEM location MA.
    """
    mar = ma
    if mar < 0 or mar >= msize:
        return
    for i in range(mw):
        j = i * 2
        inf = (reg[j] >> 7) & 1
        itmp = (reg[j] & 0x7F) * 256 + reg[j + 1]
        if inf:
            itmp -= 32768
        mem[mar][i] = itmp


# ---------------------------------------------------------------------------
# pakrg / unpkrg  –  pack/unpack a 16-bit integer ↔ 2-byte register
# ---------------------------------------------------------------------------
def pakrg(reg):
    """Pack a 2-byte register into a signed 16-bit integer."""
    val = ((reg[0] & 0x7F) << 8) | reg[1]
    if reg[0] & 0x80:
        val -= 32768
    return val


def unpkrg(dec):
    """Unpack a signed 16-bit integer into a 2-element byte list."""
    reg = [0, 0]
    if dec < 0:
        dec += 65536
    reg[0] = (dec >> 8) & 0xFF
    reg[1] = dec & 0xFF
    return reg


# ---------------------------------------------------------------------------
# split  –  decode a 64-bit program-store word (8 bytes) into 24 fields
# ---------------------------------------------------------------------------
def split(reg):
    """Decode a program-store word (8 bytes) into the 24 instruction fields.
    Returns fv[0..23]  (0-based)."""
    fv = [0] * 24
    fv[0]  = (reg[0] >> 7) & 1       # D
    fv[1]  = (reg[0] >> 4) & 7       # SOP
    fv[2]  = (reg[0] >> 2) & 3       # SH
    fv[3]  = ((reg[0] & 3) << 2) | ((reg[1] >> 6) & 3)   # SPS
    fv[4]  = (reg[1] >> 2) & 0xF     # SPD
    fv[5]  = ((reg[1] & 3) << 1) | ((reg[2] >> 7) & 1)   # FADD
    fv[6]  = (reg[2] >> 4) & 7       # A1
    fv[7]  = (reg[2] >> 1) & 7       # A2
    fv[8]  = ((reg[2] & 1) << 3) | ((reg[3] >> 5) & 7)   # COND
    fv[9]  = reg[3] & 0x1F           # DISP
    fv[10] = (reg[4] >> 6) & 3       # DPX
    fv[11] = (reg[4] >> 4) & 3       # DPY
    fv[12] = (reg[4] >> 1) & 7       # DPBS
    fv[13] = ((reg[4] & 1) << 2) | ((reg[5] >> 6) & 3)   # XR
    fv[14] = (reg[5] >> 3) & 7       # YR
    fv[15] = reg[5] & 7              # XW
    fv[16] = (reg[6] >> 5) & 7       # YW
    fv[17] = (reg[6] >> 4) & 1       # FM
    fv[18] = (reg[6] >> 2) & 3       # M1
    fv[19] = reg[6] & 3              # M2
    fv[20] = (reg[7] >> 6) & 3       # MI
    fv[21] = (reg[7] >> 4) & 3       # MA
    fv[22] = (reg[7] >> 2) & 3       # DPA
    fv[23] = reg[7] & 3              # TMA
    return fv


# ---------------------------------------------------------------------------
# incode  –  encode a field value into a program-store word (8 bytes)
# ---------------------------------------------------------------------------
def incode(oct_val, idx, reg):
    """
    Encode OCT_VAL into field IDX (1-based, Fortran convention) of REG.
    Modifies reg in-place.
    """
    i = idx
    # Fields 25-43 alias to earlier cases (see Fortran computed GOTO)
    if i == 25: i = 4
    elif i == 26: i = 4
    elif 27 <= i <= 33: i = 5
    elif i == 34: i = 7
    elif i == 35: i = 7
    elif 36 <= i <= 43: i = 8

    if i == 1:    # D field
        reg[0] = (oct_val & 1) * 128 + (reg[0] & 0x7F)
    elif i == 2:  # SOP
        reg[0] = (oct_val & 7) * 16 + (reg[0] & 0x80) + (reg[0] & 0x0F)
    elif i == 3:  # SH
        reg[0] = (oct_val & 3) * 4 + (reg[0] & 0xF0) + (reg[0] & 3)
    elif i == 4:  # SPS
        reg[0] = (oct_val >> 2) & 3 | (reg[0] & 0xFC)
        reg[1] = (oct_val & 3) * 64 + (reg[1] & 0x3F)
    elif i == 5:  # SPD
        reg[1] = (oct_val & 0xF) * 4 + (reg[1] & 0xC0) + (reg[1] & 3)
    elif i == 6:  # FADD
        reg[1] = (oct_val >> 1) & 3 | (reg[1] & 0xFC)
        reg[2] = (oct_val & 1) * 128 + (reg[2] & 0x7F)
    elif i == 7:  # A1
        reg[2] = (oct_val & 7) * 16 + (reg[2] & 0x80) + (reg[2] & 0x0F)
    elif i == 8:  # A2
        reg[2] = (oct_val & 7) * 2 + (reg[2] & 0xF0) + (reg[2] & 1)
    elif i == 9:  # COND
        reg[2] = (oct_val >> 3) & 1 | (reg[2] & 0xFE)
        reg[3] = (oct_val & 7) * 32 + (reg[3] & 0x1F)
    elif i == 10: # DISP
        reg[3] = (oct_val & 0x1F) + (reg[3] & 0xE0)
    elif i == 11: # DPX
        reg[4] = (oct_val & 3) * 64 + (reg[4] & 0x3F)
    elif i == 12: # DPY
        reg[4] = (oct_val & 3) * 16 + (reg[4] & 0xC0) + (reg[4] & 0x0F)
    elif i == 13: # DPBS
        reg[4] = (oct_val & 7) * 2 + (reg[4] & 0xF0) + (reg[4] & 1)
    elif i == 14: # XR
        reg[4] = (oct_val >> 2) & 1 | (reg[4] & 0xFE)
        reg[5] = (oct_val & 3) * 64 + (reg[5] & 0x3F)
    elif i == 15: # YR
        reg[5] = (oct_val & 7) * 8 + (reg[5] & 0xC0) + (reg[5] & 7)
    elif i == 16: # XW
        reg[5] = (oct_val & 7) + (reg[5] & 0xF8)
    elif i == 17: # YW
        reg[6] = (oct_val & 7) * 32 + (reg[6] & 0x1F)
    elif i == 18: # FM
        reg[6] = (oct_val & 1) * 16 + (reg[6] & 0xE0) + (reg[6] & 0x0F)
    elif i == 19: # M1
        reg[6] = (oct_val & 3) * 4 + (reg[6] & 0xF0) + (reg[6] & 3)
    elif i == 20: # M2
        reg[6] = (oct_val & 3) + (reg[6] & 0xFC)
    elif i == 21: # MI
        reg[7] = (oct_val & 3) * 64 + (reg[7] & 0x3F)
    elif i == 22: # MA
        reg[7] = (oct_val & 3) * 16 + (reg[7] & 0xC0) + (reg[7] & 0x0F)
    elif i == 23: # DPA
        reg[7] = (oct_val & 3) * 4 + (reg[7] & 0xF0) + (reg[7] & 3)
    elif i == 24: # TMA
        reg[7] = (oct_val & 3) + (reg[7] & 0xFC)
