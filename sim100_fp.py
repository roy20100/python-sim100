"""
sim100_fp.py  –  Floating-point arithmetic for the AP-120B / FPS-100 simulator.

The AP-120B uses a 38-bit floating-point format:
    bits 37-28 : 10-bit biased exponent (bias = 512)
    bits 27- 0 : 28-bit two's-complement mantissa, normalised so that the
                 top two bits differ (01 = positive, 10 = negative)

Internally the simulator stores each value as 6 bytes:
    bytes 0-1  : exponent (10 bits, right-justified, bias 512)
    bytes 2-5  : mantissa (28 bits, left-justified in 4 bytes, right-nibble
                 is zero in the stored representation)

ANSWER(7) / byte index 6 of the result from NORMAL holds condition bits:
    bit 0  (1) : negative
    bit 1  (2) : zero
    bit 3  (8) : exponent underflow
    bit 4 (16) : exponent overflow
"""

from sim100_utils import (rmov, movprt, lshft, tcadd, negate, lcom, land,
                           land_scalar)


# ---------------------------------------------------------------------------
# normal  –  normalise, round, and set condition / error bits
# ---------------------------------------------------------------------------
def normal(ec, mc, answer, trunc, nocnt):
    """
    Normalise mantissa MC (4 bytes), set exponent EC, write 7-byte ANSWER.
    trunc=1 → truncate instead of round (convergent rounding otherwise).
    nocnt   → maximum normalisation shifts allowed (0=inhibit, 2=mul, 40=normal).
    Modifies answer in-place.  Returns answer.
    """
    ncnt = nocnt
    answer[6] = 0
    # Rounding constants (positive/negative × truncate/round)
    rndcon = [7, 8, 0, 15]   # indices: trunc*2 + sign
    isc = 0

    # Check for all-zeros or all-ones mantissa → force clean zero
    tmp = mc[:]
    ishift = -4 if trunc else -3
    lshft(tmp, ishift, 4, 1, 0, 0)
    iall = 255 if tmp[0] != 0 else 0
    all_same = all(tmp[j] == iall for j in range(4))
    if all_same:
        ec = 0
        for j in range(4):
            mc[j] = 0
        answer[6] += 2
        answer[0] = ec >> 8
        answer[1] = ec & 0xFF
        movprt(mc, 1, answer, 3, 4, 7, 4)
        return answer

    # Normalise loop: look for 01 or 10 in top two bits
    while True:
        inrm = (mc[0] >> 6) & 3
        if inrm in (1, 2) or ncnt <= 0:
            break
        lshft(mc, 1, 4, 1, 0, 0)
        ec -= 1
        ncnt -= 1

    # Build rounding constant
    isc = (mc[0] >> 7) & 1
    irnd = trunc * 2 + isc
    round_c = [0, 0, 0, rndcon[irnd]]
    tcadd(mc, round_c, mc, 4)

    # If all-ones overflowed on rounding, denormalise one right
    if not (isc == 1 or mc[0] < 128):
        lshft(mc, -1, 4, 0, 0, 0)
        ec += 1

    # Underflow
    if ec < 0:
        answer[6] = 8  # underflow flag
        ec = 0
        for j in range(4):
            mc[j] = 0
        answer[6] += 2  # zero
        answer[0] = 0
        answer[1] = 0
        movprt(mc, 1, answer, 3, 4, 7, 4)
        return answer

    # Overflow
    if ec >= 1024:
        answer[6] = 16
        ec = 1023
        if isc == 1:  # max negative
            mc[0] = 128
            for j in range(1, 4):
                mc[j] = 0
        else:         # max positive
            mc[0] = 127
            for j in range(1, 4):
                mc[j] = 255

    # Set sign condition bit
    if isc == 1:
        answer[6] += 1

    # Align mantissa right and store
    lshft(mc, -4, 4, 0, 0, 0)

    # Check if result is zero after alignment
    if all(mc[k] == 0 for k in range(4)):
        ec = 0
        answer[6] = (answer[6] // 4) * 4 + 2
        mc[0] = mc[1] = mc[2] = mc[3] = 0

    answer[0] = ec >> 8
    answer[1] = ec & 0xFF
    movprt(mc, 1, answer, 3, 4, 7, 4)
    return answer


# ---------------------------------------------------------------------------
# fpmul  –  floating-point multiply
# ---------------------------------------------------------------------------
def fpmul(m1, m2, m3):
    """
    Multiply M1 × M2, store 7-byte result in M3 (6 data bytes + 1 cond byte).
    Modifies m3 in-place.
    """
    # Extract mantissas and shift left 4 places (align to left boundary)
    ma = [0] * 4
    mb = [0] * 4
    movprt(m1, 3, ma, 1, 6, 4, 4)
    movprt(m2, 3, mb, 1, 6, 4, 4)
    lshft(ma, 4, 4, 0, 0, 0)
    lshft(mb, 4, 4, 0, 0, 0)

    # Add exponents, subtract bias (512), add 1 for alignment
    ec = (m1[0] * 256 + m1[1]) + (m2[0] * 256 + m2[1]) - 512 + 1

    # Take absolute values; remember product sign
    isa = 1
    if ma[0] >= 128:
        negate(ma, 4)
        isa = -1
    isb = 1
    if mb[0] >= 128:
        negate(mb, 4)
        isb = -1
    isc = isa * isb

    # 16 cross-products (4×4 byte multiply)
    mc = [0] * 8
    for i in range(4):
        mhp = [0] * 8
        mlp = [0] * 8
        for j in range(4):
            k = i + j + 2
            mal = ma[i] & 63
            mah = (ma[i] >> 6) & 3
            mbl = mb[j] & 63
            mbh = (mb[j] >> 6) & 3
            ipl = mal * mbl + (mal * mbh + mah * mbl) * 64
            iph = mah * mbh * 16
            mhp[k - 2] = (ipl >> 8) + iph
            mlp[k - 1] = ipl & 0xFF
        tcadd(mhp, mc, mc, 8)
        tcadd(mlp, mc, mc, 8)

    if isc == -1:
        negate(mc, 8)

    # Collect extra bits into LSB
    ibuket = 1 if any(mc[j] for j in range(4, 8)) else 0
    if (mc[3] & 1) == 0 and ibuket:
        mc[3] += ibuket

    # Pack into 4-byte mantissa and normalise (max 2 shifts)
    ma2 = [0] * 4
    movprt(mc, 1, ma2, 1, 8, 4, 4)
    normal(ec, ma2, m3, 0, 2)
    return m3


# ---------------------------------------------------------------------------
# fpadd  –  floating-point adder
# ---------------------------------------------------------------------------
def fpadd(a1, a2, a3, faddf, fadd1f, value):
    """
    Floating-point add/sub/logical operation.
    faddf  = adder opcode (0-6)
    fadd1f = single-op sub-opcode (when faddf==0)
    value  = 2-byte VALUE field (for SCALE / FIX)
    Writes 7-byte result into a3.  Modifies a3 in-place.
    """
    ma = [0] * 4
    mb = [0] * 4
    movprt(a1, 3, ma, 1, 6, 4, 4)
    movprt(a2, 3, mb, 1, 6, 4, 4)
    lshft(ma, 4, 4, 0, 0, 0)
    lshft(mb, 4, 4, 0, 0, 0)
    ea = a1[0] * 256 + a1[1]
    eb = a2[0] * 256 + a2[1]
    trunc = 0
    nocnt = 40
    ism = 0

    # Shift both right one place (guard bit room)
    lshft(ma, -1, 4, 1, 0, 0)
    lshft(mb, -1, 4, 1, 0, 0)
    ea += 1
    eb += 1

    if faddf == 0:
        # Single-op instructions
        mc = mb[:]
        ec = eb
        _single_op(fadd1f, mc, ec, ma, mb, ea, eb, value, a1, a3, trunc, nocnt, ism)
        return a3

    # Negation for subtract
    if faddf == 1:
        negate(ma, 4)
    if faddf == 2:
        negate(mb, 4)

    # Swap so smaller exponent goes into mb
    delta = ea - eb
    ec = ea
    if delta < 0:
        ma, mb = mb[:], ma[:]
        ec = eb

    delta = -abs(delta)
    mc = [0] * 4
    if delta < -32:
        mb = [0, 0, 0, 0]
    else:
        _, kc = lshft(mb, delta, 4, 1, 0, 0)
        if (mb[3] & 1) == 0 and kc:
            mb[3] += kc

    if faddf in (1, 2, 3):   # add (after possible negate)
        tcadd(ma, mb, mc, 4)
    elif faddf == 4:          # equivalence
        mt = [0] * 4
        lcom(ma, mc, 4)
        land(mb, mc, mc, 4)
        lcom(mb, mt, 4)
        land(ma, mt, mt, 4)
        tcadd(mt, mc, mc, 4)
        lcom(mc, mc, 4)
    elif faddf == 5:          # AND
        land(ma, mb, mc, 4)
    elif faddf == 6:          # OR
        mt = [0] * 4
        lcom(ma, mt, 4)
        lcom(mb, mc, 4)
        land(mt, mc, mc, 4)
        lcom(mc, mc, 4)
    else:
        tcadd(ma, mb, mc, 4)

    normal(ec, mc, a3, trunc, nocnt)
    if ism:
        a3[2] += 8
        a3[6] += 1
    return a3


def _single_op(fadd1f, mc, ec, ma, mb, ea, eb, value, a1_out, a3, trunc, nocnt, ism):
    """Helper for single-operand FADD instructions."""
    mt = [0] * 4
    if fadd1f == 2:    # FIX truncated
        trunc = 1
        iscale = 512 + 27
        nocnt = 0
        _fix_scale_common(mc, ec, iscale, trunc, nocnt, a1_out, a3, ism)
    elif fadd1f == 1:  # FIX rounded
        iscale = 512 + 27
        nocnt = 0
        _fix_scale_common(mc, ec, iscale, trunc, nocnt, a1_out, a3, ism)
    elif fadd1f == 3:  # SCALE truncated
        trunc = 1
        iscale = (value[0] & 3) * 256 + value[1]
        i = 512 if iscale < 512 else -512
        iscale = iscale + i - 1
        nocnt = 0
        _fix_scale_common(mc, ec, iscale, trunc, nocnt, a1_out, a3, ism)
    elif fadd1f == 6:  # SCALE rounded
        iscale = (value[0] & 3) * 256 + value[1]
        i = 512 if iscale < 512 else -512
        iscale = iscale + i - 1
        nocnt = 0
        _fix_scale_common(mc, ec, iscale, trunc, nocnt, a1_out, a3, ism)
    elif fadd1f == 4:  # signed-magnitude → 2's complement
        if (mc[0] >> 7) & 1:
            mc[0] &= 0x3F
            negate(mc, 4)
        normal(ec, mc, a3, trunc, nocnt)
    elif fadd1f == 5:  # 2's complement → signed magnitude
        if (mc[0] >> 7) & 1:
            negate(mc, 4)
            ism = 1
        normal(ec, mc, a3, trunc, nocnt)
        if ism:
            a3[2] += 8
            a3[6] += 1
    elif fadd1f == 7:  # absolute value
        if (mc[0] >> 7) & 1:
            negate(mc, 4)
        normal(ec, mc, a3, trunc, nocnt)
    else:
        normal(ec, mc, a3, trunc, nocnt)


def _fix_scale_common(mc, ec, iscale, trunc, nocnt, a1_out, a3, ism):
    """Shared logic for FIX and SCALE."""
    a1_out[0] = (iscale + 1) >> 8
    a1_out[1] = (iscale + 1) & 0xFF
    for k in range(2, 6):
        a1_out[k] = 0
    delta = ec - iscale
    if delta > 1:
        ec -= 2
        carry, kc = lshft(mc, 2, 4, 0, 0, 0)
        mc[0] = kc * 128 + (mc[0] & 0x7F)
        normal(ec, mc, a3, trunc, nocnt)
        return
    if delta < -32:
        for j in range(4):
            mc[j] = 0
        ec = 0
    else:
        _, kc = lshft(mc, delta, 4, 1, 0, 0)
        if (mc[3] & 1) == 0 and kc:
            mc[3] += kc
        ec = iscale
    normal(ec, mc, a3, trunc, nocnt)


# ---------------------------------------------------------------------------
# fpinpt  –  host double → AP-120B floating-point format
# ---------------------------------------------------------------------------
def fpinpt(decin):
    """
    Convert a Python float to a 6-byte AP-120B register list.
    Returns reg[0..5].
    """
    reg = [0] * 6
    dec = float(decin)
    if dec == 0.0:
        return reg
    isg = 0
    if dec < 0.0:
        isg = 1
        dec = -dec
    iexp = 512
    while dec >= 1.0:
        dec /= 2.0
        iexp += 1
    while dec < 0.5:
        dec *= 2.0
        iexp -= 1
    # Extract 8 bytes of mantissa
    mant = [0] * 8
    for i in range(8):
        dec *= 256.0
        idec = int(dec)
        mant[i] = idec
        dec -= idec
    # Left shift 1 (to normalised form)
    lshft(mant, -1, 8, 0, 0, 0)
    if isg:
        negate(mant, 8)
    # Collect extra bits into LSB
    ibuket = 1 if any(mant[j] for j in range(4, 8)) else 0
    if (mant[3] & 1) == 0 and ibuket:
        mant[3] += ibuket
    mc = [0] * 4
    movprt(mant, 1, mc, 1, 8, 4, 4)
    wrk = [0] * 7
    normal(iexp, mc, wrk, 0, 40)
    movprt(wrk, 1, reg, 1, 7, 6, 6)
    return reg


# ---------------------------------------------------------------------------
# fpout  –  AP-120B floating-point format → host double
# ---------------------------------------------------------------------------
def fpout(reg, maxex):
    """
    Convert a 6-byte AP-120B register to a Python float.
    Returns (value, overflow_flag).
    """
    mant = [0] * 4
    movprt(reg, 3, mant, 1, 6, 4, 4)
    lshft(mant, 4, 4, 0, 0, 0)
    lshft(mant, -1, 4, 1, 0, 0)
    if all(mant[j] == 0 for j in range(4)):
        return 0.0, 0
    iex = reg[0] * 256 + reg[1] - 512 + 1
    if abs(iex) >= maxex:
        return 0.0, 1
    isg = (mant[0] >> 7) & 1
    if isg:
        negate(mant, 4)
    dec = (mant[3] / 2147483648.0 + mant[2] / 8388608.0 +
           mant[1] / 32768.0 + mant[0] / 128.0)
    dec *= 2.0 ** iex
    if isg:
        dec = -dec
    return dec, 0
