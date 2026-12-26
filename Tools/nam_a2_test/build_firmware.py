"""Monta um firmware de TESTE, não oficial, da Ampero Mini com NAM A2-Lite no slot "Sound Clone 10".
Builds an UNOFFICIAL TEST firmware for the Ampero Mini with NAM A2-Lite in the "Sound Clone 10" AMP slot.

    python build_firmware.py <nam-a2-engine dir> [--namb capture.namb]

Needs arm-none-eabi-gcc (--gcc) and: pip install unicorn pyelftools capstone numpy scipy
No Keil build: it patches the effect package inside the official Tools/Bin/MainDSP.bin.
  1. The five SoundClone_AMP entries of the package are identical copies. Entries 56-58 are pointed
     at entry 55's copy, which frees 63,840 contiguous bytes.
  2. The freed space holds the NAM block: its code (copied by the DSP into the 32 KB AMP ITCM slot),
     and 32 KB further on, the capture and resampler tables, which the code reads from SDRAM in place.
  3. Entry 59 (Sound Clone 10) points at the block. Everything else in the firmware is unchanged.
Then it packs the official MCU image and factory resources with the patched DSP image (pack_usb.py),
checks that only the expected bytes changed, and runs the block taken from the patched image under
emulation.
"""
import argparse
import hashlib
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
from elftools.elf.elffile import ELFFile
from scipy import signal
from unicorn import UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_PROT_ALL, UC_PROT_EXEC, UC_PROT_READ, Uc, UcError
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
                               UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M7)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / "Tools")]
import pack_usb  # noqa: E402
import run  # noqa: E402

GROUPS = ("NR", "FX1", "FX2_DRV", "AMP", "IR_CAB", "EQ", "FX3_MOD", "DLY", "REVB")
AMP_SLOT, AMP_SLOT_SIZE = 0x00030000, 32 * 1024  # AMP_ROM in MainDSP/Project/Memory/memory_layout.h
AMP_DTCM, AMP_DTCM_SIZE = 0x2001B400, 6 * 1024  # AMP_RAM
AMP_SDRAM, AMP_SDRAM_SIZE = 0x81FC0000, 256 * 1024  # AMP_MEMORY
SDRAM_BASE = 0x80000000  # the effect package is the first thing in the DSP SDRAM image
FIRST_CLONE, TARGET = 55, 59  # AMP entries 55..59 = Sound Clone 6..10
STACK_TOP, STACK_SIZE = 0x20001000, 2 * 1024  # the DSP's whole stack (memory_layout.h)
OFFICIAL_PACKAGE = ROOT / "Tools" / "Output" / "Ampero_Mini_firmware_V2.2_20261130.bin"

LINKER_SCRIPT = """
ENTRY(block_header)
MEMORY {{
  ITCM (rx) : ORIGIN = 0x{slot:08X}, LENGTH = {slot_size}
  DTCM (rw) : ORIGIN = 0x{dtcm:08X}, LENGTH = {dtcm_size}
  SDRO (r)  : ORIGIN = 0x{data:08X}, LENGTH = {data_size}
  SDRW (rw) : ORIGIN = 0x{sdram:08X}, LENGTH = {sdram_size}
}}
SECTIONS {{
  .itcm : {{ KEEP(*(.header)) *(.text*) *(.rodata*) }} > ITCM
  .sdram_ro : {{ *(.sdram_ro*) }} > SDRO
  .data : {{ *(.data*) }} > DTCM
  .bss (NOLOAD) : {{ *(.bss*) *(COMMON) }} > DTCM
  .sdram_bss (NOLOAD) : {{ *(.sdram_bss*) }} > SDRW
  /DISCARD/ : {{ *(.ARM.exidx*) *(.ARM.extab*) *(.init_array*) *(.fini_array*) *(.comment) }}
}}
ASSERT(SIZEOF(.data) == 0, "initialised data is not supported: the Ampero loader only copies code and zeroes RAM")
ASSERT(block_header == ORIGIN(ITCM), "the effect header must open the slot")
"""


def parse_index(blob):
    """{group: (index_offset_in_blob, [(offset, size), ...])}, offsets relative to blob + 4 as the DSP uses them."""
    cur, index = 4, {}
    for name in GROUPS:
        count = struct.unpack_from("<I", blob, cur)[0]
        cur += 4
        index[name] = (cur, [struct.unpack_from("<II", blob, cur + 8 * i) for i in range(count)])
        cur += 8 * count
    if struct.unpack_from("<I", blob, cur)[0] != 0x3035504D:
        raise ValueError("effect package format tag not found")
    index["end"] = cur + 4
    return index


def blob_length(dsp, sd_off):
    # Same length as Components/Effects/ADSP_Algor.c: the end of the last REVB entry, which ends the package.
    blob = dsp[sd_off:]
    index = parse_index(blob)
    end = max(4 + off + size for name in GROUPS for off, size in index[name][1])
    if struct.unpack_from("<I", blob)[0] != sum(blob[4:end]) & 0xFFFFFFFF:
        raise ValueError("cannot locate the effect package: checksum does not match")
    return end


TONE_BANDS = ((120.0, "low"), (750.0, "peak"), (3000.0, "high"))  # Bass, Middle, Treble; knob 0..100 -> -12..+12 dB


def tone_coefs(band, knob):
    """RBJ cookbook biquad for one tone knob at 44.1 kHz; knob 50 is an exact pass-through."""
    if knob == 50:
        return (1.0, 0.0, 0.0, 0.0, 0.0)
    f0, kind = TONE_BANDS[band]
    a = 10 ** ((knob - 50) * 0.24 / 40)
    w = 2 * np.pi * f0 / run.FS44
    cw, sw = np.cos(w), np.sin(w)
    if kind == "peak":
        al = sw / (2 * 0.7)
        b, den = (1 + al * a, -2 * cw, 1 - al * a), (1 + al / a, -2 * cw, 1 - al / a)
    else:  # shelf, slope 1
        sq = np.sqrt(2 * a) * sw  # 2*sqrt(A)*alpha with alpha = sin(w)/2*sqrt(2)
        s = 1 if kind == "low" else -1
        b = (a * ((a + 1) - s * (a - 1) * cw + sq), s * 2 * a * ((a - 1) - s * (a + 1) * cw), a * ((a + 1) - s * (a - 1) * cw - sq))
        den = ((a + 1) + s * (a - 1) * cw + sq, -s * 2 * ((a - 1) + s * (a + 1) * cw), (a + 1) + s * (a - 1) * cw - sq)
    return tuple(v / den[0] for v in (*b, den[1], den[2]))


def build_block(engine, gcc, namb, data_vma, data_cap, taps):
    build = HERE / "build"
    build.mkdir(exist_ok=True)
    run.write_coefs(build / "resample_coefs.h", taps, 6.0, 19500.0)
    db = [10 ** ((k - 50) * 0.4 / 20) for k in range(101)]  # knob 0..100 -> -20..+20 dB
    tone = ",\n".join("{" + ",".join("{" + ",".join(f"{c:.9e}f" for c in tone_coefs(band, k)) + "}" for k in range(101)) + "}"
                      for band in range(3))
    (build / "block_gen.h").write_text(
        f'#define AMP_NAMB_PATH "{namb.as_posix()}"\n'
        "static const float block_db_table[101] = {" + ",".join(f"{v:.7e}f" for v in db) + "};\n"
        "/* Bass, Middle, Treble biquads per knob value: b0, b1, b2, a1, a2 (a0 = 1). Read once per block. */\n"
        f"static const float tone_table[3][101][5] __attribute__((section(\".sdram_ro\"))) = {{\n{tone}\n}};\n")
    (build / "amp_block.ld").write_text(LINKER_SCRIPT.format(
        slot=AMP_SLOT, slot_size=AMP_SLOT_SIZE, dtcm=AMP_DTCM, dtcm_size=AMP_DTCM_SIZE,
        data=data_vma, data_size=data_cap, sdram=AMP_SDRAM, sdram_size=AMP_SDRAM_SIZE))
    lite = engine / "engines" / "cortex-m7" / "a2lite"
    elf = build / "amp_block.elf"
    subprocess.run([
        gcc, "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-O2", "-ffast-math",
        "-std=c99", "-Wall", "-Wextra", "-ffunction-sections", "-fdata-sections", "-fstack-usage",
        '-DAMP_NAM_SLOW=__attribute__((section(".sdram_bss")))',
        f"-I{HERE}", f"-I{build}", f"-I{lite}", f"-I{engine / 'namb'}",
        str(HERE / "amp_block.c"), str(HERE / "amp_nam.c"), str(lite / "nam_a2lite.c"), str(engine / "namb" / "namb_reader.c"),
        "-nostartfiles", "-specs=nano.specs", "-Wl,--gc-sections", f"-Wl,-T,{build / 'amp_block.ld'}",
        f"-Wl,-Map,{build / 'amp_block.map'}", "-o", str(elf)], check=True, cwd=build)
    with open(elf, "rb") as f:
        e = ELFFile(f)
        sec = {s.name: s for s in e.iter_sections()}
        for s in e.iter_sections():
            if s["sh_flags"] & 2 and s["sh_size"] and s.name not in (".itcm", ".sdram_ro", ".data", ".bss", ".sdram_bss"):
                raise ValueError(f"unexpected section {s.name} in the block")
        code, data = sec[".itcm"].data(), sec[".sdram_ro"].data()
        assert sec[".itcm"]["sh_addr"] == AMP_SLOT and sec[".sdram_ro"]["sh_addr"] == data_vma
        sizes = {n: sec[n]["sh_size"] if n in sec else 0 for n in (".bss", ".sdram_bss")}
    stack = max(int(line.split()[1]) for su in build.glob("*.su") for line in su.read_text().splitlines())
    return code, data, sizes, stack


def patch_dsp(dsp, code, data, sd_off, plen):
    blob = bytearray(dsp[sd_off:sd_off + plen])
    index = parse_index(blob)
    table, amp = index["AMP"]
    clones = amp[FIRST_CLONE:TARGET + 1]
    if len({bytes(blob[4 + o:4 + o + s]) for o, s in clones}) != 1:
        raise ValueError("the Sound Clone AMP entries are not identical copies: unexpected firmware")
    if any(clones[i][0] + clones[i][1] != clones[i + 1][0] for i in range(len(clones) - 1)):
        raise ValueError("the Sound Clone AMP entries are not contiguous: unexpected firmware")
    free_start, free_end = clones[1][0], clones[-1][0] + clones[-1][1]
    if len(code) > AMP_SLOT_SIZE or AMP_SLOT_SIZE + len(data) > free_end - free_start:
        raise ValueError("block does not fit")
    for i in range(FIRST_CLONE + 1, TARGET):
        struct.pack_into("<II", blob, table + 8 * i, *clones[0])
    struct.pack_into("<II", blob, table + 8 * TARGET, free_start, len(code))
    region = bytearray(free_end - free_start)
    region[:len(code)] = code
    region[AMP_SLOT_SIZE:AMP_SLOT_SIZE + len(data)] = data
    blob[4 + free_start:4 + free_end] = region
    struct.pack_into("<I", blob, 0, sum(blob[4:]) & 0xFFFFFFFF)
    return dsp[:sd_off] + bytes(blob) + dsp[sd_off + plen:]


def free_region(dsp, sd_off, plen):
    amp = parse_index(dsp[sd_off:sd_off + plen])["AMP"][1]
    return amp[FIRST_CLONE + 1][0], amp[TARGET][0] + amp[TARGET][1]


def changed_ranges(a, b):
    diff = np.flatnonzero(np.frombuffer(a, np.uint8) != np.frombuffer(b, np.uint8))
    if not len(diff):
        return []
    breaks = np.flatnonzero(np.diff(diff) > 64)
    starts = np.concatenate([[diff[0]], diff[breaks + 1]])
    ends = np.concatenate([diff[breaks], [diff[-1]]]) + 1
    return list(zip(starts.tolist(), ends.tolist()))


def unpack(package):
    payload = package[pack_usb.USB_HEADER.size:]
    entries = pack_usb.SEGMENT_TABLE.unpack_from(payload)
    return [payload[entries[2 * i]:entries[2 * i] + entries[2 * i + 1]] for i in range(4)]


class Block:
    """Runs the AMP block taken from a DSP image the way the DSP does: AlgorBinCopy, then init and process."""
    TRAP, PARAMS, DATA = 0x7FF00, 0x20000000, 0x20000100

    def __init__(self, dsp, sd_off, plen, gcc):
        uc = self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
        for base, size in ((0, 0x80000), (0x20000000, 0x80000), (SDRAM_BASE, 32 << 20), (0xE000E000, 0x1000)):
            uc.mem_map(base, size)
        sdram = dsp[sd_off:]
        uc.mem_write(SDRAM_BASE, sdram)
        off, size = parse_index(sdram[:plen])["AMP"][1][TARGET]
        uc.mem_write(AMP_SLOT, bytes(AMP_SLOT_SIZE))  # AlgorBinCopy: clear the slot and its DTCM, copy the code
        uc.mem_write(AMP_DTCM, bytes(AMP_DTCM_SIZE))
        uc.mem_write(AMP_SLOT, sdram[4 + off:4 + off + size])
        self.name_ptr, self.init, self.process, tag, _ = struct.unpack("<5I", bytes(uc.mem_read(AMP_SLOT, 20)))
        assert tag == 0x5555AAAA
        uc.mem_write(self.TRAP, b"\xfe\xe7")  # b .
        stub = HERE / "build" / "fpu_on.bin"
        subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-nostdlib", "-Wl,-Ttext=0x7FE00", "-Wl,--entry=0x7FE00",
                        "-x", "assembler", "-", "-o", str(stub.with_suffix(".elf"))], check=True, text=True,
                       input=".syntax unified\n.thumb\nldr r0, =0xE000ED88\nldr r1, [r0]\norr r1, r1, #0xF00000\nstr r1, [r0]\ndsb\nisb\nbx lr\n.ltorg\n")
        subprocess.run([gcc.replace("gcc", "objcopy"), "-O", "binary", str(stub.with_suffix(".elf")), str(stub)], check=True)
        uc.mem_write(0x7FE00, stub.read_bytes())
        self.call(0x7FE00)
        # Any write outside the AMP DTCM, the AMP SDRAM and the stack page (where the test buffers also sit)
        # faults. Granularity is a 4 KB page: the AMP DTCM pages also cover 1 KB of the FX2 and NR RAM next to it.
        # (A write hook would be exact, but Unicorn computes wrong results with one installed.)
        uc.mem_protect(0, 0x80000, UC_PROT_READ | UC_PROT_EXEC)
        uc.mem_protect(0x20000000, 0x80000, UC_PROT_READ)
        uc.mem_protect(SDRAM_BASE, 32 << 20, UC_PROT_READ)
        for lo, hi in ((0x20000000, STACK_TOP), (AMP_DTCM, AMP_DTCM + AMP_DTCM_SIZE), (AMP_SDRAM, AMP_SDRAM + AMP_SDRAM_SIZE)):
            uc.mem_protect(lo & ~0xFFF, ((hi + 0xFFF) & ~0xFFF) - (lo & ~0xFFF), UC_PROT_ALL)
        uc.mem_write(STACK_TOP - STACK_SIZE, b"\xa5" * STACK_SIZE)
        self.set_params(knobs=(50, 50, 50, 50, 50), on=1)
        self.call(self.init, self.PARAMS, self.PARAMS + 0x80)

    def set_params(self, knobs, on):
        self.uc.mem_write(self.PARAMS, struct.pack("<15H", *knobs, *([0] * (15 - len(knobs)))))
        self.uc.mem_write(self.PARAMS + 0x40, bytes([0, on]))  # bypass type, module switch

    def call(self, fn, *args, stack_args=()):
        uc = self.uc
        sp = (STACK_TOP - 8 - 4 * len(stack_args)) & ~7  # AAPCS: 8-byte aligned, stacked arguments at sp
        uc.mem_write(sp, struct.pack(f"<{len(stack_args)}I", *stack_args))
        for reg, val in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            uc.reg_write(reg, val)
        uc.reg_write(UC_ARM_REG_SP, sp)
        uc.reg_write(UC_ARM_REG_LR, self.TRAP | 1)
        uc.emu_start(fn | 1, self.TRAP)

    def frame(self, interleaved):
        self.uc.mem_write(self.DATA, np.asarray(interleaved, "<f4").tobytes())
        p = self.PARAMS
        self.call(self.process, self.DATA, 128, p, p + 0x40, stack_args=(p + 0x41, p + 0x60, p + 0xA0))
        return np.frombuffer(bytes(self.uc.mem_read(self.DATA, 512)), "<f4").astype(float)

    def stack_used(self):
        low = bytes(self.uc.mem_read(STACK_TOP - STACK_SIZE, STACK_SIZE))
        return STACK_SIZE - (len(low) - len(low.lstrip(b"\xa5")))


def emulate_block(dsp, sd_off, plen, gcc, engine):
    blk = Block(dsp, sd_off, plen, gcc)
    print(f"[emu] header: name at 0x{blk.name_ptr:X}, init 0x{blk.init:X}, process 0x{blk.process:X}")
    raw = lambda n: np.fromfile(engine / "test" / n, "<f4").astype(float)
    x44 = signal.resample_poly(raw("golden_input.raw"), run.M, run.L)
    ref44 = signal.resample_poly(raw("golden_a2lite_output.raw"), run.M, run.L)
    n = len(x44) // 64 * 64
    x44, ref44 = x44[:n], ref44[:n]
    out = np.empty(n)
    for b in range(n // 64):
        fr = np.empty(128)
        fr[0::2] = x44[64 * b:64 * b + 64] * 2.7548604
        fr[1::2] = -123.0  # the right lane must be ignored
        try:
            y = blk.frame(fr)
        except UcError as err:
            sys.exit(f"FAIL: block {b}: {err} (a write outside its memory?)")
        if not np.array_equal(y[0::2], y[1::2]):
            sys.exit("FAIL: left and right outputs differ")
        out[64 * b:64 * b + 64] = y[0::2] / 2.7548604
    d = run.best_lag(out, ref44)
    skip = run.FS44 // 10
    e = run.esr(out[d:][skip:], ref44[:n - d][skip:])
    print(f"[emu] Sound Clone 10 from the patched image: ESR {e:.2e} vs NeuralAmpModelerCore, latency {d} samples")
    if e > 1e-4:
        sys.exit("FAIL: the block's output does not match the reference")

    # Tone stack: Bass, Middle, Treble away from 50 must equal the knob-50 output run through the table's biquads.
    knobs = (50, 50, 100, 0, 75)
    tone = Block(dsp, sd_off, plen, gcc)
    tone.set_params(knobs=knobs, on=1)
    toned = np.concatenate([tone.frame(np.repeat(x44[64 * b:64 * b + 64] * 2.7548604, 2))[0::2] / 2.7548604
                            for b in range(n // 64)])
    want = out
    for band in range(3):
        c = tone_coefs(band, knobs[2 + band])
        want = signal.lfilter(c[:3], (1.0, *c[3:]), want)
    e = run.esr(toned[skip:], want[skip:])
    gains = [20 * np.log10(abs(signal.freqz(c[:3], (1.0, *c[3:]), [f], fs=run.FS44)[1][0]))
             for c, f in ((tone_coefs(0, 100), 30.0), (tone_coefs(1, 0), 750.0), (tone_coefs(2, 75), 15000.0))]
    print(f"[emu] tone stack Bass 100 / Middle 0 / Treble 75: ESR {e:.2e} vs scipy; "
          f"{gains[0]:+.1f} dB at 30 Hz, {gains[1]:+.1f} dB at 750 Hz, {gains[2]:+.1f} dB at 15 kHz")
    if e > 1e-4 or abs(gains[0] - 12) > 0.5 or abs(gains[1] + 12) > 0.1 or abs(gains[2] - 6) > 0.5:
        sys.exit("FAIL: the tone stack does not do what the table says")

    blk.set_params(knobs=(50, 50), on=0)
    fr = np.arange(128, dtype=float)
    if not np.array_equal(blk.frame(fr), fr):
        sys.exit("FAIL: switched off, the block changed the audio")
    print(f"[emu] switched off: audio untouched; writes stayed inside AMP DTCM, AMP SDRAM, the stack and the buffer; "
          f"stack used {blk.stack_used()} of {STACK_SIZE} bytes")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("engine", type=Path, help="nam-a2-engine checkout (github.com/tone-3000/nam-a2-engine)")
    ap.add_argument("--namb", type=Path, help="A2-Lite capture (.namb); default: the engine's example capture")
    ap.add_argument("--gcc", default="arm-none-eabi-gcc")
    ap.add_argument("--taps", type=int, default=12)
    args = ap.parse_args()
    namb = (args.namb or args.engine / "weights" / "a2lite.namb").resolve()

    official = pack_usb.BIN_DIR / "MainDSP.bin"
    dsp = official.read_bytes()
    romlen = struct.unpack_from("<7I", dsp)[1]
    sd_off = pack_usb.APP_HEADER.size + romlen
    plen = blob_length(dsp, sd_off)
    free_start, free_end = free_region(dsp, sd_off, plen)
    data_vma = SDRAM_BASE + 4 + free_start + AMP_SLOT_SIZE
    code, data, sizes, stack = build_block(args.engine, args.gcc, namb, data_vma, free_end - free_start - AMP_SLOT_SIZE, args.taps)
    print(f"[block] code {len(code):,} of {AMP_SLOT_SIZE:,} B (ITCM), DTCM {sizes['.bss']:,} of {AMP_DTCM_SIZE:,} B, "
          f"SDRAM state {sizes['.sdram_bss']:,} of {AMP_SDRAM_SIZE:,} B, capture+tables {len(data):,} B, "
          f"largest stack frame {stack} B")
    if sizes[".bss"] > AMP_DTCM_SIZE:
        sys.exit("FAIL: DTCM overflow")

    patched = patch_dsp(dsp, code, data, sd_off, plen)
    for lo, hi in changed_ranges(dsp, patched):
        print(f"[diff] MainDSP.bin bytes 0x{lo:06X}..0x{hi:06X} changed ({hi - lo:,} B)")
    index_end = sd_off + parse_index(dsp[sd_off:sd_off + plen])["end"]
    allowed = [(sd_off, index_end), (sd_off + 4 + free_start, sd_off + 4 + free_end)]  # checksum + index, freed region
    if not all(any(a <= lo and hi <= b for a, b in allowed) for lo, hi in changed_ranges(dsp, patched)):
        sys.exit("FAIL: bytes outside the package checksum, index and freed region changed")

    emulate_block(patched, sd_off, plen, args.gcc, args.engine)

    official_package = OFFICIAL_PACKAGE.read_bytes()
    mcu, ir, bank = (pack_usb.BIN_DIR / n for n in ("MainMCU.bin", "SysWavIR.bin", "SysBank.bin"))
    package = pack_usb.build_package(pack_usb.parse_version("V2.2"), (mcu.read_bytes(), patched, ir.read_bytes(), bank.read_bytes()))
    old, new = unpack(official_package), unpack(package)
    assert old[0] == new[0] and old[2] == new[2] and old[3] == new[3], "MCU image or factory resources changed"
    assert len(old[1]) == len(new[1]) and new[1].startswith(patched), "DSP segment layout changed"
    out = HERE / "out" / "Ampero_Mini_V2.2_NAM-A2-Lite_TESTE_NAO_OFICIAL.bin"
    out.parent.mkdir(exist_ok=True)
    out.write_bytes(package)
    print(f"[ok] {out} ({len(package):,} B), SHA-256 {hashlib.sha256(package).hexdigest()}")
    print("[ok] vs the official V2.2 package: MCU image, IR and preset bank identical; DSP changed only in the effect package")


if __name__ == "__main__":
    main()
