"""Estima o custo extra da SDRAM para o bloco NAM: simula a cache de dados do RT1052 com os acessos reais.
Estimates the SDRAM cost of the NAM block by running its real memory accesses through a model of the
RT1052 data cache (32 KB, 4-way, 32-byte lines, write-back, write-allocate; DTCM is not cached).

    python cache_estimate.py <nam-a2-engine dir> --gcc <arm-none-eabi-gcc>   (after build_firmware.py)

The NAM's access pattern does not depend on the audio, so tracing with Unicorn hooks is fine here even
though Unicorn's arithmetic is unreliable with hooks installed.
"""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np
from elftools.elf.elffile import ELFFile
from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_MEM_WRITE

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import build_firmware as bf  # noqa: E402
import pack_usb  # noqa: E402

SETS, WAYS, LINE = 256, 4, 32  # 32 KB
BUDGET = 64 / 44100 * 600e6  # cycles per 64-sample block at 600 MHz
BASE_CYCLES = 4730 * 64  # run.py: instruction count scaled by the Daisy measurement (memory as fast as there)


class Cache:
    def __init__(self):
        self.sets = [[] for _ in range(SETS)]  # each: list of [tag, dirty], most recent last
        self.misses = self.writebacks = self.accesses = 0

    def access(self, addr, size, write):
        for line in range(addr // LINE, (addr + size - 1) // LINE + 1):
            self.accesses += 1
            ways = self.sets[line % SETS]
            tag = line // SETS
            for i, w in enumerate(ways):
                if w[0] == tag:
                    ways.append(ways.pop(i))
                    w[1] |= write
                    break
            else:
                self.misses += 1
                if len(ways) == WAYS and ways.pop(0)[1]:
                    self.writebacks += 1
                ways.append([tag, write])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("engine", type=Path)
    ap.add_argument("--gcc", default="arm-none-eabi-gcc")
    args = ap.parse_args()
    with open(HERE / "build" / "amp_block.elf", "rb") as f:
        e = ELFFile(f)
        code, data = e.get_section_by_name(".itcm").data(), e.get_section_by_name(".sdram_ro").data()
    dsp = (pack_usb.BIN_DIR / "MainDSP.bin").read_bytes()
    sd_off = pack_usb.APP_HEADER.size + struct.unpack_from("<7I", dsp)[1]
    plen = bf.blob_length(dsp, sd_off)
    blk = bf.Block(bf.patch_dsp(dsp, code, data, sd_off, plen), sd_off, plen, args.gcc)

    cache = Cache()
    blk.uc.hook_add(UC_HOOK_MEM_READ | UC_HOOK_MEM_WRITE,
                    lambda _u, access, addr, size, _v, _d: cache.access(addr, size, access == UC_MEM_WRITE),
                    begin=bf.SDRAM_BASE, end=bf.SDRAM_BASE + (32 << 20) - 1)
    rng = np.random.default_rng(1)
    warm, measured = 30, 20
    for b in range(warm + measured):
        if b == warm:
            cache.misses = cache.writebacks = cache.accesses = 0
        fr = np.zeros(128)
        fr[0::2] = rng.standard_normal(64) * 0.3
        blk.frame(fr)
    miss = cache.misses / measured
    wb = cache.writebacks / measured
    print(f"per 64-sample block: {cache.accesses / measured:,.0f} SDRAM line accesses, {miss:,.0f} misses "
          f"({100 * cache.misses / cache.accesses:.1f}%), {wb:,.0f} dirty write-backs")
    print(f"budget per block at 600 MHz: {BUDGET:,.0f} cycles; NAM with fast memory: about {BASE_CYCLES:,.0f} "
          f"({100 * BASE_CYCLES / BUDGET:.0f}%)")
    for penalty in (80, 120, 160):
        total = BASE_CYCLES + (miss + wb / 2) * penalty  # write-backs are buffered: count them as half a miss
        print(f"  miss penalty {penalty:3d} cycles: about {total:,.0f} cycles = {100 * total / BUDGET:.0f}% of the DSP")


if __name__ == "__main__":
    main()
