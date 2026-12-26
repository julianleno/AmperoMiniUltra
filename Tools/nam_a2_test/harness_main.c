/* Emulator harness: run.py writes emu_cfg and emu_in, runs the ELF and reads emu_out.
 * mode 1: the engine alone in blocks of 64. mode 2: amp_nam_process (44.1 kHz wrapper).
 * Writes to EMU_MARK tell run.py where to start (1) and stop (2) counting instructions. */
#include <stdint.h>

#include "amp_nam.h"

#define EMU_MARK (*(volatile uint32_t*)0x40000004)

__asm__(".section .rodata.emu_namb,\"a\",%progbits\n.balign 4\nemu_namb:\n"
        ".incbin \"" EMU_NAMB "\"\nemu_namb_end:\n.previous\n");
extern const uint8_t emu_namb[], emu_namb_end[];

#define EMU_MAX_SAMPLES 96000

volatile struct {
    uint32_t mode;
    uint32_t n;
    uint32_t measure_from; /* first block counted */
    int32_t status;
    int32_t fifo_min, fifo_max;
} emu_cfg;
float emu_in[EMU_MAX_SAMPLES];
float emu_out[EMU_MAX_SAMPLES];

int main(void)
{
    if (emu_cfg.n > EMU_MAX_SAMPLES || amp_nam_load(emu_namb, (uint32_t)(emu_namb_end - emu_namb)) != 0) {
        emu_cfg.status = -1;
        return 0;
    }
    for (uint32_t s = 0, b = 0; s + AMP_NAM_BLOCK <= emu_cfg.n; s += AMP_NAM_BLOCK, b++) {
        if (b == emu_cfg.measure_from)
            EMU_MARK = 1;
        if (emu_cfg.mode == 1)
            amp_nam_engine_only(&emu_in[s], &emu_out[s], AMP_NAM_BLOCK);
        else
            amp_nam_process(&emu_in[s], &emu_out[s]);
    }
    EMU_MARK = 2;
    emu_cfg.fifo_min = amp_nam_fifo_min;
    emu_cfg.fifo_max = amp_nam_fifo_max;
    emu_cfg.status = 0;
    return 0;
}
