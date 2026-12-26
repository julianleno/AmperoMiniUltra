/*
 * Bloco AMP "NAM A2-Lite" no formato de efeito da Ampero Mini (ocupa o slot Sound Clone 10).
 * "NAM A2-Lite" AMP block in the Ampero Mini effect format (takes the Sound Clone 10 slot).
 *
 * Same contract as the factory SoundClone_AMP block (checked by disassembly):
 *   - data: AUDIO_FRAME_LEN = 128 floats, 64 interleaved stereo frames, 1.0 = 1/3045000 of a 24-bit sample;
 *   - the amp reads the left lane and writes its output to both lanes;
 *   - switched off (*moduleSwitch == 0) it leaves the audio untouched.
 * Knobs (0..100, default 50): knob[0] Gain = input trim, knob[1] VOL = output level, both +-20 dB;
 * knob[2..4] Bass, Middle, Treble = post-amp tone stack, +-12 dB (shelf 120 Hz, peak 750 Hz, shelf 3 kHz).
 */
#include <stdint.h>

#include "amp_nam.h"
#include "block_gen.h" /* AMP_NAMB_PATH, block_db_table[101], tone_table[3][101][5] */

#define FRAME 128
#define FULL_SCALE 2.7548604f /* float value of codec full scale: 2^23 / 3045000 */
#define FPSCR_FZ_DN ((1u << 24) | (1u << 25))

typedef void (*init_t)(volatile uint16_t*, uint16_t*);
typedef void (*proc_t)(float*, uint16_t, volatile uint16_t*, uint8_t*, uint8_t*, uint16_t*, uint16_t*);

/* The capture lives in SDRAM, next to this block inside the effect package. */
__asm__(".section .sdram_ro,\"a\",%progbits\n.balign 4\namp_namb:\n"
        ".incbin \"" AMP_NAMB_PATH "\"\namp_namb_end:\n.previous\n");
extern const uint8_t amp_namb[], amp_namb_end[];

static float in[AMP_NAM_BLOCK], out[AMP_NAM_BLOCK];
static float gain_in, gain_out;
static int loaded, running;
static float tone_z[3][4]; /* per band: x[n-1], x[n-2], y[n-1], y[n-2] */

static float target_in(volatile uint16_t* knob) { return block_db_table[knob[0] > 100 ? 100 : knob[0]] / FULL_SCALE; }
static float target_out(volatile uint16_t* knob) { return block_db_table[knob[1] > 100 ? 100 : knob[1]] * FULL_SCALE; }

static void tone_stack(float* x, volatile uint16_t* knob)
{
    for (int b = 0; b < 3; b++) {
        const uint16_t k = knob[2 + b];
        const float* c = tone_table[b][k > 100 ? 100 : k];
        float* z = tone_z[b];
        const float b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
        float x1 = z[0], x2 = z[1], y1 = z[2], y2 = z[3];
        for (int i = 0; i < AMP_NAM_BLOCK; i++) { /* direct form I: copes best with coefficients changing while it runs */
            const float y = b0 * x[i] + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1, x1 = x[i], y2 = y1, y1 = y;
            x[i] = y;
        }
        z[0] = x1, z[1] = x2, z[2] = y1, z[3] = y2;
    }
}

static void block_init(volatile uint16_t* knob, uint16_t* clone_data)
{
    (void)clone_data; /* the factory slot gets the stored clone here; this test block ignores it */
    loaded = amp_nam_load(amp_namb, (uint32_t)(amp_namb_end - amp_namb)) == 0;
    running = 1;
    gain_in = target_in(knob);
    gain_out = target_out(knob);
}

static void block_process(float* data, uint16_t frame_size, volatile uint16_t* knob, uint8_t* bypass_type,
                          uint8_t* module_switch, uint16_t* tap_tempo, uint16_t* ext_param)
{
    (void)bypass_type;
    (void)tap_tempo;
    (void)ext_param;
    if (frame_size != FRAME || !loaded || !*module_switch) {
        running = 0;
        return;
    }
    if (!running) { /* switched back on: drop the stale signal history */
        loaded = amp_nam_load(amp_namb, (uint32_t)(amp_namb_end - amp_namb)) == 0;
        for (int b = 0; b < 3; b++)
            tone_z[b][0] = tone_z[b][1] = tone_z[b][2] = tone_z[b][3] = 0.f;
    }
    running = 1;

    uint32_t fpscr = __builtin_arm_get_fpscr();
    __builtin_arm_set_fpscr(fpscr | FPSCR_FZ_DN); /* denormals are slow on the M7 FPU */

    float gi = gain_in, go = gain_out;
    const float dgi = (target_in(knob) - gi) * (1.f / AMP_NAM_BLOCK);
    const float dgo = (target_out(knob) - go) * (1.f / AMP_NAM_BLOCK);
    for (int i = 0; i < AMP_NAM_BLOCK; i++, gi += dgi)
        in[i] = data[2 * i] * gi;
    amp_nam_process(in, out);
    tone_stack(out, knob);
    for (int i = 0; i < AMP_NAM_BLOCK; i++, go += dgo)
        data[2 * i] = data[2 * i + 1] = out[i] * go;
    gain_in = gi;
    gain_out = go;

    __builtin_arm_set_fpscr(fpscr);
}

/* The effect header the DSP reads at the start of the slot: name, init, process, tag, next. */
struct block_header {
    const char* name;
    init_t init;
    proc_t process;
    uint32_t tag;
    const void* next;
};
__attribute__((section(".header"), used)) const struct block_header block_header = {
    "NAM A2-Lite", block_init, block_process, 0x5555AAAAu, 0,
};
