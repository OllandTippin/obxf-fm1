/*
 * obxf_dsp.h — Stage 1 (v0.1) 6-Voice OB-Xf-inspired DSP Core for .rfm1 (wasm3)
 * License: GPL-3.0-or-later (compatible with surge-synthesizer/OB-Xf)
 */
#ifndef OBXF_DSP_H
#define OBXF_DSP_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define OBXF_SR            44100.0f
#define OBXF_INV_SR        (1.0f / 44100.0f)
#define OBXF_NUM_VOICES    6
#define OBXF_CTRL_BLOCK    32
#define OBXF_INV_CTRL      (1.0f / 32.0f)
#define OBXF_STEAL_SAMPLES 88.0f   /* ~2 ms click-free micro-fade */

typedef enum {
    OBXF_P_CUTOFF = 0,     /* Page 1: Enc 1 */
    OBXF_P_RESO,           /* Page 1: Enc 2 */
    OBXF_P_ENV_AMT,        /* Page 1: Enc 3 */
    OBXF_P_RELEASE,        /* Page 1: Enc 4 */
    OBXF_P_DETUNE,         /* Page 2: Enc 1 (Osc 2 fine detune) */
    OBXF_P_PW,             /* Page 2: Enc 2 (Pulse width) */
    OBXF_P_OSC_MIX,        /* Page 2: Enc 3 (Osc 1 <-> Osc 2 balance) */
    OBXF_P_FILT_MODE,      /* Page 2: Enc 4 (0..0.5 = 2-pole, 0.5..1 = 4-pole) */
    OBXF_P_COUNT
} obxf_param_t;

typedef enum {
    ENV_IDLE = 0,
    ENV_ATTACK,
    ENV_DECAY,
    ENV_SUSTAIN,
    ENV_RELEASE
} obxf_env_stage_t;

typedef struct {
    obxf_env_stage_t stage;
    float value;
    float attack_inc;
    float decay_mul;
    float sustain;
    float release_mul;
} obxf_env_t;

typedef struct {
    uint8_t active;
    uint8_t note;
    uint8_t stealing;
    uint8_t pending_note;
    float   velocity;
    float   pending_vel;
    float   steal_gain;
    uint32_t age;

    float   pressure;      /* Unified Poly-AT / Channel Pressure (0..1) */
    float   pressure_sm;   /* Smoothed for BLE-MIDI de-jitter */

    float   phase1;
    float   phase2;
    float   pan_l;
    float   pan_r;

    /* 2-pole SVF / cascaded 4-pole states */
    float   ic1eq, ic2eq;
    float   ic3eq, ic4eq;

    /* Control-rate ramped parameters (anti-zipper) */
    float   g_cur, g_inc;
    float   amp_cur, amp_inc;

    obxf_env_t amp_env;
    obxf_env_t flt_env;
} obxf_voice_t;

typedef struct {
    obxf_voice_t voices[OBXF_NUM_VOICES];
    float        params[OBXF_P_COUNT];
    float        pitch_bend;     /* -1..+1 (+/- 2 semitones in v0.1) */
    float        pitch_bend_sm;
    float        master_gain;
    uint32_t     voice_age_ctr;
    uint32_t     rng_state;
    int          ctrl_countdown;

    /* Master DC blocker state */
    float        dc_x1_l, dc_y1_l;
    float        dc_x1_r, dc_y1_r;

    /* Precomputed MIDI note -> Hz LUT */
    float        midi_hz[128];
} obxf_synth_t;

/* --- Fast wasm3-friendly math helpers --- */

static inline uint32_t obxf_rand_u32(uint32_t *s) {
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

/* Uniform float in [-1, 1] */
static inline float obxf_rand_bipolar(uint32_t *s) {
    return ((float)(int32_t)obxf_rand_u32(s)) * 4.65661287e-10f;
}

/* Clamped Pade tanh approximation: bounded [-1, 1], zero NaN/foldback */
static inline float obxf_fast_tanh(float x) {
    if (x < -3.0f) return -1.0f;
    if (x >  3.0f) return  1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* Fast tan(x) for x in [0, 1.35] rad (~0..18.9 kHz at 44.1 kHz) */
static inline float obxf_fast_tan(float x) {
    if (x > 1.32f) x = 1.32f;
    if (x < 0.001f) x = 0.001f;
    float x2 = x * x;
    return x * (15.0f - x2) / (15.0f - 6.0f * x2);
}

/* 2nd-order PolyBLEP residual */
static inline float obxf_poly_blep(float t, float dt) {
    if (t < dt) {
        t /= dt;
        return t + t - t * t - 1.0f;
    } else if (t > 1.0f - dt) {
        t = (t - 1.0f) / dt;
        return t * t + t + t + 1.0f;
    }
    return 0.0f;
}

/* Flush denormals to zero */
static inline float obxf_ftz(float x) {
    return (x > -1e-18f && x < 1e-18f) ? 0.0f : x;
}

static inline float obxf_clamp(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Control-rate envelope step (called once every OBXF_CTRL_BLOCK samples) */
static inline float obxf_env_step(obxf_env_t *e) {
    switch (e->stage) {
        case ENV_ATTACK:
            e->value += e->attack_inc;
            if (e->value >= 1.0f) {
                e->value = 1.0f;
                e->stage = ENV_DECAY;
            }
            break;
        case ENV_DECAY:
            e->value = e->sustain + (e->value - e->sustain) * e->decay_mul;
            if (e->value <= e->sustain + 0.0005f) {
                e->value = e->sustain;
                e->stage = ENV_SUSTAIN;
            }
            break;
        case ENV_SUSTAIN:
            e->value = e->sustain;
            break;
        case ENV_RELEASE:
            e->value *= e->release_mul;
            if (e->value < 0.0004f) {
                e->value = 0.0f;
                e->stage = ENV_IDLE;
            }
            break;
        default:
            e->value = 0.0f;
            break;
    }
    return e->value;
}

static inline void obxf_env_set_times(obxf_env_t *e, float atk_s, float dec_s, float sus, float rel_s) {
    float ctrl_sr = OBXF_SR * OBXF_INV_CTRL;
    float atk_steps = atk_s * ctrl_sr;
    if (atk_steps < 1.0f) atk_steps = 1.0f;
    e->attack_inc  = 1.0f / atk_steps;
    e->decay_mul   = expf(-5.0f / (dec_s * ctrl_sr + 1.0f));
    e->sustain     = sus;
    e->release_mul = expf(-6.0f / (rel_s * ctrl_sr + 1.0f));
}

static inline void obxf_init(obxf_synth_t *s) {
    /* Zero everything */
    uint8_t *p = (uint8_t *)s;
    for (size_t i = 0; i < sizeof(*s); ++i) p[i] = 0;

    s->rng_state   = 0x2468ACE1u;
    s->master_gain = 0.85f;

    /* Classic warm OB-X brass/pad starting patch */
    s->params[OBXF_P_CUTOFF]    = 0.58f;
    s->params[OBXF_P_RESO]      = 0.28f;
    s->params[OBXF_P_ENV_AMT]   = 0.48f;
    s->params[OBXF_P_RELEASE]   = 0.35f;
    s->params[OBXF_P_DETUNE]    = 0.22f;
    s->params[OBXF_P_PW]        = 0.35f;
    s->params[OBXF_P_OSC_MIX]   = 0.50f;
    s->params[OBXF_P_FILT_MODE] = 0.20f; /* 2-pole OB-X mode */

    /* Precompute MIDI note -> Hz table once at init */
    for (int n = 0; n < 128; ++n) {
        s->midi_hz[n] = 440.0f * powf(2.0f, ((float)(n - 69)) / 12.0f);
    }

    /* Fixed Oberheim-style voice panning spread across the 6 voices */
    static const float pan_table[OBXF_NUM_VOICES] = {
        -0.55f, 0.55f, -0.32f, 0.32f, -0.15f, 0.15f
    };
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        float pan = pan_table[i];
        s->voices[i].pan_l = sqrtf(0.5f * (1.0f - pan));
        s->voices[i].pan_r = sqrtf(0.5f * (1.0f + pan));
        s->voices[i].steal_gain = 1.0f;
    }
}

static inline void obxf_start_voice(obxf_synth_t *s, obxf_voice_t *v, uint8_t note, float vel) {
    v->active      = 1;
    v->stealing    = 0;
    v->steal_gain  = 1.0f;
    v->note        = note;
    v->velocity    = vel;
    v->pressure    = 0.0f;
    v->pressure_sm = 0.0f;
    v->age         = ++s->voice_age_ctr;

    /* Reset filter integrators cleanly on fresh voice start */
    v->ic1eq = v->ic2eq = v->ic3eq = v->ic4eq = 0.0f;

    float rel = 0.04f + s->params[OBXF_P_RELEASE] * s->params[OBXF_P_RELEASE] * 3.2f;
    obxf_env_set_times(&v->amp_env, 0.008f, 0.35f, 0.78f, rel);
    obxf_env_set_times(&v->flt_env, 0.015f, 0.55f, 0.35f, rel * 0.85f);

    v->amp_env.stage = ENV_ATTACK;
    v->flt_env.stage = ENV_ATTACK;
}

static inline void obxf_note_on(obxf_synth_t *s, uint8_t note, uint8_t velocity) {
    if (velocity == 0) {
        for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
            if (s->voices[i].active && s->voices[i].note == note) {
                s->voices[i].amp_env.stage = ENV_RELEASE;
                s->voices[i].flt_env.stage = ENV_RELEASE;
            }
        }
        return;
    }

    float vel = (float)velocity * (1.0f / 127.0f);

    /* 1. Retrigger same note if already playing */
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        if (s->voices[i].active && s->voices[i].note == note) {
            obxf_start_voice(s, &s->voices[i], note, vel);
            return;
        }
    }

    /* 2. Find an idle voice */
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        if (!s->voices[i].active) {
            obxf_start_voice(s, &s->voices[i], note, vel);
            return;
        }
    }

    /* 3. Smart steal: prefer releasing voice, otherwise oldest voice, with 2 ms micro-fade */
    int victim = 0;
    uint32_t oldest = 0xFFFFFFFFu;
    int found_rel = 0;
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        int is_rel = (s->voices[i].amp_env.stage == ENV_RELEASE);
        if (is_rel && !found_rel) {
            found_rel = 1;
            victim = i;
            oldest = s->voices[i].age;
        } else if (is_rel == found_rel && s->voices[i].age < oldest) {
            victim = i;
            oldest = s->voices[i].age;
        }
    }
    obxf_voice_t *v = &s->voices[victim];
    v->stealing     = 1;
    v->pending_note = note;
    v->pending_vel  = vel;
}

static inline void obxf_note_off(obxf_synth_t *s, uint8_t note) {
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        if (s->voices[i].active && s->voices[i].note == note) {
            s->voices[i].amp_env.stage = ENV_RELEASE;
            s->voices[i].flt_env.stage = ENV_RELEASE;
        }
    }
}

static inline void obxf_pitch_bend(obxf_synth_t *s, float bend_norm) {
    s->pitch_bend = obxf_clamp(bend_norm, -1.0f, 1.0f);
}

static inline void obxf_poly_aftertouch(obxf_synth_t *s, uint8_t note, float pressure) {
    float p = obxf_clamp(pressure, 0.0f, 1.0f);
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        if (s->voices[i].active && s->voices[i].note == note) {
            s->voices[i].pressure = p;
        }
    }
}

static inline void obxf_channel_pressure(obxf_synth_t *s, float pressure) {
    float p = obxf_clamp(pressure, 0.0f, 1.0f);
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        if (s->voices[i].active && s->voices[i].amp_env.stage != ENV_RELEASE) {
            s->voices[i].pressure = p;
        }
    }
}

static inline void obxf_set_param(obxf_synth_t *s, obxf_param_t p, float v) {
    if (p < OBXF_P_COUNT) s->params[p] = obxf_clamp(v, 0.0f, 1.0f);
}

static inline uint8_t obxf_active_voice_mask(const obxf_synth_t *s) {
    uint8_t mask = 0;
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        if (s->voices[i].active) mask |= (uint8_t)(1u << i);
    }
    return mask;
}

/* Control-rate update (every 32 samples) */
static inline void obxf_update_control(obxf_synth_t *s) {
    s->pitch_bend_sm += (s->pitch_bend - s->pitch_bend_sm) * 0.25f;

    float rel = 0.04f + s->params[OBXF_P_RELEASE] * s->params[OBXF_P_RELEASE] * 3.2f;
    float base_cut = 40.0f * powf(360.0f, s->params[OBXF_P_CUTOFF]); /* 40 Hz .. 14.4 kHz */
    float env_amt  = s->params[OBXF_P_ENV_AMT];

    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        obxf_voice_t *v = &s->voices[i];
        if (!v->active) continue;

        /* Update release time live so encoder turns respond immediately */
        float ctrl_sr = OBXF_SR * OBXF_INV_CTRL;
        v->amp_env.release_mul = expf(-6.0f / (rel * ctrl_sr + 1.0f));
        v->flt_env.release_mul = expf(-6.0f / (rel * 0.85f * ctrl_sr + 1.0f));

        /* BLE-MIDI de-jitter smoother (~4 ms time constant at control rate) */
        v->pressure_sm += (v->pressure - v->pressure_sm) * 0.18f;

        float a_next = obxf_env_step(&v->amp_env);
        float f_next = obxf_env_step(&v->flt_env);

        if (v->amp_env.stage == ENV_IDLE && !v->stealing) {
            v->active = 0;
            v->amp_cur = 0.0f;
            v->amp_inc = 0.0f;
            continue;
        }

        /* Linearly ramp amp across the next 32 samples */
        float target_amp = a_next * (0.35f + 0.65f * v->velocity);
        v->amp_inc = (target_amp - v->amp_cur) * OBXF_INV_CTRL;

        /* Cutoff modulation: Env + Velocity + Aftertouch + subtle keytrack */
        float key_trk = 1.0f + ((float)((int)v->note - 60)) * 0.012f;
        float mod_oct = f_next * env_amt * 4.5f + v->pressure_sm * 2.5f;
        float fc = base_cut * key_trk * (1.0f + mod_oct * 1.4f + mod_oct * mod_oct * 0.35f);
        fc = obxf_clamp(fc, 30.0f, 17500.0f);

        float g_target = obxf_fast_tan(3.14159265f * fc * OBXF_INV_SR);
        v->g_inc = (g_target - v->g_cur) * OBXF_INV_CTRL;
    }
}

/* Render stereo interleaved int16 audio at 44.1 kHz (arbitrary frame counts supported) */
static inline void obxf_render_i16(obxf_synth_t *s, int16_t *out, int frames) {
    const float reso_k    = 2.0f - s->params[OBXF_P_RESO] * 1.88f; /* 2.0 (flat) -> 0.12 (high Q) */
    const float detune    = 1.0f + s->params[OBXF_P_DETUNE] * 0.022f; /* up to ~38 cents */
    const float pw        = 0.12f + s->params[OBXF_P_PW] * 0.76f;
    const float osc2_mix  = s->params[OBXF_P_OSC_MIX];
    const float osc1_mix  = 1.0f - osc2_mix * 0.5f;
    const int   four_pole = (s->params[OBXF_P_FILT_MODE] >= 0.5f);

    for (int n = 0; n < frames; ++n) {
        if (s->ctrl_countdown <= 0) {
            obxf_update_control(s);
            s->ctrl_countdown = OBXF_CTRL_BLOCK;
        }
        s->ctrl_countdown--;

        /* Pitch bend (+/- 2 semitones in v0.1) */
        float bend_mul = 1.0f + s->pitch_bend_sm * 0.122462f;

        float sum_l = 0.0f;
        float sum_r = 0.0f;

        for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
            obxf_voice_t *v = &s->voices[i];
            if (!v->active) continue;

            /* Handle 2 ms click-free voice stealing micro-fade */
            if (v->stealing) {
                v->steal_gain -= (1.0f / OBXF_STEAL_SAMPLES);
                if (v->steal_gain <= 0.0f) {
                    obxf_start_voice(s, v, v->pending_note, v->pending_vel);
                }
            }

            float f1 = s->midi_hz[v->note] * bend_mul;
            float dt1 = f1 * OBXF_INV_SR;
            float dt2 = dt1 * detune;
            if (dt1 > 0.45f) dt1 = 0.45f;
            if (dt2 > 0.45f) dt2 = 0.45f;

            /* Osc 1: PolyBLEP Sawtooth */
            v->phase1 += dt1;
            if (v->phase1 >= 1.0f) v->phase1 -= 1.0f;
            float osc1 = (2.0f * v->phase1 - 1.0f) - obxf_poly_blep(v->phase1, dt1);

            /* Osc 2: PolyBLEP Variable Pulse */
            v->phase2 += dt2;
            if (v->phase2 >= 1.0f) v->phase2 -= 1.0f;
            float osc2 = (v->phase2 < pw ? 1.0f : -1.0f);
            osc2 += obxf_poly_blep(v->phase2, dt2);
            float p2_pw = v->phase2 - pw;
            if (p2_pw < 0.0f) p2_pw += 1.0f;
            osc2 -= obxf_poly_blep(p2_pw, dt2);

            float sig = (osc1 * osc1_mix + osc2 * osc2_mix) * 0.42f;

            /* Ramped filter cutoff */
            v->g_cur += v->g_inc;
            float g = v->g_cur;

            /* Stage 1: ZDF 2-pole SVF with OB-style nonlinear saturation */
            float a1 = 1.0f / (1.0f + g * (g + reso_k));
            float a2 = g * a1;
            float a3 = g * a2;

            float v3 = sig - v->ic2eq;
            float v1 = a1 * v->ic1eq + a2 * v3;
            float v2 = v->ic2eq + a2 * v->ic1eq + a3 * v3;

            v->ic1eq = obxf_ftz(obxf_fast_tanh(2.0f * v1 - v->ic1eq));
            v->ic2eq = obxf_ftz(2.0f * v2 - v->ic2eq);

            float flt_out = v2;

            /* Optional 4-pole mode: second cascaded 2-pole stage */
            if (four_pole) {
                float v3b = flt_out - v->ic4eq;
                float v1b = a1 * v->ic3eq + a2 * v3b;
                float v2b = v->ic4eq + a2 * v->ic3eq + a3 * v3b;
                v->ic3eq  = obxf_ftz(obxf_fast_tanh(2.0f * v1b - v->ic3eq));
                v->ic4eq  = obxf_ftz(2.0f * v2b - v->ic4eq);
                flt_out   = v2b;
            }

            /* Ramped amplitude + micro-fade */
            v->amp_cur += v->amp_inc;
            float out_v = flt_out * v->amp_cur * v->steal_gain;

            sum_l += out_v * v->pan_l;
            sum_r += out_v * v->pan_r;
        }

        /* Master 1-pole DC blocker (~10 Hz) */
        float y_l = sum_l - s->dc_x1_l + 0.9985f * s->dc_y1_l;
        s->dc_x1_l = sum_l;
        s->dc_y1_l = obxf_ftz(y_l);

        float y_r = sum_r - s->dc_x1_r + 0.9985f * s->dc_y1_r;
        s->dc_x1_r = sum_r;
        s->dc_y1_r = obxf_ftz(y_r);

        /* Soft safety limiter + -1.0 dBFS headroom (0.89) for clean 48 kHz Core Audio resampling */
        float lim_l = obxf_fast_tanh(y_l * s->master_gain) * 0.89f;
        float lim_r = obxf_fast_tanh(y_r * s->master_gain) * 0.89f;

        /* Lightweight TPDF dither before float -> int16 */
        float d1 = obxf_rand_bipolar(&s->rng_state);
        float d2 = obxf_rand_bipolar(&s->rng_state);
        float tpdf = (d1 - d2) * 0.5f;

        int32_t il = (int32_t)(lim_l * 32767.0f + tpdf);
        int32_t ir = (int32_t)(lim_r * 32767.0f + tpdf);
        if (il >  32767) il =  32767;
        if (il < -32768) il = -32768;
        if (ir >  32767) ir =  32767;
        if (ir < -32768) ir = -32768;

        out[n * 2 + 0] = (int16_t)il;
        out[n * 2 + 1] = (int16_t)ir;
    }
}

#endif /* OBXF_DSP_H */
