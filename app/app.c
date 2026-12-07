#include "plat.h"
#include "app.h"
#include "obxf_dsp.h"

static obxf_synth_t g_synth;
static int g_page = 0;         /* 0 = FILT/ENV, 1 = OSC/MODE */
static int g_ui_dirty = 1;

static const char *g_param_names[OBXF_P_COUNT] = {
    "CUTOFF", "RESO", "ENV AMT", "RELEASE",
    "DETUNE", "PULSE W", "OSC MIX", "4-POLE"
};

void app_init(void) {
    obxf_init(&g_synth);
    g_page = 0;
    g_ui_dirty = 1;
}

/* Audio callback: 44.1 kHz stereo int16 */
void app_render(int16_t *buf, int frames) {
    /* Drain incoming MIDI messages (USB / AUv3 / BLE-MIDI host) */
    uint8_t msg[3];
    while (plat_midi_read(msg)) {
        uint8_t status = msg[0] & 0xF0;
        if (status == 0x90) {
            obxf_note_on(&g_synth, msg[1], msg[2]);
        } else if (status == 0x80) {
            obxf_note_off(&g_synth, msg[1]);
        } else if (status == 0xA0) {
            /* Polyphonic Key Aftertouch (CME X-Key Air 25) */
            obxf_poly_aftertouch(&g_synth, msg[1], (float)msg[2] * (1.0f / 127.0f));
        } else if (status == 0xD0) {
            /* Channel Pressure */
            obxf_channel_pressure(&g_synth, (float)msg[1] * (1.0f / 127.0f));
        } else if (status == 0xE0) {
            /* 14-bit Pitch Bend */
            int raw = ((int)msg[2] << 7) | (int)msg[1];
            obxf_pitch_bend(&g_synth, ((float)(raw - 8192)) * (1.0f / 8192.0f));
        }
    }

    obxf_render_i16(&g_synth, buf, frames);
}

/* Main UI & Panel loop (~15-30 fps, aligned to 16x16 tiles) */
void app_frame(void) {
    /* 1. Local 27-key FM-1 keyboard */
    for (int k = 0; k < 27; ++k) {
        uint8_t note = (uint8_t)(48 + k); /* C3 .. D5 */
        if (plat_key_pressed(k))  obxf_note_on(&g_synth, note, 108);
        if (plat_key_released(k)) obxf_note_off(&g_synth, note);
    }

    /* 2. Page toggle on Shift/Page button */
    if (plat_btn_pressed(BTN_PAGE)) {
        g_page ^= 1;
        g_ui_dirty = 1;
    }

    /* 3. Four encoders -> 4 parameters per page */
    for (int e = 0; e < 4; ++e) {
        int delta = plat_enc_delta(e);
        if (delta != 0) {
            obxf_param_t pid = (obxf_param_t)(g_page * 4 + e);
            float v = g_synth.params[pid] + (float)delta * 0.02f;
            obxf_set_param(&g_synth, pid, v);
            g_ui_dirty = 1;
        }
    }

    /* 4. Light 6 LEDs to mirror active polyphony */
    uint8_t vmask = obxf_active_voice_mask(&g_synth);
    for (int i = 0; i < OBXF_NUM_VOICES; ++i) {
        plat_led_set(i, (vmask & (1u << i)) ? 255 : 0);
    }

    /* 5. Redraw 240x240 LCD only when dirty (keeps wasm3 CPU low) */
    if (g_ui_dirty) {
        g_ui_dirty = 0;
        plat_lcd_clear(0x0842); /* Deep OB dark blue-grey */
        plat_lcd_text(16, 16, g_page == 0 ? "OB-Xf v0.1 [FILT]" : "OB-Xf v0.1 [OSC ]", 0xFFFF);

        for (int e = 0; e < 4; ++e) {
            obxf_param_t pid = (obxf_param_t)(g_page * 4 + e);
            int y = 48 + e * 48; /* Strict 16-px grid alignment */
            int bar_w = (int)(g_synth.params[pid] * 192.0f);
            plat_lcd_text(16, y, g_param_names[pid], 0xBDF7);
            plat_lcd_rect(16, y + 16, 192, 16, 0x2104);
            plat_lcd_rect(16, y + 16, bar_w, 16, 0x05BF); /* Classic OB cyan-blue */
        }
        plat_lcd_flush();
    }
}
