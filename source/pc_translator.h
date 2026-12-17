#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PC_SENS_LEVEL_MIN 1
#define PC_SENS_LEVEL_MAX 10
#define PC_SENS_MIN       0.40f
#define PC_SENS_MAX       4.00f

typedef struct {
    int   sens_level;        // 1..10 degrees (Shift + PgUp / PgDn) | Default: 4
    float sensitivity;       // Derived from level (0.40x .. 4.00x) | Default: 1.60x
    float ads_multiplier;    // Default: 0.75x (Right-Click ADS scale)
    float anti_deadzone;     // Default: 0.13 (skips game inner deadzone)
    float curve_inversion;   // Default: 2.05 (inverts game analog stick curve)
    float yx_ratio;          // Default: 1.00
    float dpi_reference;     // Reference DPI: 800
    float max_turn_boost;    // Turn ceiling scalar: 1.00
    int   axial_deadzone;    // 0 = circular, 1 = axial (0)
    float smoothing_ms;      // 0 = pure 1:1 raw (0.0)
    int   override_kbm_ps4;  // 1 = stop & disable KBM-PS4 mouse (1)
    int   preserve_kbm_kb;   // 1 = import keyboard bindings (1)
    int   show_notify;       // 1 = PS4 toast on Shift+PgUp/PgDn (1)
    int   save_on_hotkey;    // 1 = auto-save /data/kbm_pc_raw/mouse.ini (1)
} PcMouseConfig;

typedef struct {
    float accum_x;
    float accum_y;
    float smooth_vx;
    float smooth_vy;
    uint64_t last_tick_us;
} PcMouseState;

static inline float pc_clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float pc_fabsf(float v) {
    return (v < 0.0f) ? -v : v;
}

static inline int32_t pc_lroundf(float v) {
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

static inline float pc_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
#if defined(__x86_64__) || defined(_M_X64)
    float res;
    __asm__ volatile ("sqrtss %0, %1" : "=x"(res) : "x"(x));
    return res;
#else
    float g = x * 0.5f;
    if (g < 1e-6f) g = 1.0f;
    for (int i = 0; i < 6; i++) {
        g = 0.5f * (g + x / g);
    }
    return g;
#endif
}

// Self-contained IEEE-754 log2/exp2 power approximation (zero libm dependency for -nostdlib PS4 payload)
static inline float pc_log2f(float x) {
    union { float f; uint32_t i; } vx = { x };
    float y = (float)vx.i * 1.1920928955078125e-7f;
    union { uint32_t i; float f; } mx = { (vx.i & 0x007FFFFFU) | 0x3F000000U };
    return y - 124.22551499f - 1.498030302f * mx.f - 1.72587999f / (0.3520887068f + mx.f);
}

static inline float pc_exp2f(float p) {
    float offset = (p < 0.0f) ? 1.0f : 0.0f;
    float clipp = (p < -126.0f) ? -126.0f : p;
    int w = (int)clipp;
    float z = clipp - (float)w + offset;
    uint32_t bits = (uint32_t)((1 << 23) * (clipp + 121.2740575f + 27.7280233f / (4.84252568f - z) - 1.49012907f * z));
    union { uint32_t i; float f; } v = { bits };
    return v.f;
}

static inline float pc_powf(float base, float exp) {
    if (base <= 0.0f) return 0.0f;
    if (base >= 1.0f && exp > 0.0f && base == 1.0f) return 1.0f;
    return pc_exp2f(exp * pc_log2f(base));
}

static inline int pc_clamp_sens_level(int level) {
    if (level < PC_SENS_LEVEL_MIN) return PC_SENS_LEVEL_MIN;
    if (level > PC_SENS_LEVEL_MAX) return PC_SENS_LEVEL_MAX;
    return level;
}

static inline float pc_sensitivity_from_level(int level) {
    int clamped = pc_clamp_sens_level(level);
    float step = (PC_SENS_MAX - PC_SENS_MIN) / (float)(PC_SENS_LEVEL_MAX - PC_SENS_LEVEL_MIN);
    return PC_SENS_MIN + (float)(clamped - 1) * step;
}

/**
 * Translates raw USB mouse deltas (dx, dy) into compensated PS4 right-stick
 * byte values (0..255, center 128) producing 1:1 PC-like camera tracking
 * with sub-pixel remainder preservation.
 */
static inline void pc_mouse_translate(
    int32_t raw_dx,
    int32_t raw_dy,
    int is_ads_held,
    uint64_t now_us,
    const PcMouseConfig* cfg,
    PcMouseState* st,
    uint8_t* out_stick_x,
    uint8_t* out_stick_y
) {
    float dt_ms = 4.0f;
    if (st->last_tick_us > 0 && now_us > st->last_tick_us) {
        dt_ms = pc_clampf((float)(now_us - st->last_tick_us) / 1000.0f, 1.0f, 50.0f);
    }
    st->last_tick_us = now_us;

    float active_sens = cfg->sensitivity * (is_ads_held ? pc_clampf(cfg->ads_multiplier, 0.20f, 2.00f) : 1.0f);

    // Carry sub-pixel micro-deltas across frames for slow PC-like precision
    float total_dx = (float)raw_dx * active_sens + st->accum_x;
    float total_dy = (float)raw_dy * active_sens * cfg->yx_ratio + st->accum_y;

    if (raw_dx == 0 && raw_dy == 0) {
        st->accum_x *= 0.35f;
        st->accum_y *= 0.35f;
        st->smooth_vx *= 0.25f;
        st->smooth_vy *= 0.25f;
        if (pc_fabsf(st->accum_x) < 0.05f && pc_fabsf(st->accum_y) < 0.05f &&
            pc_fabsf(st->smooth_vx) < 0.01f && pc_fabsf(st->smooth_vy) < 0.01f) {
            st->accum_x = 0.0f;
            st->accum_y = 0.0f;
            *out_stick_x = 128;
            *out_stick_y = 128;
            return;
        }
    } else {
        st->accum_x = total_dx * 0.12f;
        st->accum_y = total_dy * 0.12f;
    }

    float dpi_scale = 800.0f / pc_clampf(cfg->dpi_reference, 200.0f, 16000.0f);
    float vx = (total_dx * dpi_scale) / (dt_ms * 0.65f);
    float vy = (total_dy * dpi_scale) / (dt_ms * 0.65f);

    if (cfg->smoothing_ms > 0.5f) {
        float alpha = pc_clampf(dt_ms / (dt_ms + cfg->smoothing_ms), 0.1f, 1.0f);
        st->smooth_vx += (vx - st->smooth_vx) * alpha;
        st->smooth_vy += (vy - st->smooth_vy) * alpha;
        vx = st->smooth_vx;
        vy = st->smooth_vy;
    }

    float raw_mag = pc_sqrtf(vx * vx + vy * vy);
    if (raw_mag < 0.0001f) {
        *out_stick_x = 128;
        *out_stick_y = 128;
        return;
    }

    float norm_input = pc_clampf((raw_mag * cfg->max_turn_boost) / 28.0f, 0.0f, 1.0f);
    float inv_exp = 1.0f / pc_clampf(cfg->curve_inversion, 1.0f, 3.0f);
    float shaped_mag = pc_powf(norm_input, inv_exp);

    float adz = pc_clampf(cfg->anti_deadzone, 0.0f, 0.45f);
    float out_mag = pc_clampf(adz + (1.0f - adz) * shaped_mag, 0.0f, 1.0f);

    float nx = (vx / raw_mag) * out_mag;
    float ny = (vy / raw_mag) * out_mag;

    if (cfg->axial_deadzone) {
        float ax_thresh = adz * 0.35f;
        if (pc_fabsf(vx) > 0.0001f) {
            float sx = (vx > 0.0f) ? 1.0f : -1.0f;
            nx = sx * pc_clampf(ax_thresh + (1.0f - ax_thresh) * pc_fabsf(nx), 0.0f, 1.0f);
        }
        if (pc_fabsf(vy) > 0.0001f) {
            float sy = (vy > 0.0f) ? 1.0f : -1.0f;
            ny = sy * pc_clampf(ax_thresh + (1.0f - ax_thresh) * pc_fabsf(ny), 0.0f, 1.0f);
        }
    }

    int32_t ix = 128 + pc_lroundf(nx * 127.0f);
    int32_t iy = 128 + pc_lroundf(ny * 127.0f);

    if (ix < 0) ix = 0;
    if (ix > 255) ix = 255;
    if (iy < 0) iy = 0;
    if (iy > 255) iy = 255;

    *out_stick_x = (uint8_t)ix;
    *out_stick_y = (uint8_t)iy;
}

#ifdef __cplusplus
}
#endif
