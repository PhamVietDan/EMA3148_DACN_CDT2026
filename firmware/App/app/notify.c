// Buzzer melodies and RGB LED patterns, stepped from task_telem (20 ms resolution).
#include "app/notify.h"

#include <math.h>
#include <stddef.h>

#include "app/config.h"
#include "bsp/buzzer.h"
#include "bsp/ws2812.h"

// ---- buzzer ----
typedef struct {
    uint16_t hz;  // 0 = rest
    uint16_t ms;
} note_t;

#define E5 659u
#define C5 523u
#define D5 587u
#define G5 784u
#define G4 392u

// Opening phrase, ~150 ms per eighth note; short rests keep repeated notes apart. Written at the usual pitch
// (G4..G5); played CFG_BUZZER_OCTAVE octaves up (frequency x 2^n) so the notes sit near the passive
// buzzer's resonance (a few kHz), where it is loud and clean. Far below resonance it mostly rattles.
static const note_t mario[] = {
    {E5, 120}, {0, 30}, {E5, 120}, {0, 180}, {E5, 120}, {0, 180}, {C5, 120}, {0, 30},
    {E5, 120}, {0, 180}, {G5, 240}, {0, 360}, {G4, 240}, {0, 60},
};

// Battery-low alarm, repeated: four fast beeps, then a pause (~1.1 s per round). Both pitches inside the
// buzzer's resonance band (datasheet 2300 +- 300 Hz, user 2026-11-26), alternating like a siren: loudest and
// cleanest there.
static const note_t alarm[] = {
    {2500, 150}, {0, 50}, {2100, 150}, {0, 50}, {2500, 150}, {0, 50}, {2100, 150}, {0, 350},
};

// Short rising chime C5-E5-G5-C6 (523-1047 Hz written): two octaves up it is 2093-4186 Hz, the first three
// notes inside or next to the buzzer's 2300 +- 300 Hz resonance. A cleaner sound than a melody spanning an octave.
static const note_t chime[] = {
    {C5, 110}, {0, 20}, {E5, 110}, {0, 20}, {G5, 110}, {0, 20}, {1047u, 260}, {0, 60},
};

// Tunes written within C5..E5: at the default +2 octaves they play at C7 2093 / D7 2349 / E7 2637 Hz, all in
// the buzzer's 2300 +- 300 Hz resonance band (E7 on its upper edge), so every note is equally loud and clean.
// Do-Re-Mi rising, last note held: a short "ready" sound.
static const note_t ready[] = {
    {C5, 110}, {0, 20}, {D5, 110}, {0, 20}, {E5, 320}, {0, 60},
};
// "Mary Had a Little Lamb", first phrase (traditional, public domain): E D C D E E E.
static const note_t mary[] = {
    {E5, 180}, {0, 30}, {D5, 180}, {0, 30}, {C5, 180}, {0, 30}, {D5, 180}, {0, 30},
    {E5, 180}, {0, 30}, {E5, 180}, {0, 30}, {E5, 380}, {0, 60},
};
// "Hot Cross Buns", first two bars (traditional, public domain): E D C, E D C.
static const note_t buns[] = {
    {E5, 230}, {0, 30}, {D5, 230}, {0, 30}, {C5, 460}, {0, 60},
    {E5, 230}, {0, 30}, {D5, 230}, {0, 30}, {C5, 460}, {0, 60},
};

typedef struct {
    const char *name;
    const note_t *notes;
    size_t len;
} named_tune_t;

#define TUNE_ENTRY(n) {#n, n, sizeof n / sizeof n[0]}
static const named_tune_t tunes[] = {
    TUNE_ENTRY(mario), TUNE_ENTRY(chime), TUNE_ENTRY(ready), TUNE_ENTRY(mary), TUNE_ENTRY(buns),
};

static note_t beep_note;

static const note_t *tune;
static size_t tune_len;
static size_t tune_idx;
static bool tune_raw;  // play the frequencies even with CFG_BUZZER_ACTIVE (BEEP test)
static bool tune_melody;  // transposed by melody_shift (Mario, chime); the alarm and BEEP are played as written
static int32_t melody_semitones = 12 * (int32_t)CFG_BUZZER_OCTAVE;
static float melody_shift = (float)(1u << CFG_BUZZER_OCTAVE);  // 2^(semitones / 12)
static uint32_t note_end_ms;
static bool alarm_on;

static void start_note(uint32_t now_ms)
{
    uint32_t hz = tune[tune_idx].hz;
    if (tune_melody) {
        hz = (uint32_t)((float)hz * melody_shift + 0.5f);
    }
    if (tune_raw) {
        buzzer_tone(hz);
    } else {
        buzzer_tone((CFG_BUZZER_ACTIVE && hz != 0u) ? BUZZER_STEADY : hz);
    }
    note_end_ms = now_ms + tune[tune_idx].ms;
}

static void play(const note_t *t, size_t len, bool raw, uint32_t now_ms)
{
    tune = t;
    tune_len = len;
    tune_idx = 0;
    tune_raw = raw;
    tune_melody = false;
    start_note(now_ms);
}

static void play_alarm(uint32_t now_ms)
{
    play(alarm, sizeof alarm / sizeof alarm[0], false, now_ms);
}

void notify_play_mario(uint32_t now_ms)
{
    tune = mario;
    tune_len = sizeof mario / sizeof mario[0];
    tune_idx = 0;
    tune_raw = false;
    tune_melody = true;
    start_note(now_ms);
}

static void set_semitones(int32_t st)
{
    melody_semitones = (st < -24) ? -24 : (st > 36) ? 36 : st;
    melody_shift = exp2f((float)melody_semitones / 12.0f);
}

void notify_play_chime(uint32_t now_ms)
{
    tune = chime;
    tune_len = sizeof chime / sizeof chime[0];
    tune_idx = 0;
    tune_raw = false;
    tune_melody = true;
    start_note(now_ms);
}

static bool same_name(const char *a, const char *b)
{
    for (; *a != '\0' && *b != '\0'; a++, b++) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a - 'A' + 'a') : *a;
        if (ca != *b) {
            return false;
        }
    }
    return *a == '\0' && *b == '\0';
}

bool notify_play_named(const char *name, uint32_t now_ms)
{
    for (size_t i = 0; i < sizeof tunes / sizeof tunes[0]; i++) {
        if (same_name(name, tunes[i].name)) {
            tune = tunes[i].notes;
            tune_len = tunes[i].len;
            tune_idx = 0;
            tune_raw = false;
            tune_melody = true;
            start_note(now_ms);
            return true;
        }
    }
    return false;
}

void notify_set_octave(uint32_t octave)
{
    set_semitones(12 * (int32_t)((octave > 3u) ? 3u : octave));
}

void notify_set_semitones(int32_t semitones)
{
    set_semitones(semitones);
}

int32_t notify_get_semitones(void)
{
    return melody_semitones;
}

void notify_beep(uint32_t now_ms, uint32_t hz, uint32_t ms)
{
    beep_note.hz = (uint16_t)(hz > 10000u ? 10000u : hz);
    beep_note.ms = (uint16_t)(ms > 5000u ? 5000u : ms);
    play(&beep_note, 1u, true, now_ms);
    if (hz == 0u) {
        buzzer_tone(BUZZER_STEADY);  // hz 0 in a tune means a rest: here it means "held on"
    }
}

static void tune_tick(uint32_t now_ms)
{
    if (tune == NULL) {
        if (alarm_on) {
            play_alarm(now_ms);
        }
        return;
    }
    if ((int32_t)(now_ms - note_end_ms) < 0) {
        return;
    }
    if (++tune_idx >= tune_len) {
        tune = NULL;
        buzzer_tone(0);
        if (alarm_on) {
            play_alarm(now_ms);  // loops; also resumes after a tune that interrupted it
        }
        return;
    }
    start_note(now_ms);
}

// ---- LED ----
#define LED_STEP_MS 500u
#define LED_DIM     64u  // a 5050 LED at full drive is glaring at arm's length

typedef enum { LED_DEMO, LED_FIXED } led_mode_t;
static led_mode_t led_mode = LED_DEMO;
static uint32_t demo_start_ms;
static bool led_pending;  // colour not yet sent (DMA busy)
static bool led_sent;     // led_rgb is on the LED
static uint8_t led_rgb[3];

static void led_out(uint8_t r, uint8_t g, uint8_t b)
{
    if (led_sent && !led_pending && led_rgb[0] == r && led_rgb[1] == g && led_rgb[2] == b) {
        return;  // unchanged
    }
    led_rgb[0] = r;
    led_rgb[1] = g;
    led_rgb[2] = b;
    led_pending = !ws2812_set_all(r, g, b);
    led_sent = true;
}

// Hue 0..767 -> RGB at LED_DIM peak.
static void hue_rgb(uint32_t hue, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint32_t seg = (hue / 256u) % 3u;
    uint32_t f = hue % 256u;
    uint32_t up = f * LED_DIM / 255u;
    uint32_t down = LED_DIM - up;
    *r = (uint8_t)(seg == 0u ? down : (seg == 2u ? up : 0u));
    *g = (uint8_t)(seg == 0u ? up : (seg == 1u ? down : 0u));
    *b = (uint8_t)(seg == 1u ? up : (seg == 2u ? down : 0u));
}

static void demo_tick(uint32_t now_ms)
{
    uint32_t t = now_ms - demo_start_ms;
    uint32_t step = t / LED_STEP_MS;
    uint8_t r = 0, g = 0, b = 0;
    if (step == 0u) {
        r = LED_DIM;
    } else if (step == 1u) {
        g = LED_DIM;
    } else if (step == 2u) {
        b = LED_DIM;
    } else if (step == 3u) {
        r = g = b = LED_DIM;
    } else if (t < 4u * LED_STEP_MS + 2000u) {
        hue_rgb((t - 4u * LED_STEP_MS) * 768u / 1000u, &r, &g, &b);  // two rainbow turns in 2 s
    } else {
        demo_start_ms = now_ms;  // loop: start over with red
        r = LED_DIM;
    }
    led_out(r, g, b);
}

void notify_led_demo(uint32_t now_ms)
{
    led_mode = LED_DEMO;
    demo_start_ms = now_ms;
    demo_tick(now_ms);
}

void notify_led_set(uint8_t r, uint8_t g, uint8_t b)
{
    led_mode = LED_FIXED;
    led_out(r, g, b);
}

void notify_led_auto(uint32_t now_ms)
{
    notify_led_demo(now_ms);
}

void notify_set_battery(bool present, bool low)
{
    alarm_on = present && low;
    if (!alarm_on && tune == alarm) {
        tune = NULL;  // battery back up (or unplugged): stop at once
        buzzer_tone(0);
    }
}

void notify_stop(void)
{
    tune = NULL;
    alarm_on = false;
    buzzer_tone(0);
    notify_led_set(0, 0, 0);
}

void notify_tick(uint32_t now_ms)
{
    tune_tick(now_ms);
    if (led_mode == LED_DEMO) {
        demo_tick(now_ms);
    }
    if (led_pending) {
        led_out(led_rgb[0], led_rgb[1], led_rgb[2]);
    }
}
