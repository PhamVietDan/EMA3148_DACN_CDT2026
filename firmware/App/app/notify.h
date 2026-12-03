// Buzzer melodies and RGB LED patterns (H743 board). Everything runs from task_telem (notify_tick every 20 ms),
// so the calls below need no locking as long as they come from that task.
//
// LED: loops red, green, blue, white, rainbow (~4 s per round) all the time (user, 2026-11-21: no battery
// colours on the LED).
// Buzzer (passive): a battery-low alarm repeats for as long as the battery is low; a tune or BEEP interrupts it
// and the alarm resumes afterwards.
#pragma once

#include <stdbool.h>
#include <stdint.h>

void notify_tick(uint32_t now_ms);

void notify_play_mario(uint32_t now_ms);   // start-up tune (opening phrase of the Mario theme)
void notify_play_chime(uint32_t now_ms);   // short rising chime (4 notes)
// Plays a tune by name (case-insensitive): mario, chime, ready, mary, buns. False: unknown name.
bool notify_play_named(const char *name, uint32_t now_ms);
void notify_set_octave(uint32_t octave);   // melody transposition, 0..3 octaves up (CFG_BUZZER_OCTAVE at boot)
void notify_set_semitones(int32_t semitones);  // finer transposition, -24..+36 semitones
int32_t notify_get_semitones(void);
// One note: hz = 0 -> buzzer held on, else a square wave at hz (bypasses CFG_BUZZER_ACTIVE).
void notify_beep(uint32_t now_ms, uint32_t hz, uint32_t ms);
void notify_led_demo(uint32_t now_ms);     // (re)start the looping colour sequence
void notify_led_set(uint8_t r, uint8_t g, uint8_t b);  // fixed colour; stops the colour sequence
void notify_led_auto(uint32_t now_ms);     // back to the colour sequence
void notify_set_battery(bool present, bool low);  // low and present -> buzzer alarm
void notify_stop(void);                    // buzzer silent, LED off
