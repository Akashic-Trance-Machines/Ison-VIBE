// Drone Synth DSP core: two swarm voices (A + B), B with a vowel/formant bank.
// Shared by the macOS app and the M-VAVE FM-1 firmware.
//
// Portable C99, float only (no double), no libm when DRONE_NO_LIBM is set
// (then fastmath.h's fm_* functions are used), all memory in one block.
#ifndef DRONEDSP_H
#define DRONEDSP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DRONE_NUM_SCALES 10
#define DRONE_NUM_CHORDS 13
#define DRONE_NUM_WAVES 5
#define DRONE_NUM_VOWELS 9
#define DRONE_NUM_LFO_SHAPES 4
#define DRONE_NUM_LFOS 3
#ifndef DRONE_MAX_LAYERS
#define DRONE_MAX_LAYERS 24     // swarm layers (singers) per chord tone the engine can play; the FM-1 builds with 6
#endif
#define DRONE_DEFAULT_LAYERS 6  // what it plays until told otherwise (drone_set_max_layers)
#define DRONE_OSC_PER_VOICE (5 * DRONE_MAX_LAYERS)
#define DRONE_NUM_FORMANTS 5
#define DRONE_SEQ_STEPS 8

// Global parameters
enum {
    DP_KEY = 0,     // 0..11  (C..B)
    DP_SCALE,       // 0..DRONE_NUM_SCALES-1
    DP_LFO_SHAPE,   // LFO 1: 0 sine, 1 breath, 2 shruti, 3 random
    DP_LFO_SPEED,   // LFO 1: 0..1
    DP_LFO_DEPTH,   // LFO 1: 0..1
    DP_REVERB,      // 0..1
    DP_VOLUME,      // 0..1
    DP_SPEED,       // 0..1  rate of all organic movement
    DP_TUNE_REF,    // A4 in Hz
    DP_JUST,        // 0 equal temperament, 1 just intonation
    DP_GLIDE,       // seconds: chord, octave, wave and preset changes move over this time
    DP_REV_DECAY,   // 0..1
    DP_VOICE_SIZE,  // 0..1 (0.5 neutral; up: a bigger voice, formants lower)
    DP_BREATH,      // 0..1
    DP_WIDTH,       // 0..1 mid/side width of the whole sound
    DP_POWER,       // 0/1
    DP_SHIMMER,     // 0..1 octave-up feedback inside the reverb
    DP_LFO2_SHAPE,
    DP_LFO2_SPEED,
    DP_LFO2_DEPTH,
    DP_LFO3_SHAPE,
    DP_LFO3_SPEED,
    DP_LFO3_DEPTH,
    DP_SEQ_ON,      // 0/1 the chord sequencer runs
    DP_SEQ_BPM,     // 20..200
    DP_SEQ_BEATS,   // 1..16 beats a step
    DP_SEQ_LEN,     // 1..DRONE_SEQ_STEPS steps in the loop
    DP_SEQ_DEG0,    // .. +7: each step's scale degree, 0..6 (I..VII)
    DP_SEQ_OCT0 = DP_SEQ_DEG0 + DRONE_SEQ_STEPS, // .. +7: each step pushed or pulled an octave, -1..1
    DP_BREATHE = DP_SEQ_OCT0 + DRONE_SEQ_STEPS, // 0..1 how deep voice B's singers breathe (0: they never do)
    DP_BR_PHRASE,   // 3..30 s a phrase sung between breaths, on average
    DP_BR_VARIETY,  // 0..1 how much the singers' phrases differ
    DP_BR_INHALE,   // 0.3..4 s a breath
    DP_BR_ATONCE,   // 0..1 the share of the singers that may breathe at the same time
    DP_VOICE_BASE
};

// Per-voice parameters: id = DP_VOICE_BASE + voice * DV_COUNT + DV_x
enum {
    DV_CHORD = 0,   // 0..DRONE_NUM_CHORDS-1
    DV_OCT,         // -2..2
    DV_SPREAD,
    DV_FLUTTER,
    DV_WAVE,        // 0..DRONE_NUM_WAVES-1
    DV_POS,
    DV_SWARM,
    DV_DETUNE,
    DV_LPF,
    DV_RES,
    DV_DRIVE,
    DV_VOL,
    DV_CHORUS,
    DV_VOWEL_ON,    // 0/1
    DV_VOWEL1,      // 0..DRONE_NUM_VOWELS-1
    DV_VOWEL2,
    DV_VMIX,
    DV_VRES,
    DV_LOWS,        // 0..1 crossover 20..500 Hz: lows bypass the vowel bank
    DV_STEREO,      // 0..1 each oscillator its own place in the stereo field, drifting slowly
    DV_FOLLOW,      // 0/1 the voice follows the sequencer's chords (else it holds the key's root)
    DV_COUNT
};

enum { DP_COUNT = DP_VOICE_BASE + 2 * DV_COUNT };

// Parameter sets saved by earlier versions (their count), which drone_migrate reads.
#define DRONE_COUNT_V1 54
#define DRONE_COUNT_V2 57
#define DRONE_COUNT_V3 85

typedef struct DroneEngine DroneEngine;

// --- memory and lifetime ----------------------------------------------------

// Bytes needed for an engine that will run at sample rates up to maxSampleRate.
size_t drone_mem_size(float maxSampleRate);
// Builds an engine inside mem (8-byte aligned, at least drone_mem_size(maxRate) bytes).
// Returns 0 if the block is too small.
DroneEngine *drone_create_in(void *mem, size_t size, float maxSampleRate, float sampleRate);
// Re-initialises the audio state for a new rate (<= the max rate). Keeps parameters
// and wavetables. Only while not rendering.
void drone_set_sample_rate(DroneEngine *e, float sampleRate);

#ifndef DRONE_NO_MALLOC
DroneEngine *drone_create(float sampleRate); // sized for up to 192 kHz
void drone_destroy(DroneEngine *e);
#endif

// Housekeeping, from the UI thread / main loop (never the audio callback), ~30-60x a second:
// builds a wavetable when a voice's WAVE changed. Builds at most maxFrames frames per call.
// Returns 1 while there is work left.
int drone_idle(DroneEngine *e, int maxFrames);
// Builds both voices' current wavetables at once (before the audio starts, or with it stopped).
void drone_prepare(DroneEngine *e);
// Swarm layers (singers) per chord tone, 1..DRONE_MAX_LAYERS (default DRONE_DEFAULT_LAYERS): the
// SWARM / CHOIR knob fades them in up to this many. Also the FM-1's CPU governor.
void drone_set_max_layers(DroneEngine *e, int layers);
int drone_get_max_layers(const DroneEngine *e);

// --- parameters -------------------------------------------------------------

void drone_param_range(int id, float *lo, float *hi);
int drone_param_stepped(int id);
// Sets a parameter now (and ends a morph of it).
void drone_set_param(DroneEngine *e, int id, float value);
float drone_get_param(const DroneEngine *e, int id);
// LFO amounts: how far LFO `lfo` (0..2) moves parameter id, -1..1 (0 = not routed).
void drone_set_lfo_mod(DroneEngine *e, int lfo, int id, float amount);
float drone_get_lfo_mod(const DroneEngine *e, int lfo, int id);
// (LFO 1's, as before)
void drone_set_mod(DroneEngine *e, int id, float amount);
float drone_get_mod(const DroneEngine *e, int id);
// Parameter value including LFO modulation (for the UI).
float drone_get_effective(const DroneEngine *e, int id);
// Moves every continuous parameter and LFO amount to these over `seconds` (a preset change);
// stepped ones (key, chords, octaves, waves, vowels) change at once and move by their own
// crossfades. POWER is left as it is. values: DP_COUNT, mods: DRONE_NUM_LFOS * DP_COUNT.
void drone_morph(DroneEngine *e, const float *values, const float *mods, float seconds);

// Renders frames of stereo audio (any frame count).
void drone_render(DroneEngine *e, float *left, float *right, int frames);
// The same, with audio from outside (a voice, a flute; mono: inR 0) beside the drone: through a reverb of its own
// (decay 0..1 as DP_REV_DECAY, shimmer 0..1), wet 0 = only the input as it comes, 1 = only its reverb. It is not
// switched off with the drone (POWER) and shares only the limiter. Only an engine built with DRONE_INPUT has that
// reverb (its memory too); without it the input is ignored.
void drone_render_input(DroneEngine *e, const float *inL, const float *inR, float wet, float decay, float shimmer,
                        float *left, float *right, int frames);

// --- UI helpers -------------------------------------------------------------

float drone_get_lfo(const DroneEngine *e);             // LFO 1 now, -1..1 (before depth)
float drone_get_lfo_phase(const DroneEngine *e);       // LFO 1's phase, 0..1
float drone_get_lfo_n(const DroneEngine *e, int lfo);  // LFO 0..2 now
float drone_get_lfo_phase_n(const DroneEngine *e, int lfo);
float drone_lfo_shape(int shape, float phase);         // a deterministic shape (3, random, returns 0)
int drone_lfo_param(int lfo, int which);               // the id of LFO lfo's shape (0), speed (1), depth (2)
float drone_get_peak(DroneEngine *e);                  // output peak since the last call
// One cycle of a voice's current wavetable at a position (0..1), n samples.
void drone_get_voice_wave(const DroneEngine *e, int voice, float pos, float *out, int n);
// Per-oscillator state of a voice: midi note, gain (0..1), detune in cents. Returns the count.
int drone_get_osc_state(const DroneEngine *e, int voice, float *midi, float *gain, float *cents);
// Per-oscillator stereo position of a voice, -1 (left) .. 1 (right).
void drone_get_osc_pan(const DroneEngine *e, int voice, float *pan);
// Per-oscillator breath of a voice: how much of it sings now, 0..1, or -1 while it breathes in.
void drone_get_osc_breath(const DroneEngine *e, int voice, float *out);
// The oscillator slots the voice's chord type and SWARM / CHOIR setting can sing on (their set values, not the LFO's):
// a fixed set of rows for a picture of the breaths, the same through chord changes. Fills slots (at most
// DRONE_OSC_PER_VOICE), layer by layer; returns their count.
int drone_breath_slots(const DroneEngine *e, int voice, int *slots);
// Oscillators per voice (5 chord tones x DRONE_MAX_LAYERS): the length of the per-oscillator arrays.
int drone_osc_per_voice(void);
// Current formants of a voice (left singer).
void drone_get_formants(const DroneEngine *e, int voice, float *hz, float *amp, float *q);
// Semitone offsets (from the key) of a chord in a scale. Returns the note count.
int drone_chord_semitones(int scale, int chord, int *out);
// The notes a voice is playing now (the sequencer's step and octave included), as semitones
// from the key. Returns the note count.
int drone_voice_semitones(const DroneEngine *e, int voice, int *out);
// A chord shape built on a scale degree (0..6, I..VII): semitones from the key. Returns the note count.
int drone_degree_chord_semitones(int scale, int chord, int degree, int *out);
// The triad on a scale degree: 0 major, 1 minor, 2 diminished, 3 augmented.
int drone_triad_quality(int scale, int degree);
// The sequencer: its step now (-1 while it is off) and how far into the step, 0..1.
// Puts the sequencer at a place in its loop: `beat` beats after step 1 began (a DAW's song position), wrapped over
// the loop (LENGTH x BEATS). From the audio thread, before drone_render.
void drone_seq_locate(DroneEngine *e, float beat);
int drone_get_seq_step(const DroneEngine *e);
float drone_get_seq_progress(const DroneEngine *e);

// --- presets (drone_presets.c) ----------------------------------------------

int drone_preset_count(void);
const char *drone_preset_name(int i);
// Fills DP_COUNT values and DRONE_NUM_LFOS * DP_COUNT LFO amounts (LFO 1's first).
void drone_preset_get(int i, float *values, float *mods);
// A saved set of n values (mods = 0) or LFO 1 amounts (mods = 1) in this version's layout
// (DP_COUNT): the same count is copied, an earlier version's (DRONE_COUNT_V1, _V2, _V3) is moved
// and its new parameters get Init's values. Returns 0 for a count it does not know.
int drone_migrate(const float *in, int n, float *out, int mods);

#ifdef __cplusplus
}
#endif

#endif
