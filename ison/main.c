/* SPDX-License-Identifier: MPL-2.0
 * Copyright 2026 Akashic Trance Machines
 *
 * Ison for VIBE FM – a drone choir: voice A a slow swarm of detuned wavetable oscillators, voice B a choir sung
 * through a vowel filter, its singers breathing each on their own. The engine is Ison's own (../core, the same C as
 * the Mac app, the plugins and the FM-1 firmware); this file is the VIBE around it:
 *
 *   - the 480 x 320 screen: the choir as you hear it (every singer a dot: where it stands in the stereo field, the note
 *     it sings, its breath), the vowel spectrum, the stereo field, the breaths over time; and a 960 x 540 stage
 *   - IN 1 / IN 2: a voice or a flute sung into the choir's vowel bank and its shimmer reverb (K4 IN)
 *   - the song position: the chord sequencer follows the DAW (or a MIDI clock) – tempo, bar and loop
 *   - the memory: up to 24 singers a chord tone (the FM-1 has room for 6)
 *   - the pads: the sequencer's eight steps, and eight sounds
 *
 * Two flows (VIBE_PARALLEL_AUDIO): the engine belongs to the audio flow alone. The control flow (events, drawing) keeps
 * its own copy of every value and hands changes over through a queue (one writer, one reader); a whole sound goes as a
 * morph through a buffer the audio acknowledges. The control flow only reads the engine for pictures, and builds the
 * wavetables a WAVE change asks for (drone_idle, which the engine hands over with atomics).
 */
#include "vibe.h"
#include "vibe_gfx.h"
#include "vibe_dsp.h"
#include "../core/dronedsp.h"

VIBE_PARALLEL_AUDIO

void *memcpy(void *d, const void *s, size_t n);   /* (the SDK has them; no libc headers) */
void *memset(void *d, int c, size_t n);

#define NL DRONE_NUM_LFOS
#define NOSC_MAX DRONE_OSC_PER_VOICE
#define VP(v, x) (DP_VOICE_BASE + (v) * DV_COUNT + (x))
#define VA(x) VP(0, x)
#define VB(x) VP(1, x)

_Static_assert(DP_VOICE_BASE == 48, "the parameter ids below follow the engine's order");
_Static_assert(DV_COUNT == 21, "the voice parameter ids below follow the engine's order");

/* the VIBE's own parameters, after the engine's */
enum { X_IN_GAIN, X_IN_CHOIR, X_IN_REVERB, X_IN_DRY, X_SINGERS, X_SYNC, X_COUNT };
#define NPARAM (DP_COUNT + X_COUNT)
#define XP(x) (DP_COUNT + (x))
static const float X_DEF[X_COUNT] = {1.0f, 0.7f, 0.35f, 0.0f, 12.0f, 1.0f};

/* ------------------------------------------------------------------------------------------------- engine --- */
static uint64_t mem[(2u << 20) / 8u];
static DroneEngine *E;
static float SR = 48000.0f;

/* the control flow's copy of the sound */
static float P[DP_COUNT], M[NL][DP_COUNT];
static volatile float X[X_COUNT];        /* written by the control flow only */
static volatile int in_link;             /* 1 = IN 1 + IN 2 as a stereo pair */

/* control -> audio: changes, in order */
enum { C_SET, C_MOD, C_MORPH, C_LOCATE };
typedef struct { uint8_t op, lfo; uint16_t id; float v; } cmd_t;
#define QN 1024
static cmd_t Q[QN];
static volatile uint32_t qw, qr;
static float morph_v[DP_COUNT], morph_m[NL * DP_COUNT];   /* a whole sound, handed over with C_MORPH */
static volatile uint32_t morph_sent, morph_taken;
static float pend_v[DP_COUNT], pend_m[NL * DP_COUNT], pend_secs;
static int morph_pending, resync;

/* audio -> control: written by the audio flow only */
static volatile float lvl_out[2], lvl_in;
static volatile int in_live, synced, singers_now;
static volatile float sync_bpm;
#define SCN 512
static int8_t sc_mn[SCN], sc_mx[SCN];    /* the input's scope: min / max of every 64 frames */
static volatile uint32_t sc_w;

static int q_put(int op, int id, int lfo, float v)
{
    uint32_t w = qw;
    if (w - qr >= QN) return 0;
    cmd_t *c = &Q[w % QN];
    c->op = (uint8_t)op;
    c->lfo = (uint8_t)lfo;
    c->id = (uint16_t)id;
    c->v = v;
    VIBE_RELEASE();
    qw = w + 1;
    return 1;
}

/* ----------------------------------------------------------------------------------------------- helpers --- */
static void tcpy(char *d, const char *s, int max)
{
    int i;
    for (i = 0; i + 1 < max && s[i]; i++) d[i] = s[i];
    d[i] = 0;
}
static void tcat(char *d, const char *s)
{
    while (*d) d++;
    while (*s) *d++ = *s++;
    *d = 0;
}
static int ival(float v) { return (int)(v + (v >= 0.0f ? 0.5f : -0.5f)); }
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static void tint(int v, char *b) { vg_itoa(v, b); }
static void tfix(float v, int dec, char *b) { vg_ftoa(v, dec, b); }
static uint64_t now(void) { return vibe_frames(); }
static int after(uint64_t t, float seconds) { return now() >= t + (uint64_t)(seconds * SR); }

/* ----------------------------------------------------------------------------------------------- names --- */
static const char *const NOTE_N[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
static const char *const SCALE_N[DRONE_NUM_SCALES] = {"MAJOR", "MINOR", "DORIAN", "PHRYGIAN", "LYDIAN",
                                                      "MIXOLYDIAN", "HARM MINOR", "BHAIRAV", "HIJAZ", "TODI"};
static const char *const CHORD_N[DRONE_NUM_CHORDS] = {"UNISON", "OCTAVE", "FIFTH", "FIFTH+8VA", "TRIAD", "SUS2",
                                                      "SUS4", "SIXTH", "SEVENTH", "7SUS4", "ADD9", "NINTH", "QUARTAL"};
static const char *const WAVE_N[DRONE_NUM_WAVES] = {"CLASSIC", "ORGAN", "VOX", "REED", "GLASS"};
static const char *const VOWEL_N[DRONE_NUM_VOWELS] = {"A", "E", "I", "O", "U", "EU", "UU", "AW", "M"};
static const char *const LFO_N[DRONE_NUM_LFO_SHAPES] = {"SINE", "BREATH", "SHRUTI", "RANDOM"};
static const char *const ROMAN[7] = {"I", "II", "III", "IV", "V", "VI", "VII"};
static const char *const ROMAN_L[7] = {"i", "ii", "iii", "iv", "v", "vi", "vii"};

/* the DAW's names (choices) */
static const char *const C_KEY[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
static const char *const C_SCALE[DRONE_NUM_SCALES] = {"Major", "Minor", "Dorian", "Phrygian", "Lydian",
                                                      "Mixolydian", "Harmonic minor", "Bhairav", "Hijaz", "Todi"};
static const char *const C_CHORD[DRONE_NUM_CHORDS] = {"Unison", "Octave", "Fifth", "Fifth + 8va", "Triad", "Sus2",
                                                      "Sus4", "Sixth", "Seventh", "7sus4", "Add9", "Ninth", "Quartal"};
static const char *const C_WAVE[DRONE_NUM_WAVES] = {"Classic", "Organ", "Vox", "Reed", "Glass"};
static const char *const C_VOWEL[DRONE_NUM_VOWELS] = {"A", "E", "I", "O", "U", "EU", "UU", "AW", "M"};
static const char *const C_LFO[DRONE_NUM_LFO_SHAPES] = {"Sine", "Breath", "Shruti", "Random"};
static const char *const C_ONOFF[2] = {"Off", "On"};
static const char *const C_TUNING[2] = {"Equal", "Just"};
static const char *const C_OCT[5] = {"-2", "-1", "0", "+1", "+2"};
static const char *const C_SOCT[3] = {"-1", "0", "+1"};

static const char *const G_ID[DP_VOICE_BASE] = {
    "key", "scale", "lfo1_shape", "lfo1_speed", "lfo1_depth", "reverb", "volume", "motion", "a4", "tuning", "glide",
    "decay", "size", "air", "width", "power", "shimmer", "lfo2_shape", "lfo2_speed", "lfo2_depth", "lfo3_shape",
    "lfo3_speed", "lfo3_depth", "seq_on", "seq_bpm", "seq_beats", "seq_len", "seq_deg1", "seq_deg2", "seq_deg3",
    "seq_deg4", "seq_deg5", "seq_deg6", "seq_deg7", "seq_deg8", "seq_oct1", "seq_oct2", "seq_oct3", "seq_oct4",
    "seq_oct5", "seq_oct6", "seq_oct7", "seq_oct8", "breathe", "br_phrase", "br_variety", "br_inhale", "br_atonce"};
static const char *const G_NAME[DP_VOICE_BASE] = {
    "Key", "Scale", "LFO 1 shape", "LFO 1 speed", "LFO 1 depth", "Reverb", "Volume", "Motion", "A4", "Tuning",
    "Glide", "Decay", "Size", "Air", "Width", "Power", "Shimmer", "LFO 2 shape", "LFO 2 speed", "LFO 2 depth",
    "LFO 3 shape", "LFO 3 speed", "LFO 3 depth", "Seq on", "Seq BPM", "Seq beats", "Seq length", "Seq step 1",
    "Seq step 2", "Seq step 3", "Seq step 4", "Seq step 5", "Seq step 6", "Seq step 7", "Seq step 8", "Seq oct 1",
    "Seq oct 2", "Seq oct 3", "Seq oct 4", "Seq oct 5", "Seq oct 6", "Seq oct 7", "Seq oct 8", "Breathe",
    "Breath phrase", "Breath variety", "Inhale", "Breathing at once"};
static const char *const V_ID[DV_COUNT] = {"chord", "oct", "spread", "flutter", "wave", "pos", "swarm",
                                           "detune", "lpf", "res", "drive", "vol", "chorus", "vowel_on",
                                           "vowel1", "vowel2", "vmix", "vres", "lows", "stereo", "follow"};
static const char *const V_NAME[DV_COUNT] = {"Chord", "Octave", "Spread", "Flutter", "Wave", "Position", "Swarm",
                                             "Detune", "LPF", "Resonance", "Drive", "Volume", "Chorus", "Vowel on",
                                             "Vowel 1", "Vowel 2", "Vowel mix", "Vowel res", "Lows", "Stereo",
                                             "Follow"};
static const char *const X_ID[X_COUNT] = {"in_gain", "in_choir", "in_reverb", "in_dry", "singers", "sync"};
static const char *const X_NAME[X_COUNT] = {"Input gain", "Input to choir", "Input to reverb", "Input dry",
                                            "Singers", "Follow the song"};

static char vid[2][DV_COUNT][16], vname[2][DV_COUNT][20];
static vibe_param PL[NPARAM];
static const char *GROUP[NPARAM];

static int voice_of(int id) { return id >= DP_VOICE_BASE && id < DP_COUNT ? (id - DP_VOICE_BASE) / DV_COUNT : -1; }
static int dv_of(int id) { return id >= DP_VOICE_BASE && id < DP_COUNT ? (id - DP_VOICE_BASE) % DV_COUNT : -1; }

/* a parameter's name on the display */
static const char *label(int id)
{
    if (id >= DP_COUNT) {
        static const char *const XL[X_COUNT] = {"GAIN", "TO CHOIR", "TO REVERB", "DRY", "SINGERS", "SYNC"};
        return XL[id - DP_COUNT];
    }
    switch (dv_of(id)) {
    case DV_CHORD: return "CHORD";
    case DV_OCT: return "OCTAVE";
    case DV_SPREAD: return "SPREAD";
    case DV_FLUTTER: return "FLUTTER";
    case DV_WAVE: return "WAVE";
    case DV_POS: return "POSITION";
    case DV_SWARM: return voice_of(id) ? "CHOIR" : "SWARM";
    case DV_DETUNE: return "DETUNE";
    case DV_LPF: return "LOW-PASS";
    case DV_RES: return "RESONANCE";
    case DV_DRIVE: return "DRIVE";
    case DV_VOL: return "VOLUME";
    case DV_CHORUS: return "CHORUS";
    case DV_VOWEL_ON: return "VOWELS";
    case DV_VOWEL1: return "VOWEL 1";
    case DV_VOWEL2: return "VOWEL 2";
    case DV_VMIX: return "VOWEL MIX";
    case DV_VRES: return "VOWEL RES";
    case DV_LOWS: return "LOWS";
    case DV_STEREO: return "STEREO";
    case DV_FOLLOW: return "FOLLOW";
    default: break;
    }
    if (id >= DP_SEQ_DEG0 && id < DP_SEQ_DEG0 + DRONE_SEQ_STEPS) return "CHORD";
    if (id >= DP_SEQ_OCT0 && id < DP_SEQ_OCT0 + DRONE_SEQ_STEPS) return "OCTAVE";
    switch (id) {
    case DP_KEY: return "KEY";
    case DP_SCALE: return "SCALE";
    case DP_LFO_SHAPE: case DP_LFO2_SHAPE: case DP_LFO3_SHAPE: return "SHAPE";
    case DP_LFO_SPEED: case DP_LFO2_SPEED: case DP_LFO3_SPEED: return "SPEED";
    case DP_LFO_DEPTH: case DP_LFO2_DEPTH: case DP_LFO3_DEPTH: return "DEPTH";
    case DP_REVERB: return "REVERB";
    case DP_VOLUME: return "VOLUME";
    case DP_SPEED: return "MOTION";
    case DP_TUNE_REF: return "A4";
    case DP_JUST: return "TUNING";
    case DP_GLIDE: return "GLIDE";
    case DP_REV_DECAY: return "DECAY";
    case DP_VOICE_SIZE: return "SIZE";
    case DP_BREATH: return "AIR";
    case DP_WIDTH: return "WIDTH";
    case DP_POWER: return "DRONE";
    case DP_SHIMMER: return "SHIMMER";
    case DP_SEQ_ON: return "RUN";
    case DP_SEQ_BPM: return "BPM";
    case DP_SEQ_BEATS: return "BEATS";
    case DP_SEQ_LEN: return "LENGTH";
    case DP_BREATHE: return "BREATHE";
    case DP_BR_PHRASE: return "PHRASE";
    case DP_BR_VARIETY: return "VARIETY";
    case DP_BR_INHALE: return "INHALE";
    case DP_BR_ATONCE: return "AT ONCE";
    default: return "";
    }
}

static void hz_text(float f, char *b)
{
    if (f >= 1000.0f) {
        tfix(f / 1000.0f, 1, b);
        tcat(b, "k");
    } else {
        tint(ival(f), b);
    }
}

/* a scale degree as a Roman numeral, by its triad: IV major, vi minor, viio diminished, III+ augmented */
static void roman(int degree, char *b)
{
    int d = ((degree % 7) + 7) % 7, q = drone_triad_quality(ival(P[DP_SCALE]), d);
    tcpy(b, q == 1 || q == 2 ? ROMAN_L[d] : ROMAN[d], 8);
    if (q == 2) tcat(b, "o");
    else if (q == 3) tcat(b, "+");
}

static void pct(float v, char *b) { tint(ival(v * 100.0f), b); }

static void value_text(int id, float v, char *b)
{
    int i = ival(v);
    b[0] = 0;
    if (id >= DP_COUNT) {
        switch (id - DP_COUNT) {
        case X_IN_GAIN: tcpy(b, "x", 4); tfix(v, 2, b + 1); return;
        case X_SINGERS: tint(i, b); return;
        case X_SYNC: tcpy(b, i ? "ON" : "OFF", 8); return;
        default: pct(v, b); return;
        }
    }
    if (id >= DP_SEQ_DEG0 && id < DP_SEQ_DEG0 + DRONE_SEQ_STEPS) { roman(i, b); return; }
    if (id >= DP_SEQ_OCT0 && id < DP_SEQ_OCT0 + DRONE_SEQ_STEPS) { tcpy(b, i > 0 ? "+8" : i < 0 ? "-8" : "0", 4); return; }
    switch (dv_of(id)) {
    case DV_CHORD: tcpy(b, CHORD_N[i % DRONE_NUM_CHORDS], 16); return;
    case DV_OCT: if (i > 0) tcat(b, "+"); tint(i, b + (i > 0)); return;
    case DV_WAVE: tcpy(b, WAVE_N[i % DRONE_NUM_WAVES], 16); return;
    case DV_LPF: hz_text(30.0f * vd_exp2(v * 9.4f), b); return;
    case DV_LOWS: hz_text(20.0f * vd_pow(25.0f, v), b); return;
    case DV_VOWEL_ON: case DV_FOLLOW: tcpy(b, i ? "ON" : "OFF", 8); return;
    case DV_VOWEL1: case DV_VOWEL2: tcpy(b, VOWEL_N[i % DRONE_NUM_VOWELS], 8); return;
    case -1: break;
    default: pct(v, b); return;
    }
    switch (id) {
    case DP_KEY: tcpy(b, NOTE_N[i % 12], 8); return;
    case DP_SCALE: tcpy(b, SCALE_N[i % DRONE_NUM_SCALES], 16); return;
    case DP_LFO_SHAPE: case DP_LFO2_SHAPE: case DP_LFO3_SHAPE: tcpy(b, LFO_N[i % DRONE_NUM_LFO_SHAPES], 16); return;
    case DP_SEQ_ON: tcpy(b, i ? "RUN" : "STOP", 8); return;
    case DP_SEQ_BPM: case DP_SEQ_BEATS: case DP_SEQ_LEN: tint(i, b); return;
    case DP_LFO_SPEED: case DP_LFO2_SPEED: case DP_LFO3_SPEED: {
        float f = 0.02f * vd_exp2(v * 9.0f);
        if (f < 1.0f) { tfix(1.0f / f, 1, b); tcat(b, " s"); }
        else { tfix(f, 1, b); tcat(b, " Hz"); }
        return;
    }
    case DP_TUNE_REF: tfix(v, 1, b); return;
    case DP_JUST: tcpy(b, i ? "JUST" : "EQUAL", 8); return;
    case DP_GLIDE: case DP_BR_PHRASE: case DP_BR_INHALE: tfix(v, 1, b); tcat(b, " s"); return;
    case DP_REV_DECAY: tint(ival(2.0f * vd_pow(20.0f, v)), b); tcat(b, " s"); return;
    case DP_VOICE_SIZE: {
        int p = ival((vd_exp2((v - 0.5f) * 0.9f) - 1.0f) * 100.0f);
        if (p > 0) tcat(b, "+");
        tint(p, b + (p > 0));
        tcat(b, "%");
        return;
    }
    case DP_POWER: tcpy(b, i ? "ON" : "OFF", 8); return;
    default: pct(v, b); return;
    }
}

/* a parameter as an LFO's destination: "B LOW-PASS" */
static void dest_name(int id, char *b)
{
    b[0] = 0;
    if (voice_of(id) >= 0) tcpy(b, voice_of(id) ? "B " : "A ", 4);
    else if (id == DP_LFO_SPEED || id == DP_LFO_DEPTH) tcpy(b, "LFO 1 ", 8);
    else if (id == DP_LFO2_SPEED || id == DP_LFO2_DEPTH) tcpy(b, "LFO 2 ", 8);
    else if (id == DP_LFO3_SPEED || id == DP_LFO3_DEPTH) tcpy(b, "LFO 3 ", 8);
    tcat(b, label(id));
}

/* the parameters an LFO may move, in the order ROUTES offers them */
static const int16_t DEST[] = {DP_VOICE_SIZE, DP_REVERB, DP_SHIMMER, DP_REV_DECAY, DP_WIDTH, DP_SPEED, DP_BREATH,
                               DP_BREATHE, DP_BR_PHRASE, DP_LFO_SPEED, DP_LFO_DEPTH, DP_LFO2_SPEED, DP_LFO2_DEPTH,
                               DP_LFO3_SPEED, DP_LFO3_DEPTH, DP_SEQ_BPM,
                               VA(DV_POS), VA(DV_SWARM), VA(DV_DETUNE), VA(DV_FLUTTER), VA(DV_SPREAD), VA(DV_STEREO),
                               VA(DV_LPF), VA(DV_RES), VA(DV_DRIVE), VA(DV_VOL), VA(DV_CHORUS),
                               VB(DV_POS), VB(DV_SWARM), VB(DV_DETUNE), VB(DV_FLUTTER), VB(DV_SPREAD), VB(DV_STEREO),
                               VB(DV_LPF), VB(DV_RES), VB(DV_DRIVE), VB(DV_VOL), VB(DV_CHORUS), VB(DV_VMIX),
                               VB(DV_VRES), VB(DV_LOWS)};
#define NDEST ((int)(sizeof DEST / sizeof DEST[0]))

/* ---------------------------------------------------------------------------------------- the parameters --- */
static const char *group_of(int id)
{
    if (id >= DP_COUNT) return id == XP(X_SINGERS) || id == XP(X_SYNC) ? "GLOBAL · MAIN" : "INPUT · INPUT";
    int v = voice_of(id);
    if (v >= 0) {
        int d = dv_of(id);
        if (d <= DV_FLUTTER) return v ? "CHOIR · PITCH" : "SWARM · PITCH";
        if (d <= DV_DETUNE) return v ? "CHOIR · OSC" : "SWARM · OSC";
        if (d <= DV_VOL) return v ? "CHOIR · FILTER" : "SWARM · FILTER";
        if (d >= DV_VOWEL_ON && d <= DV_LOWS) return v ? "CHOIR · VOWEL" : "SWARM · VOWEL";
        return v ? "CHOIR · SPACE" : "SWARM · SPACE";
    }
    if (id >= DP_SEQ_DEG0 && id < DP_SEQ_OCT0 + DRONE_SEQ_STEPS) return "SEQ · STEPS";
    switch (id) {
    case DP_KEY: case DP_SCALE: case DP_TUNE_REF: case DP_JUST: return "GLOBAL · TUNING";
    case DP_VOLUME: case DP_GLIDE: case DP_SPEED: case DP_POWER: return "GLOBAL · MAIN";
    case DP_REVERB: case DP_REV_DECAY: case DP_SHIMMER: case DP_WIDTH: case DP_VOICE_SIZE: case DP_BREATH:
        return "GLOBAL · SPACE";
    case DP_LFO_SHAPE: case DP_LFO_SPEED: case DP_LFO_DEPTH: return "LFO · LFO 1";
    case DP_LFO2_SHAPE: case DP_LFO2_SPEED: case DP_LFO2_DEPTH: return "LFO · LFO 2";
    case DP_LFO3_SHAPE: case DP_LFO3_SPEED: case DP_LFO3_DEPTH: return "LFO · LFO 3";
    case DP_SEQ_ON: case DP_SEQ_BPM: case DP_SEQ_BEATS: case DP_SEQ_LEN: return "SEQ · TIME";
    default: return "CHOIR · BREATH";
    }
}

static const char *const *choices_of(int id, int *n)
{
    int d = dv_of(id);
    *n = 0;
    if (id >= DP_COUNT) { if (id == XP(X_SYNC)) { *n = 2; return C_ONOFF; } return 0; }
    if (id >= DP_SEQ_DEG0 && id < DP_SEQ_DEG0 + DRONE_SEQ_STEPS) { *n = 7; return ROMAN; }
    if (id >= DP_SEQ_OCT0 && id < DP_SEQ_OCT0 + DRONE_SEQ_STEPS) { *n = 3; return C_SOCT; }
    switch (d) {
    case DV_CHORD: *n = DRONE_NUM_CHORDS; return C_CHORD;
    case DV_OCT: *n = 5; return C_OCT;
    case DV_WAVE: *n = DRONE_NUM_WAVES; return C_WAVE;
    case DV_VOWEL1: case DV_VOWEL2: *n = DRONE_NUM_VOWELS; return C_VOWEL;
    case DV_VOWEL_ON: case DV_FOLLOW: *n = 2; return C_ONOFF;
    default: break;
    }
    switch (id) {
    case DP_KEY: *n = 12; return C_KEY;
    case DP_SCALE: *n = DRONE_NUM_SCALES; return C_SCALE;
    case DP_LFO_SHAPE: case DP_LFO2_SHAPE: case DP_LFO3_SHAPE: *n = DRONE_NUM_LFO_SHAPES; return C_LFO;
    case DP_JUST: *n = 2; return C_TUNING;
    case DP_POWER: case DP_SEQ_ON: *n = 2; return C_ONOFF;
    default: return 0;
    }
}

static void range_of(int id, float *lo, float *hi)
{
    if (id < DP_COUNT) { drone_param_range(id, lo, hi); return; }
    *lo = 0.0f;
    *hi = 1.0f;
    if (id == XP(X_IN_GAIN)) *hi = 4.0f;
    else if (id == XP(X_SINGERS)) { *lo = 1.0f; *hi = (float)DRONE_MAX_LAYERS; }
}
static int stepped(int id) { return id < DP_COUNT ? drone_param_stepped(id) : id == XP(X_SINGERS) || id == XP(X_SYNC); }

static void params_declare(void)
{
    for (int v = 0; v < 2; v++)
        for (int d = 0; d < DV_COUNT; d++) {
            tcpy(vid[v][d], v ? "b_" : "a_", 16);
            tcat(vid[v][d], V_ID[d]);
            tcpy(vname[v][d], v ? "B " : "A ", 20);
            tcat(vname[v][d], d == DV_SWARM && v ? "Choir" : V_NAME[d]);
        }
    for (int id = 0; id < NPARAM; id++) {
        vibe_param *p = &PL[id];
        float lo, hi;
        int n;
        range_of(id, &lo, &hi);
        if (id < DP_VOICE_BASE) { p->id = G_ID[id]; p->name = G_NAME[id]; }
        else if (id < DP_COUNT) { p->id = vid[voice_of(id)][dv_of(id)]; p->name = vname[voice_of(id)][dv_of(id)]; }
        else { p->id = X_ID[id - DP_COUNT]; p->name = X_NAME[id - DP_COUNT]; }
        p->min = lo;
        p->max = hi;
        p->def = id < DP_COUNT ? P[id] : X[id - DP_COUNT];
        p->unit = id == DP_TUNE_REF ? "Hz" : id == DP_SEQ_BPM ? "BPM" :
                  (id == DP_GLIDE || id == DP_BR_PHRASE || id == DP_BR_INHALE) ? "s" : "";
        p->choices = choices_of(id, &n);
        p->steps = n ? n : stepped(id) ? ival(hi - lo) + 1 : 0;
        GROUP[id] = group_of(id);
    }
    vibe_params(PL, NPARAM);
    vibe_param_groups(GROUP);
    vibe_editor_accent(0x61D6DB);
    vibe_editor_tab_color("GLOBAL", 0xEEEEF2);
    vibe_editor_tab_color("SWARM", 0xFAA84C);
    vibe_editor_tab_color("CHOIR", 0x61D6DB);
    vibe_editor_tab_color("LFO", 0xCC85FF);
    vibe_editor_tab_color("SEQ", 0xECC660);
    vibe_editor_tab_color("INPUT", 0xF29AD8);
    for (int id = 0; id < NPARAM; id++) {
        int n;
        const char *const *c = choices_of(id, &n);
        if (c) vibe_editor_control(id, n == 2 ? VIBE_CTL_TOGGLE : VIBE_CTL_MENU);
    }
    vibe_param_help(XP(X_IN_CHOIR), "How much of IN 1 / IN 2 is sung into the choir: through voice B's vowel bank, "
                                    "filter and chorus.");
    vibe_param_help(XP(X_IN_REVERB), "How much of the input goes into the shimmer reverb.");
    vibe_param_help(XP(X_IN_DRY), "The input itself on the output, as it comes in (0 when you hear it elsewhere).");
    vibe_param_help(XP(X_SINGERS), "Singers a chord tone, up to 24: SWARM / CHOIR fade them in up to this many.");
    vibe_param_help(XP(X_SYNC), "The chord sequencer follows the song position: the DAW's or a MIDI clock's.");
}

/* ---------------------------------------------------------------------------------------- changing it --- */
static int dirty;
static uint64_t dirty_at;
static void touched(void)
{
    dirty = 1;
    dirty_at = now();
}

/* a value from a knob, a key, a pad: into the engine (through the queue), the copy and the DAW */
static void pset(int id, float v)
{
    float lo, hi;
    range_of(id, &lo, &hi);
    v = clampf(v, lo, hi);
    if (stepped(id)) v = (float)ival(v);
    if (id >= DP_COUNT) {
        if (X[id - DP_COUNT] == v) return;
        X[id - DP_COUNT] = v;
    } else {
        if (P[id] == v) return;
        P[id] = v;
        if (!q_put(C_SET, id, 0, v)) resync = 1;
    }
    vibe_param_set(id, v);
    touched();
}

static void mset(int lfo, int id, float v)
{
    v = clampf(v, -1.0f, 1.0f);
    if (M[lfo][id] == v) return;
    M[lfo][id] = v;
    if (!q_put(C_MOD, id, lfo, v)) resync = 1;
    touched();
}

/* a whole sound: the copy now, the engine over `secs` */
static void morph_to(float secs)
{
    for (int id = 0; id < DP_COUNT; id++) pend_v[id] = P[id];
    for (int l = 0; l < NL; l++)
        for (int id = 0; id < DP_COUNT; id++) pend_m[l * DP_COUNT + id] = M[l][id];
    pend_secs = secs;
    morph_pending = 1;
}

/* ------------------------------------------------------------------------------------------- presets --- */
#define NUSER 8
#define NAME_LEN 16
typedef struct {
    char name[NAME_LEN];
    float v[DP_COUNT];
    float m[NL * DP_COUNT];
} patch_t;
#define USER_MAGIC 0x49535655u  /* "ISVU" */
typedef struct {
    uint32_t magic;
    uint16_t count, used;
    patch_t slot[NUSER];
} user_t;
#define STATE_MAGIC 0x49535653u /* "ISVS" */
typedef struct {
    uint32_t magic;
    uint16_t count, nx;
    int16_t preset;
    uint8_t page, link, inmode, rsv;
    char name[NAME_LEN];
    float v[DP_COUNT];
    float m[NL * DP_COUNT];
    float x[X_COUNT];
} state_t;

static user_t user;
static state_t st;
static float tv[DP_COUNT], tm[NL * DP_COUNT];
static int cur_preset = 1;
static char cur_name[NAME_LEN] = "";
static int inmode;                       /* IN 1/IN 2: LINE, MIC, HI-Z */

static int nfactory(void) { return drone_preset_count(); }
static int npresets(void) { return nfactory() + NUSER; }
static int preset_exists(int i)
{
    return i >= 0 && (i < nfactory() || (i < npresets() && (user.used >> (i - nfactory()) & 1u)));
}
static void preset_name(int i, char *b)
{
    if (i < nfactory()) tcpy(b, drone_preset_name(i), NAME_LEN);
    else tcpy(b, user.slot[i - nfactory()].name, NAME_LEN);
}

static void take_values(const float *v, const float *m)
{
    for (int id = 0; id < DP_COUNT; id++) {
        if (id == DP_POWER) continue;   /* a sound never switches the drone on or off */
        float lo, hi, x;
        drone_param_range(id, &lo, &hi);
        x = clampf(v[id], lo, hi);
        if (drone_param_stepped(id)) x = (float)ival(x);
        if (P[id] != x) {
            P[id] = x;
            vibe_param_set(id, x);
        }
    }
    for (int l = 0; l < NL; l++)
        for (int id = 0; id < DP_COUNT; id++) M[l][id] = clampf(m[l * DP_COUNT + id], -1.0f, 1.0f);
}

static void preset_values(int i, float *v, float *m)
{
    if (i < nfactory()) {
        drone_preset_get(i, v, m);
    } else {
        const patch_t *p = &user.slot[i - nfactory()];
        memcpy(v, p->v, sizeof p->v);
        memcpy(m, p->m, sizeof p->m);
    }
}

static void preset_load(int i)
{
    if (!preset_exists(i)) return;
    preset_values(i, tv, tm);
    take_values(tv, tm);
    morph_to(P[DP_GLIDE]);
    cur_preset = i;
    preset_name(i, cur_name);
    touched();
}

static void user_save(void) { vibe_store_write("user.bin", &user, sizeof user); }

static void store_user(int slot)
{
    patch_t *p = &user.slot[slot];
    char n[8];
    tcpy(p->name, "MY SOUND ", NAME_LEN);
    tint(slot + 1, n);
    tcat(p->name, n);
    memcpy(p->v, P, sizeof p->v);
    for (int l = 0; l < NL; l++) memcpy(p->m + l * DP_COUNT, M[l], sizeof M[l]);
    user.used |= (uint16_t)(1u << slot);
    user.magic = USER_MAGIC;
    user.count = DP_COUNT;
    user_save();
    cur_preset = nfactory() + slot;
    tcpy(cur_name, p->name, NAME_LEN);
}

static int ui_page_saved;
static void state_save(void)
{
    st.magic = STATE_MAGIC;
    st.count = DP_COUNT;
    st.nx = X_COUNT;
    st.preset = (int16_t)cur_preset;
    st.page = (uint8_t)ui_page_saved;
    st.link = (uint8_t)in_link;
    st.inmode = (uint8_t)inmode;
    tcpy(st.name, cur_name, NAME_LEN);
    memcpy(st.v, P, sizeof st.v);
    for (int l = 0; l < NL; l++) memcpy(st.m + l * DP_COUNT, M[l], sizeof M[l]);
    for (int k = 0; k < X_COUNT; k++) st.x[k] = X[k];
    vibe_store_write("state.bin", &st, sizeof st);
    dirty = 0;
}

static void state_load(void)
{
    int n = vibe_store_read("user.bin", &user, sizeof user);
    if (n != (int)sizeof user || user.magic != USER_MAGIC || user.count != DP_COUNT) memset(&user, 0, sizeof user);
    for (int k = 0; k < X_COUNT; k++) X[k] = X_DEF[k];
    n = vibe_store_read("state.bin", &st, sizeof st);
    if (n == (int)sizeof st && st.magic == STATE_MAGIC && st.count == DP_COUNT && st.nx == X_COUNT) {
        take_values(st.v, st.m);
        P[DP_POWER] = st.v[DP_POWER];
        for (int k = 0; k < X_COUNT; k++) X[k] = st.x[k];
        X[X_IN_DRY] = 0.0f;   /* (the input on the output never comes back by itself: a microphone could howl) */
        cur_preset = st.preset;
        tcpy(cur_name, st.name, NAME_LEN);
        ui_page_saved = st.page;
        in_link = st.link;
        inmode = st.inmode % 3;
        return;
    }
    cur_preset = nfactory() > 1 ? 1 : 0;   /* the first start: Monks in a Cave */
    preset_values(cur_preset, tv, tm);
    take_values(tv, tm);
    preset_name(cur_preset, cur_name);
    P[DP_POWER] = 1.0f;                   /* it plays at once */
}

/* ------------------------------------------------------------------------------------------------ the UI --- */
#define K_BG 0x0E0E12
#define K_PANEL 0x17171D
#define K_CELL 0x22222A
#define K_LINE 0x2E2E38
#define K_DIM 0x5A5A66
#define K_GRAY 0x9A9AA6
#define K_TEXT 0xE6E6EC
#define K_A 0xFAA84C
#define K_B 0x61D6DB
#define K_SEQ 0xECC660
#define K_FX 0xFF7A5C
#define K_IN 0xF29AD8
#define K_SCALE 0x76DE88
#define K_PLAY 0xEEEEF2
static const uint32_t LFO_COL[NL] = {0xCC85FF, 0xF27C9C, 0xA8D668};

enum { PG_PLAY, PG_SOUND, PG_VOWEL, PG_LFO, PG_IN, PG_FX, PG_SEQ, NPAGES };
/* knob specs: an engine id, or one of these */
#define K_CUR(x) (1000 + (x))            /* the voice chosen with A */
#define K_DEG 2000                       /* the step chosen: its degree */
#define K_SOCT 2001                      /*   … its octave */
#define K_LFOP(w) (3000 + (w))           /* the LFO shown: shape, speed, depth */
#define K_STEP (-10)                     /* the step chosen */
#define K_FOLLOW (-11)                   /* which voices follow the sequencer */
#define K_RLFO (-20)                     /* ROUTES: the LFO */
#define K_RDEST (-21)                    /*   … the destination */
#define K_RAMT (-22)                     /*   … how far it moves it */
#define K_SLOT (-30)                     /* SAVE: the slot */
#define K_NONE (-1)

/* soft key actions */
enum { A_NONE, A_TAB0, A_TAB1, A_TAB2, A_TAB3, A_POWER, A_VOWEL, A_OCTDN, A_OCTUP, A_SEQRUN, A_SAVE, A_PART,
       A_INPUT, A_INMODE, A_SYNC, A_CLEAR, A_STORE, A_CANCEL };

typedef struct { const char *name; int16_t k[4]; } tab_t;
typedef struct {
    const char *name, *key;              /* its name; its K key's caption */
    int ntabs;
    tab_t tab[4];
    uint8_t fk[6];
} page_t;

static const page_t PAGES[NPAGES] = {
    {"ISON", "", 3,
     {{"CHOIR", {VA(DV_CHORD), VB(DV_CHORD), VB(DV_VMIX), DP_REVERB}},
      {"VOWELS", {VA(DV_CHORD), VB(DV_CHORD), VB(DV_VMIX), DP_REVERB}},
      {"FIELD", {VA(DV_CHORD), VB(DV_CHORD), VB(DV_VMIX), DP_REVERB}}},
     {A_POWER, A_VOWEL, A_OCTDN, A_OCTUP, A_SEQRUN, A_SAVE}},
    {"SOUND", "SOUND", 4,
     {{"PITCH", {K_CUR(DV_CHORD), K_CUR(DV_OCT), K_CUR(DV_SPREAD), K_CUR(DV_FLUTTER)}},
      {"OSC", {K_CUR(DV_WAVE), K_CUR(DV_POS), K_CUR(DV_SWARM), K_CUR(DV_DETUNE)}},
      {"FILTER", {K_CUR(DV_LPF), K_CUR(DV_RES), K_CUR(DV_DRIVE), K_CUR(DV_VOL)}},
      {"SPACE", {K_CUR(DV_CHORUS), K_CUR(DV_STEREO), K_CUR(DV_LOWS), K_CUR(DV_FOLLOW)}}},
     {A_TAB0, A_TAB1, A_TAB2, A_TAB3, A_PART, A_POWER}},
    {"VOWEL", "VOWEL", 4,
     {{"VOWEL", {VB(DV_VOWEL1), VB(DV_VMIX), VB(DV_VOWEL2), VB(DV_VRES)}},
      {"VOICE", {VB(DV_VOWEL_ON), DP_VOICE_SIZE, DP_BREATH, VB(DV_LOWS)}},
      {"BREATH", {DP_BREATHE, DP_BR_PHRASE, DP_BR_INHALE, DP_BR_ATONCE}},
      {"SINGERS", {XP(X_SINGERS), VB(DV_SWARM), DP_BR_VARIETY, VB(DV_DETUNE)}}},
     {A_TAB0, A_TAB1, A_TAB2, A_TAB3, A_VOWEL, A_POWER}},
    {"LFO", "LFO", 4,
     {{"LFO 1", {K_LFOP(0), K_LFOP(1), K_LFOP(2), DP_SPEED}},
      {"LFO 2", {K_LFOP(0), K_LFOP(1), K_LFOP(2), DP_SPEED}},
      {"LFO 3", {K_LFOP(0), K_LFOP(1), K_LFOP(2), DP_SPEED}},
      {"ROUTES", {K_RLFO, K_RDEST, K_RAMT, DP_SPEED}}},
     {A_TAB0, A_TAB1, A_TAB2, A_TAB3, A_CLEAR, A_POWER}},
    {"INPUT", "IN", 2,
     {{"IN 1 MONO", {XP(X_IN_GAIN), XP(X_IN_CHOIR), XP(X_IN_REVERB), XP(X_IN_DRY)}},
      {"IN 1+2 STEREO", {XP(X_IN_GAIN), XP(X_IN_CHOIR), XP(X_IN_REVERB), XP(X_IN_DRY)}}},
     {A_INPUT, A_INMODE, A_TAB0, A_TAB1, A_VOWEL, A_POWER}},
    {"FX", "FX", 4,
     {{"REVERB", {DP_REVERB, DP_REV_DECAY, DP_SHIMMER, DP_WIDTH}},
      {"FIELD", {VA(DV_STEREO), VB(DV_STEREO), VA(DV_CHORUS), VB(DV_CHORUS)}},
      {"TUNE", {DP_KEY, DP_SCALE, DP_TUNE_REF, DP_JUST}},
      {"GLOBAL", {DP_GLIDE, DP_SPEED, DP_VOLUME, XP(X_SINGERS)}}},
     {A_TAB0, A_TAB1, A_TAB2, A_TAB3, A_SAVE, A_POWER}},
    {"SEQ", "SEQ", 2,
     {{"STEPS", {K_STEP, K_DEG, K_SOCT, DP_SEQ_LEN}},
      {"TIME", {DP_SEQ_ON, DP_SEQ_BPM, DP_SEQ_BEATS, K_FOLLOW}}},
     {A_TAB0, A_TAB1, A_SEQRUN, A_SYNC, A_SAVE, A_POWER}},
};

static struct {
    int page, tab[NPAGES], part, step, lfo, rlfo, rdest;
    int help, saving, slot, shift;
    int browse;                           /* B turned: the sound shown, loaded when B rests (-1: none) */
    uint64_t browse_at;
    char toast[40];
    uint64_t toast_at;
    float acc[4], acc_a, acc_b;           /* detents not yet a step */
    float mlo, mhi;                       /* the choir picture's pitch range, eased */
    char lab[VB_COUNT][8];                /* the captions the host has */
    uint32_t pad_col[VIBE_PADS];
    float pad_lvl[VIBE_PADS];
    int led_play;
} ui;

static uint32_t page_col(int pg)
{
    switch (pg) {
    case PG_SOUND: return ui.part ? K_B : K_A;
    case PG_VOWEL: return K_B;
    case PG_LFO: return ui.tab[PG_LFO] < 3 ? LFO_COL[ui.tab[PG_LFO]] : LFO_COL[ui.rlfo];
    case PG_IN: return K_IN;
    case PG_FX: return ui.tab[PG_FX] == 2 ? K_SCALE : K_FX;
    case PG_SEQ: return K_SEQ;
    default: return K_PLAY;
    }
}

static void toast(const char *s)
{
    tcpy(ui.toast, s, sizeof ui.toast);
    ui.toast_at = now() + 1;
}

static int knob_spec(int i)
{
    if (ui.saving) return i == 0 ? K_SLOT : K_NONE;
    return PAGES[ui.page].tab[ui.tab[ui.page]].k[i];
}

/* the parameter knob i stands for now (K_NONE for the ones drawn apart) */
static int knob_id(int i)
{
    int k = knob_spec(i);
    if (k >= 3000) return drone_lfo_param(ui.lfo, k - 3000);
    if (k == K_DEG) return DP_SEQ_DEG0 + ui.step;
    if (k == K_SOCT) return DP_SEQ_OCT0 + ui.step;
    if (k >= 1000) return VP(ui.part, k - 1000);
    if (k == K_RAMT) return K_NONE;
    return k;
}

static void open_tab(int t)
{
    const page_t *pg = &PAGES[ui.page];
    if (t < 0 || t >= pg->ntabs) return;
    ui.tab[ui.page] = t;
    if (ui.page == PG_LFO && t < 3) ui.lfo = t;
    if (ui.page == PG_IN) {
        in_link = t;
        vibe_input_link(t);
        touched();
    }
}

static void go(int pg)
{
    ui.saving = 0;
    if (ui.page == pg && pg != PG_PLAY) open_tab((ui.tab[pg] + 1) % PAGES[pg].ntabs);   /* the same key again: the next tab */
    ui.page = pg;
    ui_page_saved = pg;
    if (pg == PG_LFO && ui.tab[pg] < 3) ui.lfo = ui.tab[pg];
    if (pg == PG_IN) ui.tab[pg] = in_link;
}

static void power_toggle(void)
{
    pset(DP_POWER, P[DP_POWER] > 0.5f ? 0.0f : 1.0f);
    toast(P[DP_POWER] > 0.5f ? "DRONE ON" : "DRONE OFF");
}

static void octave_shift(int d)
{
    pset(VA(DV_OCT), P[VA(DV_OCT)] + (float)d);
    pset(VB(DV_OCT), P[VB(DV_OCT)] + (float)d);
    toast(d > 0 ? "BOTH VOICES AN OCTAVE UP" : "BOTH VOICES AN OCTAVE DOWN");
}

static void input_on(void)
{
    vibe_input_mode(0, inmode);
    vibe_input_mode(1, inmode);
    vibe_input_link(in_link);
    vibe_request(VIBE_REQ_AUDIO_INPUT);
    toast("INPUT ON – SING OR PLAY INTO IT");
}

static int follow_value(void) { return (P[VA(DV_FOLLOW)] > 0.5f) + 2 * (P[VB(DV_FOLLOW)] > 0.5f); }

/* a step of a knob */
static void knob_turn(int i, float det)
{
    int k = knob_spec(i), id;
    float step;
    if (k == K_NONE) return;
    ui.acc[i] += det;
    if (k == K_SLOT || k == K_STEP || k == K_FOLLOW || k == K_RLFO || k == K_RDEST) {
        int s = (int)ui.acc[i];
        if (!s) return;
        ui.acc[i] -= (float)s;
        if (k == K_SLOT) ui.slot = ((ui.slot + s) % NUSER + NUSER) % NUSER;
        else if (k == K_STEP) ui.step = ((ui.step + s) % DRONE_SEQ_STEPS + DRONE_SEQ_STEPS) % DRONE_SEQ_STEPS;
        else if (k == K_RLFO) ui.rlfo = ((ui.rlfo + s) % NL + NL) % NL;
        else if (k == K_RDEST) ui.rdest = ((ui.rdest + s) % NDEST + NDEST) % NDEST;
        else {
            int f = ((follow_value() + s) % 4 + 4) % 4;
            pset(VA(DV_FOLLOW), (float)(f & 1));
            pset(VB(DV_FOLLOW), (float)(f >> 1));
        }
        return;
    }
    if (k == K_RAMT) {
        int d = DEST[ui.rdest];
        mset(ui.rlfo, d, M[ui.rlfo][d] + ui.acc[i] * (ui.shift ? 0.002f : 0.02f));
        ui.acc[i] = 0.0f;
        return;
    }
    id = knob_id(i);
    if (id < 0) return;
    float lo, hi, v = id < DP_COUNT ? P[id] : X[id - DP_COUNT];
    range_of(id, &lo, &hi);
    if (stepped(id) || id == DP_SEQ_BPM) {
        int s = (int)ui.acc[i];
        if (!s) return;
        ui.acc[i] -= (float)s;
        if (id == DP_KEY) { pset(id, (float)(((ival(v) + s) % 12 + 12) % 12)); return; }
        pset(id, v + (float)s);
        return;
    }
    step = (hi - lo) / (ui.shift ? 1000.0f : 100.0f);
    pset(id, v + ui.acc[i] * step);
    ui.acc[i] = 0.0f;
}

static void browse(float det)
{
    ui.acc_b += det;
    int s = (int)ui.acc_b;
    if (!s) return;
    ui.acc_b -= (float)s;
    int i = ui.browse >= 0 ? ui.browse : cur_preset, n = npresets(), dir = s > 0 ? 1 : -1;
    for (int k = 0; k < (s > 0 ? s : -s); k++) {
        int j = i;
        do j = (j + dir + n) % n; while (!preset_exists(j) && j != i);
        i = j;
    }
    ui.browse = i;
    ui.browse_at = now();
}

static void soft_key(int f)
{
    int a = ui.saving ? (f == 4 ? A_CANCEL : f == 5 ? A_STORE : A_NONE) : PAGES[ui.page].fk[f];
    switch (a) {
    case A_TAB0: case A_TAB1: case A_TAB2: case A_TAB3: open_tab(a - A_TAB0); break;
    case A_POWER: power_toggle(); break;
    case A_VOWEL:
        pset(VB(DV_VOWEL_ON), P[VB(DV_VOWEL_ON)] > 0.5f ? 0.0f : 1.0f);
        toast(P[VB(DV_VOWEL_ON)] > 0.5f ? "VOWELS ON" : "VOWELS OFF");
        break;
    case A_OCTDN: octave_shift(-1); break;
    case A_OCTUP: octave_shift(1); break;
    case A_SEQRUN:
        pset(DP_SEQ_ON, P[DP_SEQ_ON] > 0.5f ? 0.0f : 1.0f);
        toast(P[DP_SEQ_ON] > 0.5f ? "SEQUENCER RUNS" : "SEQUENCER STOPPED");
        break;
    case A_SAVE:
        ui.saving = 1;
        ui.slot = cur_preset >= nfactory() ? cur_preset - nfactory() : 0;
        break;
    case A_PART: ui.part = !ui.part; break;
    case A_INPUT: input_on(); break;
    case A_INMODE: {
        static const char *const MN[3] = {"INPUT: LINE", "INPUT: MIC", "INPUT: HI-Z (GUITAR)"};
        inmode = (inmode + 1) % 3;
        vibe_input_mode(0, inmode);
        vibe_input_mode(1, inmode);
        toast(MN[inmode]);
        touched();
        break;
    }
    case A_SYNC:
        pset(XP(X_SYNC), X[X_SYNC] > 0.5f ? 0.0f : 1.0f);
        toast(X[X_SYNC] > 0.5f ? "FOLLOWS THE SONG POSITION" : "RUNS ON ITS OWN TEMPO");
        break;
    case A_CLEAR:
        if (ui.tab[PG_LFO] == 3) mset(ui.rlfo, DEST[ui.rdest], 0.0f);
        else for (int i = 0; i < DP_COUNT; i++) mset(ui.lfo, i, 0.0f);
        toast("ROUTE CLEARED");
        break;
    case A_STORE: store_user(ui.slot); ui.saving = 0; toast("STORED"); break;
    case A_CANCEL: ui.saving = 0; break;
    default: break;
    }
}

static const char *fk_label(int a)
{
    switch (a) {
    case A_TAB0: case A_TAB1: case A_TAB2: case A_TAB3: {
        const char *n = PAGES[ui.page].tab[a - A_TAB0].name;
        if (ui.page == PG_IN) return a == A_TAB0 ? "MONO" : "STEREO";
        return n;
    }
    case A_POWER: return "DRONE";
    case A_VOWEL: return "VOWELS";
    case A_OCTDN: return "OCT -";
    case A_OCTUP: return "OCT +";
    case A_SEQRUN: return "SEQ";
    case A_SAVE: return "SAVE";
    case A_PART: return ui.part ? "TO A" : "TO B";
    case A_INPUT: return "IN ON";
    case A_INMODE: return inmode == 0 ? "LINE" : inmode == 1 ? "MIC" : "HI-Z";
    case A_SYNC: return "SYNC";
    case A_CLEAR: return "CLEAR";
    case A_STORE: return "STORE";
    case A_CANCEL: return "CANCEL";
    default: return "";
    }
}

static int fk_lit(int a)
{
    switch (a) {
    case A_TAB0: case A_TAB1: case A_TAB2: case A_TAB3: return ui.tab[ui.page] == a - A_TAB0;
    case A_POWER: return P[DP_POWER] > 0.5f;
    case A_VOWEL: return P[VB(DV_VOWEL_ON)] > 0.5f;
    case A_SEQRUN: return P[DP_SEQ_ON] > 0.5f;
    case A_SYNC: return X[X_SYNC] > 0.5f;
    case A_INPUT: return in_live;
    case A_STORE: return 1;
    default: return 0;
    }
}

/* ------------------------------------------------------------------------------------- the pads --- */
/* pads 1-8 (the top two rows): the sequencer's steps – a press plays from there; pads 9-16: the sounds */
static void pad_press(int p)
{
    if (p < DRONE_SEQ_STEPS) {
        ui.step = p;
        if (p >= ival(P[DP_SEQ_LEN])) pset(DP_SEQ_LEN, (float)(p + 1));
        if (P[DP_SEQ_ON] < 0.5f) pset(DP_SEQ_ON, 1.0f);
        q_put(C_LOCATE, p, 0, 0.0f);
    } else {
        int i = p - DRONE_SEQ_STEPS;
        if (preset_exists(i)) { preset_load(i); toast(cur_name); }
    }
}

static void pads_light(void)
{
    int step = E ? drone_get_seq_step(E) : -1, len = ival(P[DP_SEQ_LEN]);
    for (int p = 0; p < VIBE_PADS; p++) {
        uint32_t c;
        float l;
        if (p < DRONE_SEQ_STEPS) {
            c = K_SEQ;
            l = p == step ? 1.0f : p < len ? 0.25f : 0.04f;
            if (p == ui.step && ui.page == PG_SEQ && p != step) l = 0.5f;
        } else {
            int i = p - DRONE_SEQ_STEPS;
            c = i % 2 ? K_B : K_A;
            l = !preset_exists(i) ? 0.0f : i == cur_preset ? 1.0f : 0.18f;
        }
        if (c != ui.pad_col[p] || l != ui.pad_lvl[p]) {
            ui.pad_col[p] = c;
            ui.pad_lvl[p] = l;
            vibe_led_pad(p, c, l);
        }
    }
    int play = P[DP_POWER] > 0.5f;
    if (play != ui.led_play) {
        ui.led_play = play;
        vibe_led_button(VB_PLAY, 0x5ADC6E, play ? 1.0f : 0.0f);
    }
}

static void caption(int b, const char *s)
{
    if (b < 0 || b >= VB_COUNT) return;
    char t[8];
    tcpy(t, s, 8);
    for (int i = 0; i < 8; i++) {
        if (t[i] != ui.lab[b][i]) {
            tcpy(ui.lab[b], t, 8);
            vibe_label(b, t);
            return;
        }
        if (!t[i]) return;
    }
}

/* ---------------------------------------------------------------------------- what runs between --- */
static void pump(void)    /* the control flow's housekeeping: from every event and every draw */
{
    if (!E) return;
    drone_idle(E, 64);
    if (resync && !morph_pending) {   /* the queue was full once: the engine gets the whole sound again */
        morph_to(0.05f);
        resync = 0;
    }
    if (morph_pending && morph_taken == morph_sent) {
        VIBE_ACQUIRE();
        memcpy(morph_v, pend_v, sizeof morph_v);
        memcpy(morph_m, pend_m, sizeof morph_m);
        if (q_put(C_MORPH, 0, 0, pend_secs)) {
            morph_sent++;
            morph_pending = 0;
        }
    }
    if (ui.browse >= 0 && after(ui.browse_at, 0.35f)) {
        int b = ui.browse;
        ui.browse = -1;
        if (b != cur_preset) preset_load(b);
    }
    if (dirty && after(dirty_at, 2.0f)) state_save();
}

/* ------------------------------------------------------------------------------------------ init --- */
static uint16_t stage_fb[960 * 540];

void vibe_on_init(float sample_rate)
{
    SR = sample_rate > 1000.0f ? sample_rate : 48000.0f;
    ui.browse = -1;
    ui.mlo = 36.0f;
    ui.mhi = 84.0f;
    for (int p = 0; p < VIBE_PADS; p++) ui.pad_lvl[p] = -1.0f;
    ui.led_play = -1;
    state_load();
    if (ui_page_saved > 0 && ui_page_saved < NPAGES) ui.page = 0;   /* (always starts on the playing page) */
    ui.lfo = 0;
    float maxsr = SR > 192000.0f ? SR : 192000.0f;
    if (drone_mem_size(maxsr) > sizeof mem) maxsr = SR;
    E = drone_create_in(mem, sizeof mem, maxsr, SR);
    if (E) {
        for (int id = 0; id < DP_COUNT; id++) {
            drone_set_param(E, id, P[id]);
            for (int l = 0; l < NL; l++) drone_set_lfo_mod(E, l, id, M[l][id]);
        }
        drone_set_max_layers(E, ival(X[X_SINGERS]));
        singers_now = ival(X[X_SINGERS]);
        drone_prepare(E);
    }
    vibe_notes(VIBE_NOTES | VIBE_NOTES_OWN_OCTAVE);
    params_declare();
    vibe_input_link(in_link);
    vibe_stage(stage_fb, 960, 540, K_BG, 0);
}

/* ---------------------------------------------------------------------------------------- events --- */
static const char *const HELP_COMMON[] = {
    "KEYS / MIDI", "key of the drone", "PLAY / STOP", "drone on / off", "K1 - K6", "the six pages",
    "A", "voice (SEQ: step)", "B", "sound (SEQ: chord)", "DATA", "walk to a control", "OCT - / +", "both voices 8va",
    "PADS 1 - 8", "play from a step", "PADS 9 - 16", "eight sounds", "REC", "sequencer on / off",
    "RETURN", "the playing page", "SHIFT + ENC", "fine steps"};

static int tab_hit(int x)
{
    int n = PAGES[ui.page].ntabs, w = 460 / n;
    if (x < 10 || x >= 10 + w * n) return -1;
    return (x - 10) / w;
}

#define PIC_Y 72
#define PIC_H 126
#define COL_Y 202

static void seq_box(int i, int *x, int *y, int *w, int *h)
{
    *w = 54;
    *h = 88;
    *x = 10 + i * 58;
    *y = PIC_Y + 22;
}

void vibe_on_event(const vibe_event *e)
{
    int id, r = vf_event(e, &id);
    if (r == VF_PRESS && id >= 100 && id < 104) open_tab(id - 100);
    if (r != VF_NO) { pump(); return; }

    switch (e->type) {
    case VIBE_EV_NOTE:
        if (e->down) {
            pset(DP_KEY, (float)(e->id % 12));
            if (P[DP_POWER] < 0.5f) pset(DP_POWER, 1.0f);
            char t[16] = "KEY ";
            tcat(t, NOTE_N[e->id % 12]);
            toast(t);
        }
        break;
    case VIBE_EV_MIDI:
        if ((e->midi[0] & 0xF0) == 0xB0 && e->midi[1] == 1) pset(VB(DV_VMIX), (float)e->midi[2] / 127.0f);
        break;
    case VIBE_EV_PARAM:
        if (e->id < DP_COUNT) {
            float v = e->value, lo, hi;
            range_of(e->id, &lo, &hi);
            v = clampf(v, lo, hi);
            if (v != P[e->id]) {
                P[e->id] = v;
                if (!q_put(C_SET, e->id, 0, v)) resync = 1;
                touched();
            }
        } else if (e->id < NPARAM) {
            float lo, hi;
            range_of(e->id, &lo, &hi);
            X[e->id - DP_COUNT] = clampf(e->value, lo, hi);
            touched();
        }
        break;
    case VIBE_EV_ENCODER:
        if (e->id <= VE_4) knob_turn(e->id, e->value);
        else if (e->id == VE_A) {
            ui.acc_a += e->value;
            int s = (int)ui.acc_a;
            if (s) {
                ui.acc_a -= (float)s;
                if (ui.saving) ui.slot = ((ui.slot + s) % NUSER + NUSER) % NUSER;
                else if (ui.page == PG_SEQ) ui.step = ((ui.step + s) % DRONE_SEQ_STEPS + DRONE_SEQ_STEPS) % DRONE_SEQ_STEPS;
                else ui.part = s > 0;
            }
        } else if (e->id == VE_B) {
            if (ui.page == PG_SEQ && !ui.saving) {
                ui.acc_b += e->value;
                int s = (int)ui.acc_b;
                if (s) {
                    ui.acc_b -= (float)s;
                    pset(DP_SEQ_DEG0 + ui.step, (float)(((ival(P[DP_SEQ_DEG0 + ui.step]) + s) % 7 + 7) % 7));
                }
            } else {
                browse(e->value);
            }
        }
        break;
    case VIBE_EV_PAD:
        if (e->down) pad_press(e->id);
        break;
    case VIBE_EV_PEDAL:
        if (e->id == VIBE_PEDAL_SWITCH && e->down) power_toggle();
        else if (e->id == VIBE_PEDAL_EXPR) pset(VB(DV_VMIX), e->value);
        break;
    case VIBE_EV_BUTTON:
        if (e->id == VB_SHIFT) { ui.shift = e->down; break; }
        if (!e->down) break;
        if (e->id == VB_HOME) { ui.help = !ui.help; break; }
        if (e->id == VB_RETURN) {
            if (ui.help) ui.help = 0;
            else if (ui.saving) ui.saving = 0;
            else { ui.page = PG_PLAY; ui_page_saved = 0; }
            break;
        }
        ui.help = 0;
        if (e->id >= VB_K1 && e->id <= VB_K6) go(PG_SOUND + (e->id - VB_K1));
        else if (e->id >= VB_F1 && e->id <= VB_F6) soft_key(e->id - VB_F1);
        else if (e->id == VB_PLAY) power_toggle();
        else if (e->id == VB_STOP) { pset(DP_POWER, 0.0f); toast("DRONE OFF"); }
        else if (e->id == VB_REC) {
            pset(DP_SEQ_ON, P[DP_SEQ_ON] > 0.5f ? 0.0f : 1.0f);
            toast(P[DP_SEQ_ON] > 0.5f ? "SEQUENCER RUNS" : "SEQUENCER STOPPED");
        } else if (e->id == VB_OCT_DOWN) octave_shift(-1);
        else if (e->id == VB_OCT_UP) octave_shift(1);
        else if (e->id == VB_ENTER && ui.saving) soft_key(5);
        else if (e->id == VB_LEFT || e->id == VB_RIGHT) {
            int n = PAGES[ui.page].ntabs;
            open_tab((ui.tab[ui.page] + (e->id == VB_RIGHT ? 1 : n - 1)) % n);
        } else if (e->id == VB_MENU) go(ui.page == PG_SEQ ? PG_PLAY : ui.page + 1);
        break;
    case VIBE_EV_TOUCH:
        if (e->id == VIBE_TOUCH_DOWN && !ui.help) {
            int x = VIBE_TOUCH_X(e), y = VIBE_TOUCH_Y(e);
            if (y < 40) {                                    /* the voice letters in the header */
                if (x >= 150 && x < 178) ui.part = 0;
                else if (x >= 180 && x < 208) ui.part = 1;
            } else if (y < 68 && !ui.saving) {               /* the tab row */
                int t = tab_hit(x);
                if (t >= 0) open_tab(t);
            } else if (y < COL_Y && ui.page == PG_SEQ && !ui.saving) {   /* a step */
                for (int i = 0; i < DRONE_SEQ_STEPS; i++) {
                    int bx, by, bw, bh;
                    seq_box(i, &bx, &by, &bw, &bh);
                    if (x >= bx && x < bx + bw && y >= by && y < by + bh) ui.step = i;
                }
            } else if (y >= COL_Y && y < 282 && x >= 10 && x < 470 && !ui.saving) {   /* a switch among the values */
                int i = (x - 10) / 115, k = knob_id(i);
                if (k >= 0) {
                    float lo, hi;
                    range_of(k, &lo, &hi);
                    if (stepped(k) && lo == 0.0f && hi == 1.0f) pset(k, (k < DP_COUNT ? P[k] : X[k - DP_COUNT]) > 0.5f ? 0.0f : 1.0f);
                }
            }
        }
        break;
    case VIBE_EV_SAVE:
        state_save();
        break;
    default:
        break;
    }
    pump();
}

/* ----------------------------------------------------------------------------------------- audio --- */
static uint32_t morph_done_local;
static float g_in, g_dry;
static int sc_n;
static float sc_lo, sc_hi;
static float xl[VIBE_MAX_BLOCK], xr[VIBE_MAX_BLOCK];

static void audio_block(const float *i1, const float *i2, float *l, float *r, int n)
{
    float gin = X[X_IN_GAIN], gdry = X[X_IN_DRY], pk = 0.0f;
    const float *xi = 0, *xj = 0;
    if (i1) {
        float g = g_in, gs = (gin - g_in) / (float)n;
        const float *b = in_link && i2 ? i2 : i1;
        for (int s = 0; s < n; s++) {
            float a = i1[s], c = b[s];
            if (!(a == a)) a = 0.0f;   /* (NaN from outside: none) */
            if (!(c == c)) c = 0.0f;
            xl[s] = clampf(a, -2.0f, 2.0f) * g;
            xr[s] = clampf(c, -2.0f, 2.0f) * g;
            g += gs;
            float m = vd_absf(xl[s]) > vd_absf(xr[s]) ? vd_absf(xl[s]) : vd_absf(xr[s]);
            if (m > pk) pk = m;
            float mono = 0.5f * (xl[s] + xr[s]);
            if (mono < sc_lo) sc_lo = mono;
            if (mono > sc_hi) sc_hi = mono;
            if (++sc_n >= 64) {
                uint32_t w = sc_w;
                sc_mn[w % SCN] = (int8_t)(clampf(sc_lo, -1.0f, 1.0f) * 127.0f);
                sc_mx[w % SCN] = (int8_t)(clampf(sc_hi, -1.0f, 1.0f) * 127.0f);
                VIBE_RELEASE();
                sc_w = w + 1;
                sc_n = 0;
                sc_lo = 1.0f;
                sc_hi = -1.0f;
            }
        }
        xi = xl;
        xj = xr;
    }
    g_in = gin;
    drone_render_input(E, xi, xj, X[X_IN_CHOIR] * 1.6f, X[X_IN_REVERB] * 0.6f, l, r, n);
    if (xi && (gdry > 0.0f || g_dry > 0.0f)) {
        float g = g_dry, gs = (gdry - g_dry) / (float)n;
        for (int s = 0; s < n; s++) {
            l[s] = clampf(l[s] + xi[s] * g, -1.0f, 1.0f);
            r[s] = clampf(r[s] + xj[s] * g, -1.0f, 1.0f);
            g += gs;
        }
    }
    g_dry = gdry;
    float fall = (float)n / (SR * 0.4f), lo = 0.0f, ro = 0.0f;
    for (int s = 0; s < n; s++) {
        if (vd_absf(l[s]) > lo) lo = vd_absf(l[s]);
        if (vd_absf(r[s]) > ro) ro = vd_absf(r[s]);
    }
    lvl_out[0] = lo > lvl_out[0] - fall ? lo : lvl_out[0] - fall;
    lvl_out[1] = ro > lvl_out[1] - fall ? ro : lvl_out[1] - fall;
    lvl_in = pk > lvl_in - fall ? pk : lvl_in - fall;
}

void vibe_on_audio(const float *in, float *out_l, float *out_r, int frames)
{
    if (!E) {
        for (int s = 0; s < frames; s++) out_l[s] = out_r[s] = 0.0f;
        return;
    }
    /* the control flow's changes, in order */
    uint32_t w = qw;
    VIBE_ACQUIRE();
    for (uint32_t k = qr; k != w; k++) {
        const cmd_t *c = &Q[k % QN];
        switch (c->op) {
        case C_SET: drone_set_param(E, c->id, c->v); break;
        case C_MOD: drone_set_lfo_mod(E, c->lfo, c->id, c->v); break;
        case C_MORPH:
            drone_morph(E, morph_v, morph_m, c->v);
            VIBE_RELEASE();
            morph_done_local++;
            morph_taken = morph_done_local;
            break;
        case C_LOCATE: drone_seq_locate(E, (float)c->id * drone_get_effective(E, DP_SEQ_BEATS)); break;
        default: break;
        }
    }
    VIBE_RELEASE();
    qr = w;
    int sing = ival(X[X_SINGERS]);
    if (sing != singers_now) {
        drone_set_max_layers(E, sing);
        singers_now = sing;
    }
    /* the song position: the DAW's, or a MIDI clock's */
    const vibe_transport_info *t = vibe_transport();
    if (X[X_SYNC] > 0.5f && t && t->has) {
        if (t->bpm > 0.0f) drone_set_param(E, DP_SEQ_BPM, clampf(t->bpm, 20.0f, 200.0f));
        double loop = (double)drone_get_effective(E, DP_SEQ_BEATS) * (double)drone_get_effective(E, DP_SEQ_LEN);
        double b = t->beat > 0.0 ? t->beat : 0.0;
        if (loop >= 1.0) b -= (double)(long long)(b / loop) * loop;
        drone_seq_locate(E, (float)b);
        sync_bpm = t->bpm;
        synced = 1;
    } else {
        synced = 0;
    }
    const float *i2 = vibe_input(1);
    in_live = in != 0;
    for (int done = 0; done < frames;) {
        int n = frames - done > VIBE_MAX_BLOCK ? VIBE_MAX_BLOCK : frames - done;
        audio_block(in ? in + done : 0, i2 ? i2 + done : 0, out_l + done, out_r + done, n);
        done += n;
    }
}

/* -------------------------------------------------------------------------------------- pictures --- */
static float osc_midi[2][NOSC_MAX], osc_gain[2][NOSC_MAX], osc_cents[2][NOSC_MAX], osc_pan[2][NOSC_MAX];
static float osc_br[2][NOSC_MAX];
static int nosc;

static void read_engine(void)
{
    for (int v = 0; v < 2; v++) {
        nosc = drone_get_osc_state(E, v, osc_midi[v], osc_gain[v], osc_cents[v]);
        drone_get_osc_pan(E, v, osc_pan[v]);
        drone_get_osc_breath(E, v, osc_br[v]);
    }
}

static void dot(float x, float y, float r, uint32_t c, uint32_t bg, int ring)
{
    vg_circle(x, y, r * 1.9f, vg_mix(bg, c, 0.12f));
    vg_circle(x, y, r, c);
    if (ring && r > 2.0f) vg_circle(x, y, r - 1.6f, bg);
}

/* the choir as you hear it: every singer a dot – across, where it stands in the stereo field; up, the note it sings;
   its size, how loud; voice B's singers fade as they run out of breath and are rings while they breathe in */
static void draw_choir(int x, int y, int w, int h, float sc)
{
    float lo = 200.0f, hi = -200.0f;
    for (int v = 0; v < 2; v++)
        for (int i = 0; i < nosc; i++)
            if (osc_gain[v][i] > 0.0005f) {
                if (osc_midi[v][i] < lo) lo = osc_midi[v][i];
                if (osc_midi[v][i] > hi) hi = osc_midi[v][i];
            }
    if (hi >= lo) {
        lo -= 5.0f;
        hi += 5.0f;
        if (hi - lo < 24.0f) { float c = 0.5f * (hi + lo); lo = c - 12.0f; hi = c + 12.0f; }
        ui.mlo += (lo - ui.mlo) * 0.08f;
        ui.mhi += (hi - ui.mhi) * 0.08f;
    }
    float mlo = ui.mlo, mhi = ui.mhi;
    vg_rect(x, y, w, h, K_PANEL);
    for (int n = 0; n <= 127; n += 12) {      /* the C lines */
        float py = (float)(y + h) - ((float)n - mlo) / (mhi - mlo) * (float)h;
        if (py > (float)y + 2.0f && py < (float)(y + h - 2)) {
            vg_rect(x, (int)py, w, 1, K_CELL);
            char t[8] = "C";
            tint(n / 12 - 1, t + 1);
            vg_text(t, x + 4, (int)py - 15, sc > 1.5f ? VG_BOLD : VG_SMALL, K_DIM, VG_LEFT);
        }
    }
    vg_rect(x + w / 2, y, 1, h, K_CELL);
    vg_text("L", x + 6, y + h - 18, VG_SMALL, K_DIM, VG_LEFT);
    vg_text("R", x + w - 6, y + h - 18, VG_SMALL, K_DIM, VG_RIGHT);
    for (int v = 0; v < 2; v++) {
        float gmax = 0.0f;
        for (int i = 0; i < nosc; i++) if (osc_gain[v][i] > gmax) gmax = osc_gain[v][i];
        if (gmax <= 0.0f) continue;
        uint32_t col = v ? K_B : K_A;
        for (int i = 0; i < nosc; i++) {
            float g = osc_gain[v][i] / gmax;
            if (g < 0.01f) continue;
            float px = (float)x + (float)w * 0.5f + osc_pan[v][i] * (float)w * 0.46f + osc_cents[v][i] * 0.15f * sc;
            float py = (float)(y + h) - (osc_midi[v][i] + osc_cents[v][i] * 0.04f - mlo) / (mhi - mlo) * (float)h;
            float br = v ? osc_br[v][i] : 1.0f;
            float r = (1.3f + 4.2f * vd_sqrt(g)) * sc;
            uint32_t c = br < 0.0f ? col : vg_mix(K_DIM, col, 0.25f + 0.75f * clampf(br, 0.0f, 1.0f));
            dot(px, py, r, c, K_PANEL, br < 0.0f);
        }
    }
}

/* voice v's vowel bank: the five formants as one response, 60 Hz .. 6 kHz */
static void draw_spectrum(int x, int y, int w, int h, int v, float sc)
{
    float hz[5], amp[5], q[5];
    drone_get_formants(E, v, hz, amp, q);
    float on = drone_get_effective(E, VP(v, DV_VOWEL_ON));
    uint32_t col = v ? K_B : K_A;
    vg_rect(x, y, w, h, K_PANEL);
    static const float GRID[] = {100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f};
    static const char *const GN[] = {"100", "200", "500", "1k", "2k", "5k"};
    const float span = vd_log2(100.0f);
    for (int g = 0; g < 6; g++) {
        int gx = x + (int)(vd_log2(GRID[g] / 60.0f) / span * (float)w);
        vg_rect(gx, y, 1, h, K_CELL);
        vg_text(GN[g], gx + 3, y + h - 17, sc > 1.5f ? VG_BOLD : VG_SMALL, K_DIM, VG_LEFT);
    }
    float peak = 1e-6f;
    static float resp[1024];
    int step = sc > 1.5f ? 2 : 1, n = w / step;
    if (n > 1024) n = 1024;
    for (int c = 0; c < n; c++) {
        float f = 60.0f * vd_exp2((float)c / (float)n * span), s = 0.0f;
        for (int k = 0; k < 5; k++) {
            float d = f / hz[k] - hz[k] / f;
            s += amp[k] / vd_sqrt(1.0f + q[k] * q[k] * d * d);
        }
        resp[c] = s;
        if (s > peak) peak = s;
    }
    for (int c = 0; c < n; c++) {
        float db = 6.02f * vd_log2(resp[c] / peak + 1e-6f);
        float t = clampf((db + 40.0f) / 40.0f, 0.0f, 1.0f);
        int hh = (int)(t * (float)(h - 22));
        uint32_t cc = vg_mix(K_PANEL, col, (0.3f + 0.7f * t) * (0.35f + 0.65f * on));
        vg_rect(x + c * step, y + h - 20 - hh, step, hh, vg_mix(K_PANEL, cc, 0.55f));
        vg_rect(x + c * step, y + h - 20 - hh, step, 2 * (int)sc, cc);
    }
    for (int k = 0; k < 5; k++) {
        int fx = x + (int)(vd_log2(hz[k] / 60.0f) / span * (float)w);
        if (fx < x || fx >= x + w) continue;
        char t[8] = "F";
        tint(k + 1, t + 1);
        vg_text(t, fx, y + 4, sc > 1.5f ? VG_BOLD : VG_SMALL, K_GRAY, VG_CENTER);
    }
}

/* the stereo field seen from above: the listener at the bottom, A's swarm on the outer arc, B's choir on the inner */
static void draw_field(int x, int y, int w, int h, float sc)
{
    vg_rect(x, y, w, h, K_PANEL);
    float cx = (float)x + (float)w * 0.5f, cy = (float)(y + h - 10);
    float R = (float)h - 22.0f;
    if (R > (float)w * 0.45f) R = (float)w * 0.45f;
    for (int a = -70; a <= 70; a += 35) {
        float s = vd_sin((float)a / 360.0f), c = vd_sin((float)a / 360.0f + 0.25f);
        vg_line(cx, cy, cx + s * R * 1.05f, cy - c * R * 1.05f, 1.0f, K_CELL);
    }
    float wd = drone_get_effective(E, DP_WIDTH) / 0.7f;
    vg_text("WIDTH", x + 6, y + 4, sc > 1.5f ? VG_BOLD : VG_SMALL, K_DIM, VG_LEFT);
    vg_rect(x + 6, y + 22, (int)(60.0f * sc * clampf(wd / 1.43f, 0.0f, 1.0f)), 3, K_GRAY);
    vg_circle(cx, cy, 5.0f * sc, K_TEXT);
    for (int v = 0; v < 2; v++) {
        float gmax = 0.0f;
        for (int i = 0; i < nosc; i++) if (osc_gain[v][i] > gmax) gmax = osc_gain[v][i];
        if (gmax <= 0.0f) continue;
        uint32_t col = v ? K_B : K_A;
        float rr = R * (v ? 0.62f : 0.95f);
        for (int i = 0; i < nosc; i++) {
            float g = osc_gain[v][i] / gmax;
            if (g < 0.01f) continue;
            float ang = clampf(osc_pan[v][i] * wd, -1.2f, 1.2f) * 70.0f / 360.0f;
            float layer = (float)(i % DRONE_MAX_LAYERS) / (float)DRONE_MAX_LAYERS;
            float rad = rr * (0.92f + 0.12f * layer);
            float px = cx + vd_sin(ang) * rad, py = cy - vd_sin(ang + 0.25f) * rad;
            float br = v ? osc_br[v][i] : 1.0f;
            uint32_t c = br < 0.0f ? col : vg_mix(K_DIM, col, 0.25f + 0.75f * clampf(br, 0.0f, 1.0f));
            dot(px, py, (1.2f + 3.2f * vd_sqrt(g)) * sc, c, K_PANEL, br < 0.0f);
        }
    }
}

/* the keyboard: the notes voice v sings now */
static void draw_keys(int x, int y, int w, int h, int v)
{
    static float lit[128];
    memset(lit, 0, sizeof lit);
    float gmax = 0.0f;
    for (int i = 0; i < nosc; i++) if (osc_gain[v][i] > gmax) gmax = osc_gain[v][i];
    for (int i = 0; i < nosc; i++) {
        int n = ival(osc_midi[v][i]);
        if (n >= 0 && n < 128 && gmax > 0.0f) lit[n] += osc_gain[v][i] / gmax;
    }
    static const int WHITE[7] = {0, 2, 4, 5, 7, 9, 11};
    const int lo = 24, octs = 6, nw = octs * 7;
    float kw = (float)w / (float)nw;
    uint32_t col = v ? K_B : K_A;
    vg_rect(x, y, w, h, K_PANEL);
    for (int k = 0; k < nw; k++) {
        int n = lo + (k / 7) * 12 + WHITE[k % 7];
        float l = clampf(lit[n] * 0.5f, 0.0f, 1.0f);
        vg_rect(x + (int)(k * kw) + 1, y, (int)kw - 1, h, l > 0.0f ? vg_mix(0xC8C8D0, col, 0.4f + 0.6f * l) : 0xC8C8D0);
        if (l > 0.0f) vg_circle((float)x + ((float)k + 0.5f) * kw, (float)(y + h - 26), 3.5f, vg_mix(0x303038, col, 0.5f + 0.5f * l));
        if (k % 7 == 0 && k) {
            char t[8] = "C";
            tint(n / 12 - 1, t + 1);
            vg_text(t, x + (int)(k * kw) + (int)(kw / 2), y + h - 16, VG_SMALL, 0x303038, VG_CENTER);
        }
    }
    for (int k = 0; k < nw; k++) {
        int pc = WHITE[k % 7];
        if (pc == 4 || pc == 11) continue;
        int n = lo + (k / 7) * 12 + pc + 1;
        float l = clampf(lit[n] * 0.5f, 0.0f, 1.0f);
        vg_rect(x + (int)((k + 0.65f) * kw), y, (int)(kw * 0.7f), h * 6 / 10, l > 0.0f ? vg_mix(0x18181E, col, 0.4f + 0.6f * l) : 0x18181E);
        if (l > 0.0f) vg_circle((float)x + ((float)k + 1.0f) * kw, (float)(y + h * 6 / 10 - 8), 3.0f, col);
    }
}

static void draw_wave(int x, int y, int w, int h, int v)
{
    static float wave[480];
    float pos = drone_get_effective(E, VP(v, DV_POS));
    int n = w / 2;
    vg_rect(x, y, w, h, K_PANEL);
    vg_rect(x, y + h / 2, w, 1, K_CELL);
    uint32_t col = v ? K_B : K_A;
    for (int g = 2; g >= 0; g--) {
        float p = clampf(pos + (float)(g - 1) * 0.12f, 0.0f, 1.0f);
        drone_get_voice_wave(E, v, p, wave, n);
        float mx = 1e-6f;
        for (int i = 0; i < n; i++) if (vd_absf(wave[i]) > mx) mx = vd_absf(wave[i]);
        uint32_t c = g == 1 ? col : vg_mix(K_PANEL, col, 0.3f);
        for (int i = 1; i < n; i++)
            vg_line((float)(x + (i - 1) * 2), (float)(y + h / 2) - wave[i - 1] / mx * (float)(h / 2 - 6),
                    (float)(x + i * 2), (float)(y + h / 2) - wave[i] / mx * (float)(h / 2 - 6), g == 1 ? 2.0f : 1.0f, c);
    }
}

static void draw_filter(int x, int y, int w, int h, int v)
{
    float fc = 30.0f * vd_exp2(drone_get_effective(E, VP(v, DV_LPF)) * 9.4f);
    float res = drone_get_effective(E, VP(v, DV_RES)), q2 = 0.7f + res * res * 11.0f;
    uint32_t col = v ? K_B : K_A;
    const float span = vd_log2(1000.0f);
    vg_rect(x, y, w, h, K_PANEL);
    float py0 = 0.0f;
    for (int c = 0; c < w; c += 2) {
        float f = 20.0f * vd_exp2((float)c / (float)w * span), r = f / fc;
        float d1 = (1.0f - r * r), a1 = 1.0f / vd_sqrt(d1 * d1 + (r / 0.6f) * (r / 0.6f));
        float a2 = 1.0f / vd_sqrt(d1 * d1 + (r / q2) * (r / q2));
        float db = 6.02f * vd_log2(a1 * a2 / (1.0f + res * res * 1.5f) + 1e-6f);
        float t = clampf((db + 48.0f) / 66.0f, 0.0f, 1.0f);
        float py = (float)(y + h - 4) - t * (float)(h - 8);
        vg_rect(x + c, (int)py, 2, (y + h) - (int)py, vg_mix(K_PANEL, col, 0.25f));
        if (c) vg_line((float)(x + c - 2), py0, (float)(x + c), py, 2.0f, col);
        py0 = py;
    }
    char t[16];
    hz_text(fc, t);
    tcat(t, " Hz");
    vg_text(t, x + w - 8, y + 6, VG_MED, K_TEXT, VG_RIGHT);
}

/* the breaths over time: a row per singer of voice B, a column every 100 ms */
#define NH 230
static uint8_t br_hist[NH][NOSC_MAX];
static int br_w;
static uint64_t br_at;
static float lfo_hist[NL][NH];
static int lfo_w;
static uint64_t lfo_at;

static void record(void)
{
    if (after(br_at, 0.1f) || now() < br_at) {
        br_at = now();
        for (int i = 0; i < NOSC_MAX; i++) {
            float b = i < nosc ? osc_br[1][i] : 0.0f;
            br_hist[br_w % NH][i] = (uint8_t)(b < 0.0f ? 255 : (int)(clampf(b, 0.0f, 1.0f) * 250.0f));
        }
        br_w++;
    }
    if (after(lfo_at, 0.04f) || now() < lfo_at) {
        lfo_at = now();
        for (int l = 0; l < NL; l++) lfo_hist[l][lfo_w % NH] = drone_get_lfo_n(E, l);
        lfo_w++;
    }
}

static void draw_breaths(int x, int y, int w, int h)
{
    static int slots[NOSC_MAX];
    int ns = drone_breath_slots(E, 1, slots);
    vg_rect(x, y, w, h, K_PANEL);
    if (ns <= 0) { vg_text("NO SINGERS", x + w / 2, y + h / 2 - 8, VG_MED, K_DIM, VG_CENTER); return; }
    float rh = (float)h / (float)ns;
    int cw = w / NH > 1 ? w / NH : 2, cols = w / cw;
    for (int c = 0; c < cols && c < br_w; c++) {
        const uint8_t *col = br_hist[(br_w - 1 - c + NH * 4) % NH];
        int cx = x + w - (c + 1) * cw;
        for (int r = 0; r < ns; r++) {
            uint8_t b = col[slots[r]];
            uint32_t cc = b == 255 ? 0x7A3A5A : vg_mix(K_PANEL, K_B, 0.08f + 0.6f * (float)b / 250.0f);
            vg_rect(cx, y + (int)(r * rh), cw, rh < 1.0f ? 1 : (int)(rh + 0.99f), cc);
        }
    }
}

static void draw_singers(int x, int y, int w, int h)
{
    int layers = singers_now, nl = layers > 0 ? layers : 1;
    vg_rect(x, y, w, h, K_PANEL);
    float cw = (float)(w - 90) / (float)DRONE_MAX_LAYERS, rh = (float)(h - 30) / 5.0f;
    float gmax = 0.0f;
    for (int i = 0; i < nosc; i++) if (osc_gain[1][i] > gmax) gmax = osc_gain[1][i];
    for (int t = 0; t < 5; t++) {
        char s[12] = "TONE ";
        tint(t + 1, s + 5);
        vg_text(s, x + 8, y + 6 + (int)(t * rh), VG_SMALL, K_DIM, VG_LEFT);
        for (int l = 0; l < DRONE_MAX_LAYERS; l++) {
            int i = t * DRONE_MAX_LAYERS + l;   /* (the engine's order: tone by tone) */
            float px = (float)(x + 80) + ((float)l + 0.5f) * cw, py = (float)(y + 6) + ((float)t + 0.5f) * rh;
            float g = i < nosc && gmax > 0.0f ? osc_gain[1][i] / gmax : 0.0f;
            if (l >= nl) { vg_circle(px, py, 1.5f, K_CELL); continue; }
            float br = i < nosc ? osc_br[1][i] : 0.0f;
            uint32_t c = g > 0.01f ? vg_mix(K_DIM, K_B, 0.3f + 0.7f * clampf(br, 0.0f, 1.0f)) : K_LINE;
            dot(px, py, 2.0f + 3.0f * vd_sqrt(g), c, K_PANEL, br < 0.0f && g > 0.01f);
        }
        if (t == 0 && 6 <= DRONE_MAX_LAYERS) vg_rect(x + 80 + (int)(6.0f * cw), y + 2, 1, h - 28, K_LINE);
    }
    char s[48];
    tint(nl, s);
    tcat(s, " SINGERS A TONE  ·  THE FM-1 HAS ROOM FOR 6");
    vg_text(s, x + 8, y + h - 20, VG_SMALL, K_GRAY, VG_LEFT);
}

static void draw_lfo(int x, int y, int w, int h, int l)
{
    uint32_t col = LFO_COL[l];
    int shape = ival(P[drone_lfo_param(l, 0)]);
    vg_rect(x, y, w, h, K_PANEL);
    vg_rect(x, y + h / 2, w, 1, K_CELL);
    int pw = shape == 3 ? 0 : w * 3 / 5;
    if (shape != 3) {
        float py0 = 0.0f;
        for (int c = 0; c <= pw; c += 2) {
            float py = (float)(y + h / 2) - drone_lfo_shape(shape, (float)c / (float)pw) * (float)(h / 2 - 8);
            if (c) vg_line((float)(x + c - 2), py0, (float)(x + c), py, 2.0f, vg_mix(K_PANEL, col, 0.6f));
            py0 = py;
        }
        float ph = drone_get_lfo_phase_n(E, l);
        vg_circle((float)x + ph * (float)pw, (float)(y + h / 2) - drone_get_lfo_n(E, l) * (float)(h / 2 - 8), 5.0f, col);
    }
    /* what it did lately */
    float py0 = 0.0f;
    int hw = w - pw - 10, n = NH < lfo_w ? NH : lfo_w;
    float cx = n > 1 ? (float)hw / (float)(n - 1) : 0.0f;
    for (int c = 0; c < n; c++) {
        float v = lfo_hist[l][(lfo_w - n + c + NH * 4) % NH];
        float py = (float)(y + h / 2) - v * (float)(h / 2 - 8);
        if (c) vg_line((float)(x + pw + 10) + (float)(c - 1) * cx, py0, (float)(x + pw + 10) + (float)c * cx, py, 1.5f, col);
        py0 = py;
    }
    /* where it goes */
    int ny = y + 4;
    for (int d = 0; d < NDEST && ny < y + h - 16; d++) {
        float a = M[l][DEST[d]];
        if (a == 0.0f) continue;
        char t[28];
        dest_name(DEST[d], t);
        vg_text(t, x + 8, ny, VG_SMALL, K_GRAY, VG_LEFT);
        ny += 15;
    }
}

static void draw_routes(int x, int y, int w, int h)
{
    vg_rect(x, y, w, h, K_PANEL);
    int ny = y + 6, any = 0;
    for (int l = 0; l < NL; l++)
        for (int d = 0; d < NDEST; d++) {
            float a = M[l][DEST[d]];
            int sel = l == ui.rlfo && d == ui.rdest;
            if (a == 0.0f && !sel) continue;
            if (ny > y + h - 18) continue;
            char t[28], s[12] = "LFO ";
            any = 1;
            tint(l + 1, s + 4);
            if (sel) vg_rect(x + 2, ny - 2, w - 4, 18, K_CELL);
            vg_text(s, x + 10, ny, VG_BOLD, LFO_COL[l], VG_LEFT);
            dest_name(DEST[d], t);
            vg_text(t, x + 70, ny, VG_MED, sel ? K_TEXT : K_GRAY, VG_LEFT);
            int bx = x + 260, bw = w - 280;
            vg_rect(bx, ny + 6, bw, 3, K_LINE);
            int ax = (int)(a * (float)bw * 0.5f);
            vg_rect(ax > 0 ? bx + bw / 2 : bx + bw / 2 + ax, ny + 4, ax > 0 ? ax : -ax, 7, LFO_COL[l]);
            vg_rect(bx + bw / 2, ny + 2, 1, 11, K_DIM);
            ny += 19;
        }
    if (!any) vg_text("NO ROUTES YET – TURN 3 TO MOVE A DESTINATION", x + w / 2, y + h / 2 - 8, VG_MED, K_DIM, VG_CENTER);
}

static void draw_input(int x, int y, int w, int h)
{
    vg_rect(x, y, w, h, K_PANEL);
    if (!in_live) {
        vg_text("THE INPUT IS OFF", x + w / 2, y + 22, VG_BIG, K_IN, VG_CENTER);
        vg_text("F1 IN ON switches on IN 1 / IN 2 (in the browser: the microphone).", x + w / 2, y + 60, VG_SMALL,
                K_GRAY, VG_CENTER);
        vg_text("Sing or play the flute into it: the choir's vowels shape it, the reverb carries it.", x + w / 2,
                y + 78, VG_SMALL, K_GRAY, VG_CENTER);
        return;
    }
    uint32_t wpos = sc_w;
    VIBE_ACQUIRE();
    int n = w - 40 < SCN ? w - 40 : SCN, mid = y + h / 2 - 8;
    vg_rect(x, mid, w - 40, 1, K_CELL);
    for (int c = 0; c < n; c++) {
        uint32_t k = (wpos - (uint32_t)n + (uint32_t)c) % SCN;
        int a = sc_mn[k] * (h / 2 - 14) / 127, b = sc_mx[k] * (h / 2 - 14) / 127;
        vg_rect(x + c, mid - b, 1, b - a + 1, K_IN);
    }
    /* the meter */
    float lv = clampf(lvl_in, 0.0f, 1.0f);
    int mh = h - 30;
    vg_rect(x + w - 26, y + 6, 14, mh, K_CELL);
    vg_rect(x + w - 26, y + 6 + mh - (int)(lv * mh), 14, (int)(lv * mh), lv > 0.9f ? 0xF04640 : K_IN);
    char t[80] = "IN 1", pn[12];
    if (in_link) tcat(t, " + IN 2");
    tcat(t, "   >   CHOIR ");
    pct(X[X_IN_CHOIR], pn);
    tcat(t, pn);
    tcat(t, "%   >   REVERB ");
    pct(X[X_IN_REVERB], pn);
    tcat(t, pn);
    tcat(t, "%");
    vg_text(t, x + 8, y + h - 20, VG_SMALL, K_GRAY, VG_LEFT);
}

/* the twelve notes: the scale lit, the key marked, what A and B sing below */
static void draw_tune(int x, int y, int w, int h)
{
    int key = ival(P[DP_KEY]), scale = ival(P[DP_SCALE]), in_scale[12] = {0}, sing[2][12] = {{0}}, out[8];
    for (int d = 0; d < 7; d++) {
        int n = drone_degree_chord_semitones(scale, 0, d, out);
        if (n > 0) in_scale[((out[0] % 12) + 12) % 12] = 1;
    }
    for (int v = 0; v < 2; v++) {
        int n = drone_voice_semitones(E, v, out);
        for (int k = 0; k < n; k++) sing[v][((out[k] % 12) + 12) % 12] = 1;
    }
    vg_rect(x, y, w, h, K_PANEL);
    int cw = (w - 8) / 12;
    for (int i = 0; i < 12; i++) {
        int pc = (key + i) % 12, cx = x + 4 + i * cw;
        uint32_t c = i == 0 ? K_SCALE : in_scale[i] ? vg_mix(K_CELL, K_SCALE, 0.45f) : K_CELL;
        vg_round(cx + 2, y + 10, cw - 4, 48, 5, c);
        vg_text(NOTE_N[pc], cx + cw / 2, y + 22, VG_BIG, i == 0 ? 0x000000 : in_scale[i] ? K_TEXT : K_DIM, VG_CENTER);
        if (sing[0][i]) vg_round(cx + 6, y + 66, cw - 12, 10, 3, K_A);
        if (sing[1][i]) vg_round(cx + 6, y + 80, cw - 12, 10, 3, K_B);
    }
    char t[48];
    tcpy(t, P[DP_JUST] > 0.5f ? "JUST INTONATION ON THE KEY" : "EQUAL TEMPERAMENT", 48);
    vg_text(t, x + 8, y + h - 22, VG_SMALL, K_GRAY, VG_LEFT);
    vg_text("A", x + w - 40, y + h - 22, VG_BOLD, K_A, VG_LEFT);
    vg_text("B", x + w - 22, y + h - 22, VG_BOLD, K_B, VG_LEFT);
}

static void draw_seq(int x, int y, int w, int h)
{
    int playing = drone_get_seq_step(E), len = ival(P[DP_SEQ_LEN]), scale = ival(P[DP_SCALE]), key = ival(P[DP_KEY]);
    float prog = drone_get_seq_progress(E);
    vg_rect(x, y, w, h, K_PANEL);
    char t[64], n[12];
    if (P[DP_SEQ_ON] < 0.5f) tcpy(t, "STOPPED  ·  F3 OR REC STARTS IT", 64);
    else if (synced) {
        tcpy(t, "FOLLOWS THE SONG  ·  ", 64);
        tint(ival(sync_bpm), n);
        tcat(t, n);
        tcat(t, " BPM");
    } else {
        tcpy(t, "RUNS  ·  ", 64);
        tint(ival(drone_get_effective(E, DP_SEQ_BPM)), n);
        tcat(t, n);
        tcat(t, " BPM");
    }
    tcat(t, "  ·  ");
    tint(ival(P[DP_SEQ_BEATS]), n);
    tcat(t, n);
    tcat(t, " BEATS A STEP");
    vg_text(t, x + 8, y + 3, VG_SMALL, K_GRAY, VG_LEFT);
    for (int i = 0; i < DRONE_SEQ_STEPS; i++) {
        int bx, by, bw, bh, out[8];
        seq_box(i, &bx, &by, &bw, &bh);
        int on = i < len, deg = ival(P[DP_SEQ_DEG0 + i]), oct = ival(P[DP_SEQ_OCT0 + i]);
        uint32_t c = !on ? K_CELL : i == playing ? K_SEQ : vg_mix(K_CELL, K_SEQ, 0.22f);
        vg_round(bx, by, bw, bh, 6, c);
        if (i == ui.step) vg_frame(bx - 2, by - 2, bw + 4, bh + 4, 2, K_TEXT);
        roman(deg, t);
        vg_text(t, bx + bw / 2, by + 14, VG_BIG, i == playing ? 0x000000 : on ? K_TEXT : K_DIM, VG_CENTER);
        if (drone_degree_chord_semitones(scale, 4, deg, out) > 0) {
            vg_text(NOTE_N[((key + out[0]) % 12 + 12) % 12], bx + bw / 2, by + 44, VG_MED,
                    i == playing ? 0x202020 : on ? K_GRAY : K_DIM, VG_CENTER);
        }
        if (oct) vg_text(oct > 0 ? "+8" : "-8", bx + bw / 2, by + 64, VG_SMALL, i == playing ? 0x202020 : K_GRAY, VG_CENTER);
        if (i == playing) vg_rect(bx + 4, by + bh - 6, (int)((float)(bw - 8) * prog), 3, 0x000000);
        tint(i + 1, n);
        vg_text(n, bx + 4, by + 2, VG_SMALL, i == playing ? 0x202020 : K_DIM, VG_LEFT);
    }
}

static void draw_reverb(int x, int y, int w, int h)
{
    float T = 2.0f * vd_pow(20.0f, drone_get_effective(E, DP_REV_DECAY)), sh = drone_get_effective(E, DP_SHIMMER);
    float rv = drone_get_effective(E, DP_REVERB), span = 45.0f;
    vg_rect(x, y, w, h, K_PANEL);
    for (int s = 0; s <= 40; s += 10) {
        int gx = x + (int)((float)s / span * (float)w);
        char t[8];
        tint(s, t);
        tcat(t, " s");
        vg_rect(gx, y, 1, h, K_CELL);
        vg_text(t, gx + 3, y + h - 17, VG_SMALL, K_DIM, VG_LEFT);
    }
    for (int c = 0; c < w; c += 2) {
        float tt = (float)c / (float)w * span, a = vd_exp2(-tt / T * 9.97f) * (0.3f + 0.7f * rv);
        int hh = (int)(a * (float)(h - 26));
        vg_rect(x + c, y + h - 20 - hh, 2, hh, vg_mix(K_PANEL, K_FX, 0.2f + 0.6f * a));
        if (sh > 0.02f && ((c * 7919) % 97) < (int)(sh * 30.0f) && hh > 4)
            vg_circle((float)(x + c), (float)(y + h - 20 - hh / 2 - (c * 31) % (hh > 1 ? hh : 1) / 2), 1.5f, 0xFFE0A0);
    }
}

static void draw_picture(void)
{
    int x = 10, y = PIC_Y, w = 460, h = PIC_H, t = ui.tab[ui.page];
    if (ui.saving) {
        vg_rect(x, y, w, h, K_PANEL);
        vg_text("SAVE THE SOUND TO", x + 8, y + 4, VG_MED, K_TEXT, VG_LEFT);
        for (int s = 0; s < NUSER; s++) {
            int bx = x + 8 + (s % 4) * 112, by = y + 30 + (s / 4) * 46;
            char nm[NAME_LEN + 4], n[8];
            vg_round(bx, by, 104, 40, 5, s == ui.slot ? K_PLAY : K_CELL);
            tint(s + 1, n);
            vg_text(n, bx + 6, by + 3, VG_SMALL, s == ui.slot ? 0x000000 : K_DIM, VG_LEFT);
            tcpy(nm, user.used >> s & 1u ? user.slot[s].name : "EMPTY", NAME_LEN);
            vg_text(nm, bx + 52, by + 18, VG_SMALL, s == ui.slot ? 0x000000 : K_GRAY, VG_CENTER);
        }
        return;
    }
    switch (ui.page) {
    case PG_PLAY:
        if (t == 0) draw_choir(x, y, w, h, 1.0f);
        else if (t == 1) draw_spectrum(x, y, w, h, 1, 1.0f);
        else draw_field(x, y, w, h, 1.0f);
        break;
    case PG_SOUND:
        if (t == 0) draw_keys(x, y, w, h, ui.part);
        else if (t == 1) draw_wave(x, y, w, h, ui.part);
        else if (t == 2) draw_filter(x, y, w, h, ui.part);
        else draw_field(x, y, w, h, 1.0f);
        break;
    case PG_VOWEL:
        if (t <= 1) draw_spectrum(x, y, w, h, 1, 1.0f);
        else if (t == 2) draw_breaths(x, y, w, h);
        else draw_singers(x, y, w, h);
        if (t == 0) {
            char s[32];
            tcpy(s, VOWEL_N[ival(P[VB(DV_VOWEL1)]) % DRONE_NUM_VOWELS], 32);
            tcat(s, "  >  ");
            tcat(s, VOWEL_N[ival(P[VB(DV_VOWEL2)]) % DRONE_NUM_VOWELS]);
            vg_text(s, x + w - 8, y + 4, VG_BIG, K_B, VG_RIGHT);
        }
        break;
    case PG_LFO:
        if (t < 3) draw_lfo(x, y, w, h, t);
        else draw_routes(x, y, w, h);
        break;
    case PG_IN: draw_input(x, y, w, h); break;
    case PG_FX:
        if (t == 0) draw_reverb(x, y, w, h);
        else if (t == 1) draw_field(x, y, w, h, 1.0f);
        else if (t == 2) draw_tune(x, y, w, h);
        else draw_choir(x, y, w, h, 1.0f);
        break;
    case PG_SEQ: draw_seq(x, y, w, h); break;
    default: break;
    }
}

/* ----------------------------------------------------------------------------------------- the frame --- */
static void knob_text(int i, const char **name, char *val, float *frac, int *bip, float *eff)
{
    int k = knob_spec(i), id = knob_id(i);
    static const char *const FOLLOW_N[4] = {"NONE", "A", "B", "A + B"};
    *bip = 0;
    *eff = -1.0f;
    val[0] = 0;
    *frac = 0.0f;
    *name = "";
    if (k == K_NONE) return;
    if (k == K_SLOT) { *name = "SLOT"; tint(ui.slot + 1, val); *frac = (float)ui.slot / (NUSER - 1); return; }
    if (k == K_STEP) { *name = "STEP"; tint(ui.step + 1, val); *frac = (float)ui.step / (DRONE_SEQ_STEPS - 1); return; }
    if (k == K_FOLLOW) { int f = follow_value(); *name = "FOLLOW"; tcpy(val, FOLLOW_N[f], 12); *frac = (float)f / 3.0f; return; }
    if (k == K_RLFO) { *name = "LFO"; tcpy(val, "LFO ", 12); tint(ui.rlfo + 1, val + 4); *frac = (float)ui.rlfo / 2.0f; return; }
    if (k == K_RDEST) { *name = "MOVES"; dest_name(DEST[ui.rdest], val); *frac = (float)ui.rdest / (float)(NDEST - 1); return; }
    if (k == K_RAMT) {
        float a = M[ui.rlfo][DEST[ui.rdest]];
        *name = "AMOUNT";
        if (a > 0.0f) tcpy(val, "+", 4);
        tint(ival(a * 100.0f), val + (a > 0.0f));
        *frac = 0.5f + 0.5f * a;
        *bip = 1;
        return;
    }
    if (id < 0) return;
    float lo, hi, v = id < DP_COUNT ? P[id] : X[id - DP_COUNT];
    range_of(id, &lo, &hi);
    *name = label(id);
    value_text(id, v, val);
    *frac = hi > lo ? (v - lo) / (hi - lo) : 0.0f;
    *bip = lo < 0.0f;
    if (id < DP_COUNT && !stepped(id)) {
        float e = drone_get_effective(E, id);
        if (vd_absf(e - v) > (hi - lo) * 0.005f) *eff = (e - lo) / (hi - lo);
    }
    if (id == DP_SEQ_BPM && synced) {
        tcpy(val, "SONG ", 12);
        char n[8];
        tint(ival(sync_bpm), n);
        tcat(val, n);
    }
}

static void draw_values(uint32_t col)
{
    for (int i = 0; i < 4; i++) {
        int x0 = 10 + i * 115;
        const char *name;
        char val[32];
        float frac, eff;
        int bip;
        knob_text(i, &name, val, &frac, &bip, &eff);
        vg_round(x0, COL_Y, 111, 76, 6, K_PANEL);
        if (!name[0]) continue;
        frac = clampf(frac, 0.0f, 1.0f);
        vg_text(name, x0 + 8, COL_Y + 5, VG_SMALL, K_GRAY, VG_LEFT);
        vg_text(val, x0 + 8, COL_Y + 24, vg_text_width(val, VG_BIG) > 96 ? VG_MED : VG_BIG, K_TEXT, VG_LEFT);
        vg_rect(x0 + 8, COL_Y + 62, 95, 4, K_LINE);
        if (bip) {
            int c = x0 + 8 + 47, d = (int)((frac - 0.5f) * 95.0f);
            vg_rect(d > 0 ? c : c + d, COL_Y + 61, d > 0 ? d : -d, 6, col);
            vg_rect(c, COL_Y + 59, 1, 10, K_GRAY);
        } else {
            vg_rect(x0 + 8, COL_Y + 61, (int)(frac * 95.0f), 6, col);
        }
        if (eff >= 0.0f) vg_rect(x0 + 8 + (int)(clampf(eff, 0.0f, 1.0f) * 93.0f), COL_Y + 57, 2, 14, K_TEXT);
        vibe_led_ring(VE_1 + i, frac, bip);
        vibe_link_encoder(VE_1 + i, name, val);
    }
}

static void draw_header(uint32_t col)
{
    const page_t *pg = &PAGES[ui.page];
    vg_text(ui.saving ? "SAVE" : pg->name, 12, 7, VG_BIG, col, VG_LEFT);
    if (ui.page == PG_SOUND && !ui.saving) {
        vg_round(150, 8, 26, 24, 5, ui.part ? K_CELL : K_A);
        vg_text("A", 163, 12, VG_MED, ui.part ? K_DIM : 0x000000, VG_CENTER);
        vg_round(180, 8, 26, 24, 5, ui.part ? K_B : K_CELL);
        vg_text("B", 193, 12, VG_MED, ui.part ? 0x000000 : K_DIM, VG_CENTER);
    }
    char nm[NAME_LEN + 2];
    tcpy(nm, cur_name, NAME_LEN);
    if (ui.page == PG_PLAY) {
        char s[32];
        vg_text(nm, 200, 7, VG_BIG, K_TEXT, VG_CENTER);
        tcpy(s, NOTE_N[ival(P[DP_KEY]) % 12], 32);
        tcat(s, " ");
        tcat(s, SCALE_N[ival(P[DP_SCALE]) % DRONE_NUM_SCALES]);
        vg_text(s, 424, 11, VG_MED, K_SCALE, VG_RIGHT);
    } else {
        vg_text(nm, 300, 11, VG_MED, K_TEXT, VG_CENTER);
    }
    /* the output meter, and whether the drone is on */
    for (int c = 0; c < 2; c++) {
        float l = clampf(lvl_out[c], 0.0f, 1.0f);
        vg_rect(452 + c * 9, 6, 6, 28, K_CELL);
        vg_rect(452 + c * 9, 6 + 28 - (int)(l * 28.0f), 6, (int)(l * 28.0f), l > 0.95f ? 0xF04640 : 0x5ADC6E);
    }
    vg_circle(436, 20, 5, P[DP_POWER] > 0.5f ? 0x5ADC6E : K_LINE);
    vg_rect(0, 38, 480, 1, K_LINE);
}

static void draw_tabs(uint32_t col)
{
    const page_t *pg = &PAGES[ui.page];
    int n = pg->ntabs, w = 460 / n;
    if (ui.saving) return;
    for (int i = 0; i < n; i++) {
        int on = i == ui.tab[ui.page];
        vg_round(10 + i * w, 41, w - 6, 26, 5, on ? col : K_CELL);
        vg_text(pg->tab[i].name, 10 + i * w + (w - 6) / 2, 46, VG_BOLD, on ? 0x000000 : K_GRAY, VG_CENTER);
    }
}

static void draw_softkeys(uint32_t col)
{
    for (int f = 0; f < 6; f++) {
        int a = ui.saving ? (f == 4 ? A_CANCEL : f == 5 ? A_STORE : A_NONE) : PAGES[ui.page].fk[f];
        const char *s = fk_label(a);
        int lit = fk_lit(a);
        caption(VB_F1 + f, s);
        if (!s[0]) continue;
        vg_round(f * 80 + 3, 285, 74, 32, 5, lit ? col : K_CELL);
        vg_text(s, f * 80 + 40, 293, VG_BOLD, lit ? 0x000000 : K_TEXT, VG_CENTER);
    }
}

static void draw_overlays(void)
{
    char t[48];
    if (ui.browse >= 0) {
        preset_name(ui.browse, t);
        vg_round(70, PIC_Y + 36, 340, 54, 8, K_CELL);
        vg_frame(70, PIC_Y + 36, 340, 54, 2, K_PLAY);
        vg_text("B  ·  THE SOUND", 240, PIC_Y + 40, VG_SMALL, K_GRAY, VG_CENTER);
        vg_text(t, 240, PIC_Y + 56, VG_BIG, K_TEXT, VG_CENTER);
        return;
    }
    if (ui.toast_at && !after(ui.toast_at, 1.4f)) {
        int w = vg_text_width(ui.toast, VG_MED) + 40;
        vg_round(240 - w / 2, PIC_Y + 44, w, 34, 8, K_CELL);
        vg_text(ui.toast, 240, PIC_Y + 52, VG_MED, K_TEXT, VG_CENTER);
    }
}

static const char *help_rows[48];

void vibe_on_draw(uint16_t *fb)
{
    (void)fb;
    pump();
    vg_clear(K_BG);
    if (!E) {
        vg_text("ISON COULD NOT START", 240, 140, VG_BIG, K_FX, VG_CENTER);
        return;
    }
    read_engine();
    record();
    pads_light();
    for (int k = 0; k < 6; k++) caption(VB_K1 + k, PAGES[PG_SOUND + k].key);
    uint32_t col = page_col(ui.page);
    vibe_link_page(PAGES[ui.page].tab[ui.tab[ui.page]].name);
    if (ui.help) {
        int n = 0;
        for (int i = 0; i < 4; i++) {
            const char *name;
            char val[32];
            float f, e;
            int b;
            knob_text(i, &name, val, &f, &b, &e);
            static const char *const EN[4] = {"ENCODER 1", "ENCODER 2", "ENCODER 3", "ENCODER 4"};
            if (!name[0]) continue;
            help_rows[2 * n] = EN[i];
            help_rows[2 * n + 1] = name;
            n++;
        }
        for (int i = 0; i < (int)(sizeof HELP_COMMON / sizeof HELP_COMMON[0]) && n < 22; i += 2, n++) {
            help_rows[2 * n] = HELP_COMMON[i];
            help_rows[2 * n + 1] = HELP_COMMON[i + 1];
        }
        vg_controls(PAGES[ui.page].tab[ui.tab[ui.page]].name, help_rows, n);
        return;
    }
    draw_header(col);
    draw_tabs(col);
    draw_picture();
    draw_values(col);
    draw_softkeys(col);
    draw_overlays();
    /* FOCUS: everything on the display, one knob and one button away */
    vf_begin();
    if (!ui.saving) {
        int n = PAGES[ui.page].ntabs, w = 460 / n;
        for (int i = 0; i < n; i++) vf_button(100 + i, 10 + i * w, 41, w - 6, 26);
    }
    for (int i = 0; i < 4; i++)
        if (knob_spec(i) != K_NONE) vf_encoder(VE_1 + i, 10 + i * 115, COL_Y, 111, 76);
    for (int f = 0; f < 6; f++) vf_key(VB_F1 + f, f * 80 + 3, 285, 74, 32);
    vf_end(col);
}

/* the stage (plugin, Playground): the same pictures, big – nothing here that the display and the controls lack */
void vibe_on_stage(uint16_t *fb, int w, int h)
{
    (void)fb;
    vg_clear(K_BG);
    if (!E) return;
    char t[48];
    vg_text("ISON", 24, 12, VG_BIG | VG_X2, K_PLAY, VG_LEFT);
    vg_text(cur_name, w / 2, 12, VG_BIG | VG_X2, K_TEXT, VG_CENTER);
    tcpy(t, NOTE_N[ival(P[DP_KEY]) % 12], 48);
    tcat(t, " ");
    tcat(t, SCALE_N[ival(P[DP_SCALE]) % DRONE_NUM_SCALES]);
    vg_text(t, w - 24, 20, VG_MED | VG_X2, K_SCALE, VG_RIGHT);
    tcpy(t, "A  ", 48);
    tcat(t, CHORD_N[ival(P[VA(DV_CHORD)]) % DRONE_NUM_CHORDS]);
    vg_text(t, 24, 66, VG_MED | VG_X2, K_A, VG_LEFT);
    tcpy(t, "B  ", 48);
    tcat(t, CHORD_N[ival(P[VB(DV_CHORD)]) % DRONE_NUM_CHORDS]);
    if (P[VB(DV_VOWEL_ON)] > 0.5f) {
        tcat(t, "  ·  ");
        tcat(t, VOWEL_N[ival(P[VB(DV_VOWEL1)]) % DRONE_NUM_VOWELS]);
        tcat(t, " > ");
        tcat(t, VOWEL_N[ival(P[VB(DV_VOWEL2)]) % DRONE_NUM_VOWELS]);
    }
    vg_text(t, 330, 66, VG_MED | VG_X2, K_B, VG_LEFT);
    if (in_live) vg_text("IN", w - 24, 66, VG_MED | VG_X2, K_IN, VG_RIGHT);
    draw_choir(24, 106, w - 48, 250, 2.0f);
    draw_spectrum(24, 370, (w - 60) / 2, 150, 1, 2.0f);
    draw_field(36 + (w - 60) / 2, 370, (w - 60) / 2, 150, 2.0f);
    (void)h;
}
