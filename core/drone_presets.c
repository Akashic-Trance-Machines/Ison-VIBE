// Factory presets, shared by the macOS app and the FM-1 firmware.
#include "dronedsp.h"

#ifdef DRONE_NO_LIBC
void *memset(void *d, int c, __SIZE_TYPE__ n);
#else
#include <string.h>
#endif

#define A(x) (DP_VOICE_BASE + (x))
#define B(x) (DP_VOICE_BASE + DV_COUNT + (x))

typedef struct {
    int id;
    float v;
} Set;

static void apply(float *v, const Set *s, int n)
{
    for (int i = 0; i < n; i++) v[s[i].id] = s[i].v;
}
#define APPLY(v, arr) apply((v), (arr), (int)(sizeof(arr) / sizeof((arr)[0])))

static void p_init(float *v, float *m)
{
    memset(v, 0, sizeof(float) * DP_COUNT);
    memset(m, 0, sizeof(float) * DRONE_NUM_LFOS * DP_COUNT);
    static const Set g[] = {
        {DP_KEY, 2}, {DP_SCALE, 2}, {DP_LFO_SHAPE, 3}, {DP_LFO_SPEED, 0.3f}, {DP_LFO_DEPTH, 0.6f},
        {DP_REVERB, 0.55f}, {DP_VOLUME, 0.7f}, {DP_SPEED, 0.5f}, {DP_TUNE_REF, 440}, {DP_JUST, 1},
        {DP_GLIDE, 3}, {DP_REV_DECAY, 0.6f}, {DP_VOICE_SIZE, 0.5f}, {DP_BREATH, 0.2f}, {DP_WIDTH, 0.7f},
        {DP_POWER, 1}, {DP_SHIMMER, 0},
        // LFO 2 a slow random drift, LFO 3 a sine: both ready, routed to nothing
        {DP_LFO2_SHAPE, 3}, {DP_LFO2_SPEED, 0.15f}, {DP_LFO2_DEPTH, 0.5f},
        {DP_LFO3_SHAPE, 0}, {DP_LFO3_SPEED, 0.35f}, {DP_LFO3_DEPTH, 0.5f},
        // the sequencer: I IV V vi, a chord every 4 beats at 60 BPM (off)
        {DP_SEQ_ON, 0}, {DP_SEQ_BPM, 60}, {DP_SEQ_BEATS, 4}, {DP_SEQ_LEN, 4},
        {DP_SEQ_DEG0, 0}, {DP_SEQ_DEG0 + 1, 3}, {DP_SEQ_DEG0 + 2, 4}, {DP_SEQ_DEG0 + 3, 5},
        {DP_SEQ_DEG0 + 4, 0}, {DP_SEQ_DEG0 + 5, 3}, {DP_SEQ_DEG0 + 6, 4}, {DP_SEQ_DEG0 + 7, 0},
        // breathing: off; when on, phrases of about 12 s, a fifth of the singers breathing at once
        {DP_BREATHE, 0}, {DP_BR_PHRASE, 12}, {DP_BR_VARIETY, 0.4f}, {DP_BR_INHALE, 1.5f}, {DP_BR_ATONCE, 0.2f},
    };
    static const Set a[] = {
        {A(DV_CHORD), 2}, {A(DV_OCT), -1}, {A(DV_SPREAD), 0.25f}, {A(DV_FLUTTER), 0.3f}, {A(DV_WAVE), 1},
        {A(DV_POS), 0.4f}, {A(DV_SWARM), 0.5f}, {A(DV_DETUNE), 0.3f}, {A(DV_LPF), 0.55f}, {A(DV_RES), 0.15f},
        {A(DV_DRIVE), 0.15f}, {A(DV_VOL), 0.6f}, {A(DV_CHORUS), 0.3f}, {A(DV_VOWEL_ON), 0}, {A(DV_VOWEL1), 3},
        {A(DV_VOWEL2), 0}, {A(DV_VMIX), 0.5f}, {A(DV_VRES), 0.5f}, {A(DV_LOWS), 0.5f}, {A(DV_STEREO), 0.55f},
        {A(DV_FOLLOW), 0}, // voice A holds the key's root (a pedal) while B follows the chords
    };
    static const Set b[] = {
        {B(DV_CHORD), 0}, {B(DV_OCT), 0}, {B(DV_SPREAD), 0.2f}, {B(DV_FLUTTER), 0.35f}, {B(DV_WAVE), 2},
        {B(DV_POS), 0.65f}, {B(DV_SWARM), 0.5f}, {B(DV_DETUNE), 0.25f}, {B(DV_LPF), 0.85f}, {B(DV_RES), 0.1f},
        {B(DV_DRIVE), 0.1f}, {B(DV_VOL), 0.7f}, {B(DV_CHORUS), 0.25f}, {B(DV_VOWEL_ON), 1}, {B(DV_VOWEL1), 3},
        {B(DV_VOWEL2), 0}, {B(DV_VMIX), 0.4f}, {B(DV_VRES), 0.55f}, {B(DV_LOWS), 0.5f}, {B(DV_STEREO), 0.7f},
        {B(DV_FOLLOW), 1},
    };
    APPLY(v, g);
    APPLY(v, a);
    APPLY(v, b);
    m[B(DV_VMIX)] = 0.8f;
}

static void p_monks(float *v, float *m)
{
    p_init(v, m);
    static const Set s[] = {
        {DP_KEY, 2}, {DP_SCALE, 2}, {DP_LFO_SHAPE, 3}, {DP_LFO_SPEED, 0.22f}, {DP_LFO_DEPTH, 0.9f},
        {DP_REVERB, 0.85f}, {DP_REV_DECAY, 0.85f}, {DP_SPEED, 0.35f}, {DP_BREATH, 0.3f}, {DP_SHIMMER, 0.15f},
        {DP_BREATHE, 0.6f}, {DP_BR_PHRASE, 14}, // the monks breathe in turn
        {B(DV_STEREO), 0.8f},
        {A(DV_CHORD), 1}, {A(DV_OCT), -1}, {A(DV_WAVE), 1}, {A(DV_POS), 0.25f}, {A(DV_SWARM), 0.3f},
        {A(DV_DETUNE), 0.15f}, {A(DV_LPF), 0.4f}, {A(DV_VOL), 0.45f}, {A(DV_CHORUS), 0.2f},
        {B(DV_CHORD), 0}, {B(DV_OCT), 0}, {B(DV_WAVE), 2}, {B(DV_POS), 0.75f}, {B(DV_SWARM), 0.6f},
        {B(DV_DETUNE), 0.2f}, {B(DV_FLUTTER), 0.45f}, {B(DV_VOWEL_ON), 1}, {B(DV_VOWEL1), 3},
        {B(DV_VOWEL2), 0}, {B(DV_VMIX), 0.5f}, {B(DV_VRES), 0.75f}, {B(DV_LOWS), 0.6f}, {B(DV_LPF), 0.9f},
        {B(DV_VOL), 0.8f}, {B(DV_CHORUS), 0.2f},
    };
    APPLY(v, s);
    m[B(DV_VMIX)] = 1.0f;
    m[DP_COUNT + DP_VOICE_SIZE] = 0.35f; // LFO 2 (random): the singers grow and shrink
}

static void p_overtone(float *v, float *m)
{
    p_init(v, m);
    static const Set s[] = {
        {DP_KEY, 9}, {DP_SCALE, 5}, {DP_LFO_SHAPE, 0}, {DP_LFO_SPEED, 0.12f}, {DP_LFO_DEPTH, 1},
        {DP_REVERB, 0.7f}, {DP_REV_DECAY, 0.7f}, {DP_SHIMMER, 0.1f},
        {A(DV_CHORD), 1}, {A(DV_OCT), -1}, {A(DV_WAVE), 0}, {A(DV_POS), 0.1f}, {A(DV_VOL), 0.3f},
        {A(DV_LPF), 0.35f},
        {B(DV_CHORD), 0}, {B(DV_OCT), -1}, {B(DV_WAVE), 2}, {B(DV_POS), 0.9f}, {B(DV_SWARM), 0.2f},
        {B(DV_DETUNE), 0.1f}, {B(DV_FLUTTER), 0.2f}, {B(DV_VOWEL_ON), 1}, {B(DV_VOWEL1), 4},
        {B(DV_VOWEL2), 2}, {B(DV_VMIX), 0.5f}, {B(DV_VRES), 0.95f}, {B(DV_LOWS), 0.55f}, {B(DV_LPF), 1},
        {B(DV_VOL), 0.85f}, {B(DV_DRIVE), 0.25f},
    };
    APPLY(v, s);
    m[B(DV_VMIX)] = 1.0f;
}

static void p_shruti(float *v, float *m)
{
    p_init(v, m);
    static const Set s[] = {
        {DP_KEY, 0}, {DP_SCALE, 0}, {DP_LFO_SHAPE, 2}, {DP_LFO_SPEED, 0.28f}, {DP_LFO_DEPTH, 0.5f},
        {DP_REVERB, 0.45f}, {A(DV_STEREO), 0.4f},
        {A(DV_CHORD), 3}, {A(DV_OCT), -1}, {A(DV_WAVE), 3}, {A(DV_POS), 0.35f}, {A(DV_SWARM), 0.4f},
        {A(DV_DETUNE), 0.3f}, {A(DV_LPF), 0.6f}, {A(DV_VOL), 0.7f},
        {B(DV_CHORD), 2}, {B(DV_OCT), 0}, {B(DV_WAVE), 3}, {B(DV_POS), 0.6f}, {B(DV_VOWEL_ON), 0},
        {B(DV_LPF), 0.7f}, {B(DV_VOL), 0.5f},
    };
    APPLY(v, s);
    memset(m, 0, sizeof(float) * DRONE_NUM_LFOS * DP_COUNT);
    m[A(DV_VOL)] = 0.35f;
    m[B(DV_VOL)] = 0.35f;
    m[A(DV_LPF)] = 0.2f;
}

static void p_glass(float *v, float *m)
{
    p_init(v, m);
    static const Set s[] = {
        {DP_KEY, 4}, {DP_SCALE, 4}, {DP_LFO_SHAPE, 1}, {DP_LFO_SPEED, 0.25f},
        {DP_REVERB, 0.75f}, {DP_REV_DECAY, 0.75f}, {DP_WIDTH, 1}, {DP_SHIMMER, 0.35f}, {DP_BREATHE, 0.4f},
        {A(DV_STEREO), 0.9f}, {B(DV_STEREO), 0.9f},
        {A(DV_CHORD), 4}, {A(DV_OCT), 0}, {A(DV_SPREAD), 0.5f}, {A(DV_WAVE), 4}, {A(DV_POS), 0.3f},
        {A(DV_SWARM), 0.6f}, {A(DV_LPF), 0.7f}, {A(DV_VOL), 0.45f}, {A(DV_CHORUS), 0.5f},
        {B(DV_CHORD), 10}, {B(DV_OCT), 0}, {B(DV_SPREAD), 0.6f}, {B(DV_WAVE), 2}, {B(DV_POS), 0.5f},
        {B(DV_SWARM), 0.9f}, {B(DV_DETUNE), 0.35f}, {B(DV_VOWEL1), 2}, {B(DV_VOWEL2), 1},
        {B(DV_VRES), 0.4f}, {B(DV_CHORUS), 0.4f},
    };
    APPLY(v, s);
    m[A(DV_POS)] = 0.6f;
}

// Accompaniment presets: only root, fifth and octave, so the drone never clashes with
// the flute; everything sits below the flute's register.
static void p_kaval(float *v, float *m)
{
    p_init(v, m);
    static const Set s[] = {
        {DP_KEY, 2}, {DP_SCALE, 8}, {DP_JUST, 1}, {DP_LFO_SHAPE, 3}, {DP_LFO_SPEED, 0.25f},
        {DP_LFO_DEPTH, 0.7f}, {DP_REVERB, 0.55f}, {DP_REV_DECAY, 0.65f}, {DP_SPEED, 0.4f}, {DP_BREATH, 0.2f},
        {DP_SHIMMER, 0.08f}, {A(DV_STEREO), 0.5f}, {B(DV_STEREO), 0.7f},
        // tanpura-like buzz on D-A
        {A(DV_CHORD), 2}, {A(DV_OCT), -1}, {A(DV_SPREAD), 0.15f}, {A(DV_FLUTTER), 0.25f}, {A(DV_WAVE), 3},
        {A(DV_POS), 0.55f}, {A(DV_SWARM), 0.45f}, {A(DV_DETUNE), 0.2f}, {A(DV_LPF), 0.6f}, {A(DV_RES), 0.15f},
        {A(DV_DRIVE), 0.2f}, {A(DV_VOL), 0.55f}, {A(DV_CHORUS), 0.2f},
        // low choir on D2 + D3, slowly changing vowel
        {B(DV_CHORD), 1}, {B(DV_OCT), 0}, {B(DV_SPREAD), 0}, {B(DV_FLUTTER), 0.35f}, {B(DV_WAVE), 2},
        {B(DV_POS), 0.6f}, {B(DV_SWARM), 0.5f}, {B(DV_DETUNE), 0.2f}, {B(DV_VOWEL_ON), 1}, {B(DV_VOWEL1), 3},
        {B(DV_VOWEL2), 0}, {B(DV_VMIX), 0.45f}, {B(DV_VRES), 0.6f}, {B(DV_LOWS), 0.55f}, {B(DV_LPF), 0.8f},
        {B(DV_RES), 0.05f}, {B(DV_DRIVE), 0.1f}, {B(DV_VOL), 0.6f}, {B(DV_CHORUS), 0.2f},
    };
    APPLY(v, s);
    memset(m, 0, sizeof(float) * DRONE_NUM_LFOS * DP_COUNT);
    m[B(DV_VMIX)] = 0.8f;
    m[A(DV_POS)] = 0.25f;
}

static void p_flute(float *v, float *m)
{
    p_init(v, m);
    // G minor pentatonic = G Bb C D F: drone on G-D, all five notes fit
    static const Set s[] = {
        {DP_KEY, 7}, {DP_SCALE, 1}, {DP_JUST, 1}, {DP_LFO_SHAPE, 1}, {DP_LFO_SPEED, 0.2f},
        {DP_LFO_DEPTH, 0.5f}, {DP_REVERB, 0.65f}, {DP_REV_DECAY, 0.75f}, {DP_SPEED, 0.35f}, {DP_BREATH, 0.25f},
        {DP_SHIMMER, 0.1f}, {A(DV_STEREO), 0.6f}, {B(DV_STEREO), 0.75f},
        // soft, round fifth G1-D2
        {A(DV_CHORD), 2}, {A(DV_OCT), -1}, {A(DV_SPREAD), 0}, {A(DV_FLUTTER), 0.2f}, {A(DV_WAVE), 0},
        {A(DV_POS), 0.15f}, {A(DV_SWARM), 0.5f}, {A(DV_DETUNE), 0.25f}, {A(DV_LPF), 0.5f}, {A(DV_RES), 0.1f},
        {A(DV_DRIVE), 0.05f}, {A(DV_VOL), 0.6f}, {A(DV_CHORUS), 0.35f},
        // humming choir on G2, breathing between "oo" and "oh"
        {B(DV_CHORD), 0}, {B(DV_OCT), 0}, {B(DV_SPREAD), 0}, {B(DV_FLUTTER), 0.3f}, {B(DV_WAVE), 2},
        {B(DV_POS), 0.45f}, {B(DV_SWARM), 0.6f}, {B(DV_DETUNE), 0.25f}, {B(DV_VOWEL_ON), 1}, {B(DV_VOWEL1), 4},
        {B(DV_VOWEL2), 3}, {B(DV_VMIX), 0.5f}, {B(DV_VRES), 0.45f}, {B(DV_LOWS), 0.5f}, {B(DV_LPF), 0.7f},
        {B(DV_RES), 0.05f}, {B(DV_DRIVE), 0.05f}, {B(DV_VOL), 0.55f}, {B(DV_CHORUS), 0.3f},
    };
    APPLY(v, s);
    memset(m, 0, sizeof(float) * DRONE_NUM_LFOS * DP_COUNT);
    m[B(DV_VMIX)] = 0.9f;
    m[B(DV_VOL)] = 0.15f;
}

static const struct {
    const char *name;
    void (*fn)(float *, float *);
} PRESETS[] = {
    {"Init", p_init},
    {"Monks in a Cave", p_monks},
    {"Overtone Singer", p_overtone},
    {"Shruti Box", p_shruti},
    {"Glass Choir", p_glass},
    {"Kaval D Hijaz", p_kaval},
    {"Flute G Minor", p_flute},
};

int drone_preset_count(void) { return (int)(sizeof(PRESETS) / sizeof(PRESETS[0])); }

const char *drone_preset_name(int i)
{
    if (i < 0 || i >= drone_preset_count()) return "";
    return PRESETS[i].name;
}

void drone_preset_get(int i, float *values, float *mods)
{
    if (i < 0 || i >= drone_preset_count()) i = 0;
    PRESETS[i].fn(values, mods);
}
