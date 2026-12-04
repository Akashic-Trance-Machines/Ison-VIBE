// Drone Synth DSP core.
//
// Signal flow per voice:
//   30 wavetable oscillators (5 chord tones x 6 swarm layers), each with its own place in the
//   stereo field -> left and right "singers" -> a vowel bank each (5 parallel zero-delay
//   band-passes; the lows bypass it) -> mid/side width -> 24 dB low-pass -> drive -> volume -> chorus
// Both voices -> reverb (with shimmer) -> master volume -> limiter.
//
// Changes move: when a chord, octave, key, sequencer step or wave changes, each oscillator in turn
// (at its own moment within the glide time) hands its old note to a "ghost" that fades out while it
// fades in with the new one. A wave change builds the new table into the voice's second bank
// (drone_idle, outside the audio callback); ghosts keep reading the old one until they are gone.
// A preset change (drone_morph) moves every continuous parameter over the glide time.
//
// Portable: float only, no libm with DRONE_NO_LIBM, no libc with DRONE_NO_LIBC, one memory block.

#include "dronedsp.h"

#ifdef DRONE_NO_LIBC // (the FM-1: no libc headers; the BSP has memset / memcpy)
void *memset(void *d, int c, __SIZE_TYPE__ n);
void *memcpy(void *d, const void *s, __SIZE_TYPE__ n);
#else
#include <string.h>
#endif

// ---------------------------------------------------------------------------
// Maths

#ifdef DRONE_NO_LIBM
#include "fastmath.h"
#define D_SIN fm_sinf
#define D_COS fm_cosf
#define D_TAN fm_tanf
#define D_EXP fm_expf
#define D_EXP2 fm_exp2f
#define D_LOG fm_logf
#define D_POW fm_powf
#define D_SQRT fm_sqrtf
#define D_TANH fm_tanhf
#define D_FLOOR fm_floorf
#define D_FABS fm_fabsf
#else
#include <math.h>
#define D_SIN sinf
#define D_COS cosf
#define D_TAN tanf
#define D_EXP expf
#define D_EXP2 exp2f
#define D_LOG logf
#define D_POW powf
#define D_SQRT sqrtf
#define D_TANH tanhf
#define D_FLOOR floorf
#define D_FABS fabsf
#endif

#if defined(DRONE_SINGLE_CORE)
// One core (the FM-1: the audio interrupt and the main loop): a volatile access with a compiler barrier
// keeps the wavetable writes before the state that publishes them; no atomics library needed.
static inline int st_load(const int *p)
{
    int v = *(const volatile int *)p;
    __asm__ volatile("" ::: "memory");
    return v;
}
static inline void st_store(int *p, int v)
{
    __asm__ volatile("" ::: "memory");
    *(volatile int *)p = v;
}
#define ST_LOAD(p) st_load(p)
#define ST_STORE(p, v) st_store((p), (v))
#elif defined(__GNUC__) || defined(__clang__)
#define ST_LOAD(p) __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define ST_STORE(p, v) __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#else
#define ST_LOAD(p) (*(volatile int *)(p))
#define ST_STORE(p, v) (*(volatile int *)(p) = (v))
#endif

#define PI_F 3.14159265358979f
#define TWO_PI_F 6.28318530717959f

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static inline int d_round(float x) { return (int)D_FLOOR(x + 0.5f); }
static inline float smooth3(float x) { return x * x * (3.0f - 2.0f * x); }

static float d_atan(float x)
{
    int inv = 0;
    float s = 1.0f;
    if (x < 0.0f) {
        x = -x;
        s = -1.0f;
    }
    if (x > 1.0f) {
        x = 1.0f / x;
        inv = 1;
    }
    float x2 = x * x;
    float r = x * (0.9998660f + x2 * (-0.3302995f + x2 * (0.1801410f + x2 * (-0.0851330f + x2 * 0.0208351f))));
    if (inv) r = 0.5f * PI_F - r;
    return s * r;
}

// ---------------------------------------------------------------------------
// Sizes

#ifndef DRONE_GHOSTS
#define DRONE_GHOSTS 48    // per voice: oscillators fading out with an old note or wave (the FM-1: 8)
#endif
#define NGHOST DRONE_GHOSTS
#define NT DRONE_NUM_WAVES
#define NF 8       // wavetable frames (position)
#define NL 8       // mip levels
#define MAXH 128   // harmonics in level 0
#define SIN_N 512
#define NTONES 5
#define NUNI DRONE_MAX_LAYERS
#define NOSC (NTONES * NUNI)
#define NBUS 2     // left and right "singers", each through its own vowel bank
#define NFORM DRONE_NUM_FORMANTS
#define NLFO DRONE_NUM_LFOS
#define CTRL 32
#define RV_N 8

static const int LV_BITS[NL] = {9, 8, 7, 6, 6, 6, 6, 6};       // table size 2^bits
static const int LV_HARM[NL] = {128, 64, 32, 16, 8, 4, 2, 1};
static const int LV_OFF[NL] = {0, 513, 770, 899, 964, 1029, 1094, 1159};
#define FRAME_LEN 1224                                         // sum of (size + 1)
#define BANK_LEN (NF * FRAME_LEN)

// ---------------------------------------------------------------------------
// Musical tables

static const int SCALES[DRONE_NUM_SCALES][7] = {
    {0, 2, 4, 5, 7, 9, 11}, // major
    {0, 2, 3, 5, 7, 8, 10}, // minor
    {0, 2, 3, 5, 7, 9, 10}, // dorian
    {0, 1, 3, 5, 7, 8, 10}, // phrygian
    {0, 2, 4, 6, 7, 9, 11}, // lydian
    {0, 2, 4, 5, 7, 9, 10}, // mixolydian
    {0, 2, 3, 5, 7, 8, 11}, // harmonic minor
    {0, 1, 4, 5, 7, 8, 11}, // bhairav
    {0, 1, 4, 5, 7, 8, 10}, // hijaz
    {0, 1, 3, 6, 7, 8, 11}, // todi
};

// Chords as scale degrees (0 = root, 7 = octave).
static const int CHORD_N[DRONE_NUM_CHORDS] = {1, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 4};
static const int CHORD_DEG[DRONE_NUM_CHORDS][NTONES] = {
    {0, 0, 0, 0, 0}, // unison
    {0, 7, 0, 0, 0}, // octave
    {0, 4, 0, 0, 0}, // fifth
    {0, 4, 7, 0, 0}, // fifth + octave
    {0, 2, 4, 0, 0}, // triad
    {0, 1, 4, 0, 0}, // sus2
    {0, 3, 4, 0, 0}, // sus4
    {0, 2, 4, 5, 0}, // 6th
    {0, 2, 4, 6, 0}, // 7th
    {0, 3, 4, 6, 0}, // 7sus4
    {0, 2, 4, 8, 0}, // add9
    {0, 2, 4, 6, 8}, // 9th
    {0, 3, 6, 9, 0}, // quartal
};

static const float JUST[12] = {
    1.0f, 16.0f / 15.0f, 9.0f / 8.0f, 6.0f / 5.0f, 5.0f / 4.0f, 4.0f / 3.0f,
    45.0f / 32.0f, 3.0f / 2.0f, 8.0f / 5.0f, 5.0f / 3.0f, 9.0f / 5.0f, 15.0f / 8.0f,
};

// Bass-voice formants: A E I O U, then EU (ø), UU (y), AO (ɔ), M (hum).
static const float VOW_F[DRONE_NUM_VOWELS][NFORM] = {
    {600, 1040, 2250, 2450, 2750},
    {400, 1620, 2400, 2800, 3100},
    {250, 1750, 2600, 3050, 3340},
    {400, 750, 2400, 2600, 2900},
    {350, 600, 2400, 2675, 2950},
    {380, 1400, 2300, 2700, 3000},
    {260, 1600, 2100, 2800, 3200},
    {500, 800, 2400, 2600, 2900},
    {250, 1100, 2100, 2800, 3300},
};
static const float VOW_DB[DRONE_NUM_VOWELS][NFORM] = {
    {0, -7, -9, -9, -20},
    {0, -12, -9, -12, -18},
    {0, -30, -16, -22, -28},
    {0, -11, -21, -20, -40},
    {0, -20, -32, -28, -36},
    {0, -14, -18, -20, -32},
    {0, -22, -20, -24, -32},
    {0, -8, -20, -20, -36},
    {0, -26, -30, -34, -40},
};
static const float VOW_BW[DRONE_NUM_VOWELS][NFORM] = {
    {60, 70, 110, 120, 130},
    {40, 80, 100, 120, 120},
    {60, 90, 100, 120, 120},
    {40, 80, 100, 120, 120},
    {40, 80, 100, 120, 120},
    {50, 80, 100, 120, 120},
    {50, 80, 100, 120, 120},
    {50, 80, 100, 120, 120},
    {60, 100, 120, 130, 140},
};

// Swarm layer patterns: the first six by hand (what the FM-1 plays), more made from them (layers_init).
static const float DET6[6] = {0.0f, 1.0f, -1.0f, 0.5f, -0.5f, 0.25f};
static const float W6[6] = {0.0f, -1.0f, 1.0f, 2.0f, -2.0f, 1.5f};
static const float PAN6[6] = {0.0f, -0.9f, 0.9f, -0.45f, 0.45f, -0.7f};
static float DET_U[NUNI], W_U[NUNI], PAN_U[NUNI];
static const float W_T[NTONES] = {0.0f, 1.0f, 0.0f, 1.0f, 1.5f};
static const float BUS_SIZE[NBUS] = {0.96f, 1.05f};
// Stereo places (DV_STEREO scales them): the layers fan out, the chord tones sit apart.
static const float PAN_T[NTONES] = {0.0f, 0.35f, -0.35f, 0.6f, -0.6f};

// Breathing: a singer sings a phrase, lets go, breathes in (silent), comes in again.
#define BR_RELEASE 0.8f
#define BR_ATTACK 0.6f

// Reverb geometry (seconds).
static const float RV_LEN[RV_N] = {0.0323f, 0.0403f, 0.0503f, 0.0598f, 0.0728f, 0.0854f, 0.0989f, 0.1120f};
static const float AP_LEN[2][4] = {{0.0047f, 0.0036f, 0.0127f, 0.0093f}, {0.0051f, 0.0033f, 0.0119f, 0.0101f}};
static const float RV_MOD_HZ[4] = {0.11f, 0.17f, 0.23f, 0.31f};
#define RV_MOD_S 0.0007f
#define PRE_S 0.02f
#define CH_MAX_S 0.024f
#define SH_WIN_S 0.04f     // shimmer: the pitch shifter's window
#define SH_BUF_S 0.045f

static const int LFO_IDS[NLFO][3] = {
    {DP_LFO_SHAPE, DP_LFO_SPEED, DP_LFO_DEPTH},
    {DP_LFO2_SHAPE, DP_LFO2_SPEED, DP_LFO2_DEPTH},
    {DP_LFO3_SHAPE, DP_LFO3_SPEED, DP_LFO3_DEPTH},
};

// ---------------------------------------------------------------------------
// Random

static inline uint32_t xs32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}
static inline float frand(uint32_t *s) { return (float)(xs32(s) >> 8) * (1.0f / 16777216.0f); }
static inline float frands(uint32_t *s) { return frand(s) * 2.0f - 1.0f; }

// Smooth random movement in roughly -1..1.
typedef struct {
    float v, v2, target, timer;
} Wander;

static inline float wander_tick(Wander *w, uint32_t *rng, float dt, float rate)
{
    w->timer -= dt * rate;
    if (w->timer <= 0.0f) {
        w->target = frands(rng);
        w->timer = 0.5f + frand(rng);
    }
    float c = dt * rate * 3.0f;
    if (c > 1.0f) c = 1.0f;
    w->v += (w->target - w->v) * c;
    w->v2 += (w->v - w->v2) * c;
    return w->v2 * 1.6f;
}

// ---------------------------------------------------------------------------
// State

typedef struct {
    uint32_t phase, inc;
    int active, key, semis, shift, level, bank;
    float env, rate, glideRand, att, g0;     // env 0..1 fading in (a slot) or out (a ghost)
    float wait;                              // a slot: seconds before it moves to its new note (-1: not waiting)
    float gPrevL, gPrevR, panL, panR;        // the last block's gains; a ghost's pan gains
    float dispGain, dispCents, dispMidi, dispPan;
    int bst;                                 // breath: 0 singing, 1 letting go, 2 breathing in, 3 coming in
    float bt, blen, bmul, bshow;             // time in the state, this phrase's length, gain factor, shown 0..1
    Wander w1, w2, w3, w4;
    float vibPh, vibRate;
    uint32_t rng;
} Osc;

typedef struct {
    float ic1, ic2, a1, a2, a3;
} Svf;

typedef struct {
    float *b[2];
    int size, w;
    float ph[3];
    float dPrev[3];
} Chorus;

typedef struct {
    float *buf[RV_N];
    int size[RV_N], w[RV_N];
    float len[RV_N];
    float g[RV_N];
    float lp[RV_N];
    float *ap[2][4];
    int apLen[2][4], apIdx[2][4];
    float *pre[2];
    int preLen, preIdx;
    float modPh[4], modInc[4], modDepth;
    float damp, outGain;
    // shimmer: the reverb's output an octave up, fed back into its input
    float *sh;
    int shSize, shW;
    float shPh, shInc, shWin, shPrev, shLp;
} Reverb;

enum { BUILD_IDLE = 0, BUILD_ASKED };

typedef struct {
    Osc osc[NOSC];
    Osc ghost[NGHOST];
    int choir;
    // two wavetable banks: new notes read `cur`; the other holds the wave being left, or the next one
    int16_t *bank[2];
    float frameGain[2][NF];
    int bankWave[2];       // the wave each bank holds (-1 none)
    int cur;
    int build;             // BUILD_*: the audio side asks (release), drone_idle builds and answers
    int buildBank, buildWave, buildingWave, buildFrame;
    float norm, act;
    // vowel
    float vLogF[2][NFORM], vDb[2][NFORM], vLogBw[2][NFORM];
    float wLogF[2][NFORM], wDb[2][NFORM], wLogBw[2][NFORM]; // (the first of the two smoothing stages)
    int vInit;
    Svf form[NBUS][NFORM];
    float bodyLp[NBUS][2], bodyCoef;
    Wander busW[NBUS];
    float vowelMix;
    float dispF[NFORM], dispA[NFORM], dispQ[NFORM];
    uint32_t rng;
    // filter / drive / volume
    Svf lp[2][2];
    float lpGain, drvG, drvComp, volPrev, chMixPrev;
    Chorus ch;
} Voice;

struct DroneEngine {
    float sr, invSr, maxSr;
    size_t memSize;
    uint8_t *audioMem;     // start of the rate-dependent buffers
    float *scratch;        // wavetable building
    float p[DP_COUNT], mod[NLFO][DP_COUNT], eff[DP_COUNT], sm[DP_COUNT];
    // morph: where each parameter / LFO amount is going and how fast (per second; 0: not moving)
    float target[DP_COUNT], rate[DP_COUNT];
    float modTarget[NLFO][DP_COUNT], modRate[NLFO][DP_COUNT];
    float vowelTime, vowelTimeLeft;
    int smInit;
    float lfoPhase[NLFO], lfoVal[NLFO], driftA[NLFO], driftB[NLFO];
    uint32_t rng;
    int maxLayers;
    // sequencer
    int seqOn, seqStep;
    float seqBeat;
    Voice voice[2];
    Reverb rev;
    float masterPrev, power;
#ifdef DRONE_INPUT
    Reverb inRev;          // audio from outside (a voice, a flute): a reverb of its own
    float inWet, inDecay;  // its wet / dry and decay, as they glide
#endif
    float dcX[2], dcY[2], limEnv;
    float peak;
};

static float gSin[SIN_N];
static int gSinInit;

static float frac(float x) { return x - D_FLOOR(x); }

static void sin_init(void)
{
    if (gSinInit) return;
    for (int i = 0; i < SIN_N; i++) gSin[i] = D_SIN(TWO_PI_F * (float)i / (float)SIN_N);
    // layers past the sixth: detunes and places spread by the golden ratio, the octave pattern repeated
    for (int u = 0; u < NUNI; u++) {
        if (u < 6) {
            DET_U[u] = DET6[u];
            W_U[u] = W6[u];
            PAN_U[u] = PAN6[u];
        } else {
            float sg = (u & 1) ? 1.0f : -1.0f;
            DET_U[u] = sg * (0.15f + 0.85f * frac((float)u * 0.618034f));
            W_U[u] = W6[u % 6];
            PAN_U[u] = -sg * (0.1f + 0.9f * frac((float)u * 0.381966f));
        }
    }
    gSinInit = 1;
}

// ---------------------------------------------------------------------------
// Parameter metadata

void drone_param_range(int id, float *lo, float *hi)
{
    float a = 0.0f, b = 1.0f;
    if (id < DP_VOICE_BASE) {
        if (id >= DP_SEQ_DEG0 && id < DP_SEQ_DEG0 + DRONE_SEQ_STEPS) {
            b = 6.0f;
        } else if (id >= DP_SEQ_OCT0 && id < DP_SEQ_OCT0 + DRONE_SEQ_STEPS) {
            a = -1.0f;
        } else {
            switch (id) {
            case DP_KEY: b = 11.0f; break;
            case DP_SCALE: b = (float)(DRONE_NUM_SCALES - 1); break;
            case DP_LFO_SHAPE:
            case DP_LFO2_SHAPE:
            case DP_LFO3_SHAPE: b = (float)(DRONE_NUM_LFO_SHAPES - 1); break;
            case DP_TUNE_REF: a = 400.0f; b = 480.0f; break;
            case DP_GLIDE: a = 0.05f; b = 12.0f; break;
            case DP_SEQ_BPM: a = 20.0f; b = 200.0f; break;
            case DP_SEQ_BEATS: a = 1.0f; b = 16.0f; break;
            case DP_SEQ_LEN: a = 1.0f; b = (float)DRONE_SEQ_STEPS; break;
            case DP_BR_PHRASE: a = 3.0f; b = 30.0f; break;
            case DP_BR_INHALE: a = 0.3f; b = 4.0f; break;
            default: break;
            }
        }
    } else {
        switch ((id - DP_VOICE_BASE) % DV_COUNT) {
        case DV_CHORD: b = (float)(DRONE_NUM_CHORDS - 1); break;
        case DV_OCT: a = -2.0f; b = 2.0f; break;
        case DV_WAVE: b = (float)(DRONE_NUM_WAVES - 1); break;
        case DV_VOWEL1:
        case DV_VOWEL2: b = (float)(DRONE_NUM_VOWELS - 1); break;
        default: break;
        }
    }
    if (lo) *lo = a;
    if (hi) *hi = b;
}

int drone_param_stepped(int id)
{
    if (id < DP_VOICE_BASE) {
        if (id >= DP_SEQ_DEG0 && id < DP_SEQ_OCT0 + DRONE_SEQ_STEPS) return 1; // (the steps' degrees and octaves)
        return id == DP_KEY || id == DP_SCALE || id == DP_LFO_SHAPE || id == DP_LFO2_SHAPE || id == DP_LFO3_SHAPE ||
               id == DP_JUST || id == DP_POWER || id == DP_SEQ_ON || id == DP_SEQ_BEATS || id == DP_SEQ_LEN;
    }
    int v = (id - DP_VOICE_BASE) % DV_COUNT;
    return v == DV_CHORD || v == DV_OCT || v == DV_WAVE || v == DV_VOWEL_ON || v == DV_VOWEL1 || v == DV_VOWEL2 ||
           v == DV_FOLLOW;
}

int drone_lfo_param(int lfo, int which)
{
    if (lfo < 0 || lfo >= NLFO || which < 0 || which > 2) return -1;
    return LFO_IDS[lfo][which];
}

static int degree_semis(int scale, int k) { return SCALES[scale][k % 7] + 12 * (k / 7); }

int drone_chord_semitones(int scale, int chord, int *out)
{
    if (scale < 0 || scale >= DRONE_NUM_SCALES || chord < 0 || chord >= DRONE_NUM_CHORDS) return 0;
    int n = CHORD_N[chord];
    for (int t = 0; t < n; t++) out[t] = degree_semis(scale, CHORD_DEG[chord][t]);
    return n;
}

int drone_degree_chord_semitones(int scale, int chord, int degree, int *out)
{
    if (scale < 0 || scale >= DRONE_NUM_SCALES || chord < 0 || chord >= DRONE_NUM_CHORDS || degree < 0) return 0;
    int n = CHORD_N[chord];
    for (int t = 0; t < n; t++) out[t] = degree_semis(scale, degree + CHORD_DEG[chord][t]);
    return n;
}

int drone_triad_quality(int scale, int degree)
{
    if (scale < 0 || scale >= DRONE_NUM_SCALES) return 0;
    degree = ((degree % 7) + 7) % 7;
    int r = degree_semis(scale, degree);
    int third = degree_semis(scale, degree + 2) - r, fifth = degree_semis(scale, degree + 4) - r;
    if (third == 4) return fifth == 8 ? 3 : 0;
    return fifth == 6 ? 2 : 1;
}

// ---------------------------------------------------------------------------
// Wavetables

// Harmonic amplitudes (cos c[k], sin s[k]) of a frame at position p (0..1).
static void gen_coefs(int table, float p, float *c, float *s)
{
    memset(c, 0, sizeof(float) * (MAXH + 1));
    memset(s, 0, sizeof(float) * (MAXH + 1));
    switch (table) {
    case 0: { // CLASSIC: sine -> triangle -> saw -> square -> narrow pulse
        float x = p * 4.0f;
        int seg = (int)x;
        if (seg > 3) seg = 3;
        float fr = x - (float)seg;
        if (seg < 3) {
            for (int k = 1; k <= MAXH; k++) {
                int odd = k & 1;
                float key[4];
                key[0] = (k == 1) ? 0.7f : 0.0f;
                key[1] = odd ? ((((k - 1) / 2) & 1) ? -0.81f : 0.81f) / (float)(k * k) : 0.0f;
                key[2] = (odd ? 0.6366f : -0.6366f) / (float)k;
                key[3] = odd ? 0.6366f / (float)k : 0.0f;
                s[k] = lerpf(key[seg], key[seg + 1], fr);
            }
        } else {
            float d = 0.5f - 0.42f * fr;
            for (int k = 1; k <= MAXH; k++) {
                float a = TWO_PI_F * (float)k * d;
                c[k] = D_SIN(a) / (PI_F * (float)k);
                s[k] = (1.0f - D_COS(a)) / (PI_F * (float)k);
            }
        }
        break;
    }
    case 1: { // ORGAN: drawbar-like partials fading in
        static const int P[13] = {1, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24, 32};
        float a = 1.0f + p * 12.0f;
        for (int j = 0; j < 13; j++) {
            float g = clampf(a - (float)j, 0.0f, 1.0f) / D_SQRT(1.0f + 0.6f * (float)j);
            s[P[j]] = (j & 1) ? -g : g;
        }
        break;
    }
    case 2: { // VOX: glottal buzz, soft/breathy -> pressed. Every harmonic present.
        float kc = 1.5f * D_EXP2(p * 6.0f);
        for (int k = 1; k <= MAXH; k++) {
            float r = (float)k / kc;
            float a = 1.0f / ((float)k * D_SQRT(1.0f + r * r));
            float ph = -d_atan(r);
            c[k] = a * D_SIN(ph);
            s[k] = a * D_COS(ph);
        }
        break;
    }
    case 3: { // REED: harmonium -> buzzing tanpura
        float cen = 3.0f + 13.0f * p, amp = 1.5f + 5.0f * p, wid = 1.5f + 3.5f * p;
        for (int k = 1; k <= MAXH; k++) {
            float d = ((float)k - cen) / wid;
            float a = (1.0f + amp * D_EXP(-d * d)) / (float)k;
            if (!(k & 1)) a *= 0.7f;
            s[k] = a;
        }
        break;
    }
    default: { // GLASS: sparse partial sets
        static const int A[] = {1, 2, 4, 8, 16, 32};
        static const int B[] = {1, 3, 9, 27, 2, 6, 18};
        static const int C[] = {1, 2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31};
        float x = p * 3.0f;
        float wa = clampf(1.0f - x, 0.0f, 1.0f);
        float wb = clampf(1.0f - D_FABS(x - 1.0f), 0.0f, 1.0f);
        float wc = clampf(1.0f - D_FABS(x - 2.0f), 0.0f, 1.0f);
        float wd = clampf(x - 2.0f, 0.0f, 1.0f);
        for (unsigned i = 0; i < sizeof(A) / sizeof(int); i++) s[A[i]] += wa / D_SQRT((float)A[i]);
        for (unsigned i = 0; i < sizeof(B) / sizeof(int); i++) s[B[i]] += wb / D_SQRT((float)B[i]);
        for (unsigned i = 0; i < sizeof(C) / sizeof(int); i++) s[C[i]] += wc / D_SQRT((float)C[i]);
        for (int k = 1; k <= 41; k += 2) s[k] += wd / D_SQRT((float)k);
        break;
    }
    }
}

// Scratch for building one frame: acc[512] + frame[FRAME_LEN] + c/s[MAXH+1].
#define SCRATCH_FLOATS (SIN_N + FRAME_LEN + 2 * (MAXH + 1))

// Builds frame f of a wave into a bank (int16, its own gain).
static void build_frame(int16_t *bank, float *frameGain, int table, int f, float *scratch)
{
    float *acc = scratch;
    float *tmp = acc + SIN_N;
    float *c = tmp + FRAME_LEN;
    float *s = c + (MAXH + 1);
    gen_coefs(table, (float)f / (float)(NF - 1), c, s);

    float e = 0.0f;
    for (int k = 1; k <= MAXH; k++) e += 0.5f * (c[k] * c[k] + s[k] * s[k]);
    float scale = e > 1e-12f ? 0.3f / D_SQRT(e) : 0.0f;

    memset(acc, 0, sizeof(float) * SIN_N);
    int k = 1;
    for (int L = NL - 1; L >= 0; L--) {
        for (; k <= LV_HARM[L]; k++) {
            float ck = c[k] * scale, sk = s[k] * scale;
            if (ck == 0.0f && sk == 0.0f) continue;
            for (int n = 0; n < SIN_N; n++) {
                int idx = (k * n) & (SIN_N - 1);
                acc[n] += sk * gSin[idx] + ck * gSin[(idx + SIN_N / 4) & (SIN_N - 1)];
            }
        }
        int size = 1 << LV_BITS[L], step = SIN_N / size;
        float *dst = tmp + LV_OFF[L];
        for (int n = 0; n < size; n++) dst[n] = acc[n * step];
        dst[size] = dst[0];
    }
    float peak = 1e-6f;
    for (int i = 0; i < FRAME_LEN; i++) {
        float a = D_FABS(tmp[i]);
        if (a > peak) peak = a;
    }
    float q = 32767.0f / peak;
    int16_t *out = bank + f * FRAME_LEN;
    for (int i = 0; i < FRAME_LEN; i++) out[i] = (int16_t)d_round(tmp[i] * q);
    frameGain[f] = peak / 32767.0f;
}

int drone_idle(DroneEngine *e, int maxFrames)
{
    int busy = 0;
    for (int vi = 0; vi < 2; vi++) {
        Voice *v = &e->voice[vi];
        if (ST_LOAD(&v->build) != BUILD_ASKED) continue;
        int b = v->buildBank;
        if (v->buildFrame == 0) v->buildingWave = ST_LOAD(&v->buildWave);
        while (maxFrames > 0 && v->buildFrame < NF) {
            if (ST_LOAD(&v->buildWave) != v->buildingWave) { // asked for another wave meanwhile
                v->buildingWave = ST_LOAD(&v->buildWave);
                v->buildFrame = 0;
            }
            build_frame(v->bank[b], v->frameGain[b], v->buildingWave, v->buildFrame, e->scratch);
            v->buildFrame++;
            maxFrames--;
        }
        if (v->buildFrame >= NF) {
            v->bankWave[b] = v->buildingWave;
            v->buildFrame = 0;
            ST_STORE(&v->build, BUILD_IDLE);
        } else {
            busy = 1;
        }
    }
    return busy;
}

void drone_prepare(DroneEngine *e)
{
    for (int vi = 0; vi < 2; vi++) {
        Voice *v = &e->voice[vi];
        int want = d_round(e->p[DP_VOICE_BASE + vi * DV_COUNT + DV_WAVE]);
        if (v->bankWave[v->cur] != want) {
            for (int f = 0; f < NF; f++) build_frame(v->bank[v->cur], v->frameGain[v->cur], want, f, e->scratch);
            v->bankWave[v->cur] = want;
        }
        v->build = BUILD_IDLE;
        v->buildFrame = 0;
    }
}

void drone_get_voice_wave(const DroneEngine *e, int voice, float pos, float *out, int n)
{
    const Voice *v = &e->voice[voice & 1];
    int b = v->cur;
    if (v->bankWave[b] < 0) {
        for (int i = 0; i < n; i++) out[i] = 0.0f;
        return;
    }
    float fp = clampf(pos, 0.0f, 1.0f) * (float)(NF - 1);
    int fa = (int)fp;
    if (fa > NF - 2) fa = NF - 2;
    float fr = fp - (float)fa;
    const int16_t *a = v->bank[b] + fa * FRAME_LEN + LV_OFF[2], *bb = a + FRAME_LEN;
    float ga = v->frameGain[b][fa], gb = v->frameGain[b][fa + 1];
    int size = 1 << LV_BITS[2];
    for (int i = 0; i < n; i++) {
        int idx = (int)((float)i * (float)size / (float)n) & (size - 1);
        out[i] = lerpf((float)a[idx] * ga, (float)bb[idx] * gb, fr);
    }
}

// ---------------------------------------------------------------------------
// Memory

static size_t align8(size_t x) { return (x + 7u) & ~(size_t)7u; }

typedef struct {
    uint8_t *p;
    size_t used, size;
} Arena;

static void *arena_take(Arena *a, size_t bytes)
{
    size_t n = align8(bytes);
    if (a->used + n > a->size) return 0;
    void *r = a->p + a->used;
    a->used += n;
    return r;
}

static int rv_line_size(int i, float sr) { return (int)(RV_LEN[i] * sr + RV_MOD_S * sr) + 4; }
static int ap_size(int c, int a, float sr) { return (int)(AP_LEN[c][a] * sr) | 1; }
static int pre_size(float sr) { return (int)(PRE_S * sr) + 1; }
static int ch_size(float sr) { return (int)(CH_MAX_S * sr) + 4; }
static int sh_size(float sr) { return (int)(SH_BUF_S * sr) + 4; }

static size_t reverb_bytes(float sr)
{
    size_t n = 0;
    for (int i = 0; i < RV_N; i++) n += align8(sizeof(float) * (size_t)rv_line_size(i, sr));
    for (int c = 0; c < 2; c++) {
        for (int a = 0; a < 4; a++) n += align8(sizeof(float) * (size_t)ap_size(c, a, sr));
        n += align8(sizeof(float) * (size_t)pre_size(sr));
    }
    n += align8(sizeof(float) * (size_t)sh_size(sr));
    return n;
}

static size_t audio_bytes(float sr)
{
    size_t n = 0;
    n += 2 * 2 * align8(sizeof(float) * (size_t)ch_size(sr));
    n += reverb_bytes(sr);
#ifdef DRONE_INPUT
    n += reverb_bytes(sr);
#endif
    return n;
}

static size_t fixed_bytes(void)
{
    return align8(sizeof(DroneEngine)) + 4 * align8(sizeof(int16_t) * BANK_LEN) + align8(sizeof(float) * SCRATCH_FLOATS);
}

size_t drone_mem_size(float maxSampleRate) { return fixed_bytes() + audio_bytes(maxSampleRate) + 64; }

static void osc_init(Osc *o, uint32_t seed)
{
    memset(o, 0, sizeof(Osc));
    o->rng = seed;
    xs32(&o->rng);
    o->phase = xs32(&o->rng);
    o->glideRand = 0.6f + frand(&o->rng);
    o->vibRate = 4.6f + 1.6f * frand(&o->rng);
    o->vibPh = frand(&o->rng) * TWO_PI_F;
    o->att = 1.0f;
    o->wait = -1.0f;
    o->w1.target = frands(&o->rng);
    o->w2.target = frands(&o->rng);
    o->w3.target = frands(&o->rng);
    o->w2.v = o->w2.v2 = frands(&o->rng) * 0.5f;
    o->w4.target = frands(&o->rng);
    o->w4.v = o->w4.v2 = frands(&o->rng) * 0.5f;
}

// Carves the rate-dependent buffers and resets all audio state.
static void reverb_init(Reverb *r, Arena *a, float sr);

static void init_audio(DroneEngine *e, float sr)
{
    e->sr = sr;
    e->invSr = 1.0f / sr;
    Arena a = {e->audioMem, 0, e->memSize - (size_t)(e->audioMem - (uint8_t *)e)};
    memset(a.p, 0, a.size);

    e->smInit = 0;
    for (int l = 0; l < NLFO; l++) e->lfoPhase[l] = e->lfoVal[l] = e->driftA[l] = e->driftB[l] = 0.0f;
    e->masterPrev = 0.0f;
    e->power = 0.0f;
    e->dcX[0] = e->dcX[1] = e->dcY[0] = e->dcY[1] = 0.0f;
    e->limEnv = 0.0f;
    e->peak = 0.0f;
    e->seqOn = 0;
    e->seqStep = 0;
    e->seqBeat = 0.0f;

    for (int vi = 0; vi < 2; vi++) {
        Voice *v = &e->voice[vi];
        // keep the wavetable banks across a rate change
        int16_t *bank[2] = {v->bank[0], v->bank[1]};
        float fg[2][NF];
        memcpy(fg, v->frameGain, sizeof(fg));
        int bw[2] = {v->bankWave[0], v->bankWave[1]}, cur = v->cur;
        memset(v, 0, sizeof(Voice));
        v->bank[0] = bank[0];
        v->bank[1] = bank[1];
        memcpy(v->frameGain, fg, sizeof(fg));
        v->bankWave[0] = bw[0];
        v->bankWave[1] = bw[1];
        v->cur = cur;
        v->build = BUILD_IDLE;
        v->choir = vi == 1;
        v->norm = 1.0f;
        v->rng = 0x9E3779B9u * (uint32_t)(vi + 1);
        for (int i = 0; i < NOSC; i++) osc_init(&v->osc[i], 0x1234567u + 7919u * (uint32_t)(i + 1) + 104729u * (uint32_t)vi);
        Chorus *ch = &v->ch;
        ch->size = ch_size(sr);
        for (int c = 0; c < 2; c++) ch->b[c] = (float *)arena_take(&a, sizeof(float) * (size_t)ch->size);
        ch->ph[0] = 0.0f;
        ch->ph[1] = 2.1f;
        ch->ph[2] = 4.2f;
        ch->dPrev[0] = 0.011f * sr;
        ch->dPrev[1] = 0.013f * sr;
        ch->dPrev[2] = 0.017f * sr;
    }

    reverb_init(&e->rev, &a, sr);
#ifdef DRONE_INPUT
    reverb_init(&e->inRev, &a, sr);
#endif
}

static void reverb_init(Reverb *r, Arena *a, float sr)
{
    memset(r, 0, sizeof(Reverb));
    for (int i = 0; i < RV_N; i++) {
        r->size[i] = rv_line_size(i, sr);
        r->buf[i] = (float *)arena_take(a, sizeof(float) * (size_t)r->size[i]);
        r->len[i] = RV_LEN[i] * sr;
    }
    r->preLen = pre_size(sr);
    for (int c = 0; c < 2; c++) {
        for (int k = 0; k < 4; k++) {
            r->apLen[c][k] = ap_size(c, k, sr);
            r->ap[c][k] = (float *)arena_take(a, sizeof(float) * (size_t)r->apLen[c][k]);
        }
        r->pre[c] = (float *)arena_take(a, sizeof(float) * (size_t)r->preLen);
    }
    for (int i = 0; i < 4; i++) {
        r->modPh[i] = 1.3f * (float)i;
        r->modInc[i] = TWO_PI_F * RV_MOD_HZ[i] / sr;
    }
    r->modDepth = RV_MOD_S * sr;
    r->damp = 1.0f - D_EXP(-TWO_PI_F * 5500.0f / sr);
    r->outGain = 0.1f;
    r->shSize = sh_size(sr);
    r->sh = (float *)arena_take(a, sizeof(float) * (size_t)r->shSize);
    r->shWin = SH_WIN_S * sr;
    r->shInc = 1.0f / r->shWin;
}

DroneEngine *drone_create_in(void *mem, size_t size, float maxSampleRate, float sampleRate)
{
    if (sampleRate > maxSampleRate) maxSampleRate = sampleRate;
    if (!mem || size < drone_mem_size(maxSampleRate)) return 0;
    sin_init();
    memset(mem, 0, fixed_bytes());
    Arena a = {(uint8_t *)mem, 0, size};
    DroneEngine *e = (DroneEngine *)arena_take(&a, sizeof(DroneEngine));
    e->memSize = size;
    e->maxSr = maxSampleRate;
    for (int vi = 0; vi < 2; vi++) {
        for (int b = 0; b < 2; b++) {
            e->voice[vi].bank[b] = (int16_t *)arena_take(&a, sizeof(int16_t) * BANK_LEN);
            e->voice[vi].bankWave[b] = -1;
        }
        e->voice[vi].cur = 0;
    }
    e->scratch = (float *)arena_take(&a, sizeof(float) * SCRATCH_FLOATS);
    e->audioMem = a.p + a.used;
    e->rng = 0xC0FFEEu;
    e->maxLayers = DRONE_DEFAULT_LAYERS < NUNI ? DRONE_DEFAULT_LAYERS : NUNI;
    e->vowelTime = 0.07f;
    for (int i = 0; i < DP_COUNT; i++) {
        float lo, hi;
        drone_param_range(i, &lo, &hi);
        e->p[i] = lo;
    }
    e->p[DP_TUNE_REF] = 440.0f;
    e->p[DP_GLIDE] = 3.0f;
    e->p[DP_VOICE_SIZE] = 0.5f;
    e->p[DP_WIDTH] = 0.7f;
    e->p[DP_VOLUME] = 0.7f;
    e->p[DP_SPEED] = 0.5f;
    e->p[DP_SEQ_BPM] = 60.0f;
    e->p[DP_SEQ_BEATS] = 4.0f;
    e->p[DP_SEQ_LEN] = 4.0f;
    e->p[DP_BR_PHRASE] = 12.0f;
    e->p[DP_BR_INHALE] = 1.5f;
    e->p[DP_BR_VARIETY] = 0.4f;
    e->p[DP_BR_ATONCE] = 0.2f;
    for (int i = 0; i < DP_COUNT; i++) e->target[i] = e->p[i];
    init_audio(e, sampleRate);
    return e;
}

void drone_set_sample_rate(DroneEngine *e, float sampleRate)
{
    if (sampleRate == e->sr) return;
    if (sampleRate > e->maxSr) sampleRate = e->maxSr; // (the block is sized for maxSr)
    init_audio(e, sampleRate);
}

#ifndef DRONE_NO_MALLOC
#include <stdlib.h>
DroneEngine *drone_create(float sampleRate)
{
    float maxSr = sampleRate > 192000.0f ? sampleRate : 192000.0f;
    size_t n = drone_mem_size(maxSr);
    void *mem = calloc(1, n);
    DroneEngine *e = drone_create_in(mem, n, maxSr, sampleRate);
    if (!e) free(mem);
    return e;
}

void drone_destroy(DroneEngine *e) { free(e); }
#endif

void drone_set_max_layers(DroneEngine *e, int layers)
{
    if (layers < 1) layers = 1;
    if (layers > NUNI) layers = NUNI;
    e->maxLayers = layers;
}

int drone_get_max_layers(const DroneEngine *e) { return e->maxLayers; }

void drone_set_param(DroneEngine *e, int id, float value)
{
    if (id < 0 || id >= DP_COUNT) return;
    float lo, hi;
    drone_param_range(id, &lo, &hi);
    e->p[id] = e->target[id] = clampf(value, lo, hi);
    e->rate[id] = 0.0f;
}

float drone_get_param(const DroneEngine *e, int id) { return (id < 0 || id >= DP_COUNT) ? 0.0f : e->p[id]; }

void drone_set_lfo_mod(DroneEngine *e, int lfo, int id, float amount)
{
    if (id < 0 || id >= DP_COUNT || lfo < 0 || lfo >= NLFO) return;
    e->mod[lfo][id] = e->modTarget[lfo][id] = clampf(amount, -1.0f, 1.0f);
    e->modRate[lfo][id] = 0.0f;
}

float drone_get_lfo_mod(const DroneEngine *e, int lfo, int id)
{
    return (id < 0 || id >= DP_COUNT || lfo < 0 || lfo >= NLFO) ? 0.0f : e->mod[lfo][id];
}

void drone_set_mod(DroneEngine *e, int id, float amount) { drone_set_lfo_mod(e, 0, id, amount); }
float drone_get_mod(const DroneEngine *e, int id) { return drone_get_lfo_mod(e, 0, id); }

void drone_morph(DroneEngine *e, const float *values, const float *mods, float seconds)
{
    if (seconds < 0.05f) seconds = 0.05f;
    for (int id = 0; id < DP_COUNT; id++) {
        if (id == DP_POWER) continue;
        float lo, hi, x;
        drone_param_range(id, &lo, &hi);
        x = clampf(values[id], lo, hi);
        if (drone_param_stepped(id)) {
            e->p[id] = e->target[id] = x;
            e->rate[id] = 0.0f;
        } else {
            e->target[id] = x;
            e->rate[id] = D_FABS(x - e->p[id]) / seconds;
            if (e->rate[id] == 0.0f) e->p[id] = x;
        }
        for (int l = 0; l < NLFO; l++) {
            float m = clampf(mods[l * DP_COUNT + id], -1.0f, 1.0f);
            e->modTarget[l][id] = m;
            e->modRate[l][id] = D_FABS(m - e->mod[l][id]) / seconds;
            if (e->modRate[l][id] == 0.0f) e->mod[l][id] = m;
        }
    }
    e->vowelTime = (seconds * 0.2f > 0.07f ? seconds * 0.2f : 0.07f); // the vowels glide too
    e->vowelTimeLeft = seconds;
}

float drone_get_effective(const DroneEngine *e, int id) { return (id < 0 || id >= DP_COUNT) ? 0.0f : e->eff[id]; }
float drone_get_lfo(const DroneEngine *e) { return e->lfoVal[0]; }
float drone_get_lfo_phase(const DroneEngine *e) { return e->lfoPhase[0]; }
float drone_get_lfo_n(const DroneEngine *e, int lfo) { return (lfo < 0 || lfo >= NLFO) ? 0.0f : e->lfoVal[lfo]; }
float drone_get_lfo_phase_n(const DroneEngine *e, int lfo) { return (lfo < 0 || lfo >= NLFO) ? 0.0f : e->lfoPhase[lfo]; }

float drone_get_peak(DroneEngine *e)
{
    float p = e->peak;
    e->peak = 0.0f;
    return p;
}

int drone_get_osc_state(const DroneEngine *e, int voice, float *midi, float *gain, float *cents)
{
    const Voice *v = &e->voice[voice & 1];
    for (int i = 0; i < NOSC; i++) {
        midi[i] = v->osc[i].dispMidi;
        gain[i] = v->osc[i].dispGain;
        cents[i] = v->osc[i].dispCents;
    }
    return NOSC;
}

int drone_osc_per_voice(void) { return NOSC; }

void drone_get_osc_breath(const DroneEngine *e, int voice, float *out)
{
    const Voice *v = &e->voice[voice & 1];
    for (int i = 0; i < NOSC; i++) out[i] = v->osc[i].bst == 2 ? -1.0f : v->osc[i].bshow;
}

int drone_breath_slots(const DroneEngine *e, int voice, int *slots)
{
    // the set values (not the LFO's): the rows change only when the chord type or CHOIR / SWARM is turned
    const float *P = e->p + DP_VOICE_BASE + (voice & 1) * DV_COUNT;
    int chord = (int)P[DV_CHORD], n = 0;
    if (chord < 0) chord = 0;
    if (chord >= DRONE_NUM_CHORDS) chord = DRONE_NUM_CHORDS - 1;
    float layers = P[DV_SWARM] * (float)(e->maxLayers - 1);
    int nu = 1; // layer u sings once layers > u - 1
    while (nu < e->maxLayers && layers > (float)(nu - 1) + 1e-4f) nu++;
    for (int u = 0; u < nu; u++)
        for (int t = 0; t < CHORD_N[chord]; t++) slots[n++] = t * NUNI + u;
    return n;
}

void drone_get_osc_pan(const DroneEngine *e, int voice, float *pan)
{
    const Voice *v = &e->voice[voice & 1];
    for (int i = 0; i < NOSC; i++) pan[i] = v->osc[i].dispPan;
}

void drone_get_formants(const DroneEngine *e, int voice, float *hz, float *amp, float *q)
{
    const Voice *v = &e->voice[voice & 1];
    for (int f = 0; f < NFORM; f++) {
        hz[f] = v->dispF[f];
        amp[f] = v->dispA[f];
        q[f] = v->dispQ[f];
    }
}

void drone_seq_locate(DroneEngine *e, float beat)
{
    int len = (int)e->eff[DP_SEQ_LEN];
    float beats = e->eff[DP_SEQ_BEATS];
    if (len < 1) len = 1;
    if (beats < 1.0f) beats = 1.0f;
    float loop = beats * (float)len;
    if (!(beat >= 0.0f)) beat = 0.0f;
    beat -= D_FLOOR(beat / loop) * loop;
    int step = (int)(beat / beats);
    if (step >= len) step = len - 1;
    e->seqStep = step;
    e->seqBeat = beat - (float)step * beats;
    e->seqOn = e->eff[DP_SEQ_ON] > 0.5f; // (seq_tick does not start it again from step 1)
}

int drone_get_seq_step(const DroneEngine *e) { return e->p[DP_SEQ_ON] > 0.5f ? e->seqStep : -1; }

float drone_get_seq_progress(const DroneEngine *e)
{
    float beats = e->eff[DP_SEQ_BEATS];
    return beats > 0.0f ? clampf(e->seqBeat / beats, 0.0f, 1.0f) : 0.0f;
}

// The sequencer's degree and octave for a voice now (0, 0 when it is off or the voice holds).
static void seq_now(const DroneEngine *e, int vi, int *deg, int *oct)
{
    *deg = 0;
    *oct = 0;
    if (e->eff[DP_SEQ_ON] < 0.5f || e->eff[DP_VOICE_BASE + vi * DV_COUNT + DV_FOLLOW] < 0.5f) return;
    *deg = (int)e->eff[DP_SEQ_DEG0 + e->seqStep];
    *oct = (int)e->eff[DP_SEQ_OCT0 + e->seqStep];
}

int drone_voice_semitones(const DroneEngine *e, int voice, int *out)
{
    int vi = voice & 1, deg, oct;
    int scale = (int)e->eff[DP_SCALE], chord = (int)e->eff[DP_VOICE_BASE + vi * DV_COUNT + DV_CHORD];
    if (scale < 0 || scale >= DRONE_NUM_SCALES || chord < 0 || chord >= DRONE_NUM_CHORDS) return 0;
    seq_now(e, vi, &deg, &oct);
    int n = CHORD_N[chord];
    for (int t = 0; t < n; t++) out[t] = degree_semis(scale, deg + CHORD_DEG[chord][t]) + 12 * oct;
    return n;
}

// ---------------------------------------------------------------------------
// Control rate

float drone_lfo_shape(int shape, float ph)
{
    switch (shape) {
    case 0:
        return D_SIN(TWO_PI_F * ph);
    case 1: { // breath: quicker in, slower out
        float u = ph < 0.4f ? 0.5f - 0.5f * D_COS(PI_F * ph / 0.4f) : 0.5f + 0.5f * D_COS(PI_F * (ph - 0.4f) / 0.6f);
        return 2.0f * u - 1.0f;
    }
    case 2: // shruti box bellows: steady pressure with a dip at each turn
        return 2.0f * D_SQRT(D_FABS(D_SIN(PI_F * ph))) - 1.0f;
    default:
        return 0.0f;
    }
}

static void lfo_tick(DroneEngine *e, float dt)
{
    for (int l = 0; l < NLFO; l++) {
        float hz = 0.02f * D_EXP2(e->p[LFO_IDS[l][1]] * 9.0f);
        e->lfoPhase[l] += hz * dt;
        if (e->lfoPhase[l] >= 1.0f) {
            e->lfoPhase[l] -= D_FLOOR(e->lfoPhase[l]);
            e->driftA[l] = e->driftB[l];
            e->driftB[l] = frands(&e->rng);
        }
        float ph = e->lfoPhase[l];
        int shape = d_round(e->p[LFO_IDS[l][0]]);
        if (shape == 3) { // random: smooth steps
            float u = 0.5f - 0.5f * D_COS(PI_F * ph);
            e->lfoVal[l] = lerpf(e->driftA[l], e->driftB[l], u);
        } else {
            e->lfoVal[l] = drone_lfo_shape(shape, ph);
        }
    }
}

static inline float move_to(float x, float target, float step)
{
    if (x < target) return x + step < target ? x + step : target;
    return x - step > target ? x - step : target;
}

static void params_tick(DroneEngine *e, float dt)
{
    float coef = 1.0f - D_EXP(-dt / 0.03f);
    float lv[NLFO];
    for (int l = 0; l < NLFO; l++) lv[l] = e->lfoVal[l] * e->p[LFO_IDS[l][2]];
    if (e->vowelTimeLeft > 0.0f) {
        e->vowelTimeLeft -= dt; // a morph's own time
    } else {
        // a vowel chosen moves there over the glide time, as a chord does (two stages of a fifth of it each:
        // 96% of the way by the end)
        float g = e->p[DP_GLIDE] * 0.2f;
        e->vowelTime = g > 0.07f ? g : 0.07f;
    }
    for (int id = 0; id < DP_COUNT; id++) {
        float lo, hi;
        drone_param_range(id, &lo, &hi);
        // a morph moves the base value and the LFO amounts
        if (e->rate[id] > 0.0f) {
            e->p[id] = move_to(e->p[id], e->target[id], e->rate[id] * dt);
            if (e->p[id] == e->target[id]) e->rate[id] = 0.0f;
        }
        float x = e->p[id], mt = 0.0f;
        for (int l = 0; l < NLFO; l++) {
            if (e->modRate[l][id] > 0.0f) {
                e->mod[l][id] = move_to(e->mod[l][id], e->modTarget[l][id], e->modRate[l][id] * dt);
                if (e->mod[l][id] == e->modTarget[l][id]) e->modRate[l][id] = 0.0f;
            }
            mt += lv[l] * e->mod[l][id];
        }
        if (mt != 0.0f) x += mt * 0.5f * (hi - lo);
        x = clampf(x, lo, hi);
        if (drone_param_stepped(id)) {
            x = (float)d_round(x);
            e->eff[id] = x;
            e->sm[id] = x;
        } else {
            e->eff[id] = x;
            if (!e->smInit) e->sm[id] = x;
            else e->sm[id] += (x - e->sm[id]) * coef;
        }
    }
    e->smInit = 1;
}

static void seq_tick(DroneEngine *e, float dt)
{
    int on = e->eff[DP_SEQ_ON] > 0.5f;
    int len = (int)e->eff[DP_SEQ_LEN];
    float beats = e->eff[DP_SEQ_BEATS];
    if (on && !e->seqOn) {
        e->seqStep = 0;
        e->seqBeat = 0.0f;
    }
    e->seqOn = on;
    if (!on) return;
    if (len < 1) len = 1;
    e->seqBeat += e->sm[DP_SEQ_BPM] / 60.0f * dt;
    if (e->seqBeat >= beats) {
        e->seqBeat -= beats;
        e->seqStep++;
    }
    if (e->seqStep >= len) e->seqStep = 0;
}

static inline void svf_set(Svf *f, float hz, float q, float sr)
{
    float g = D_TAN(PI_F * clampf(hz, 10.0f, 0.45f * sr) / sr);
    float k = 1.0f / q;
    f->a1 = 1.0f / (1.0f + g * (g + k));
    f->a2 = g * f->a1;
    f->a3 = g * f->a2;
}

// Read a circular buffer of `size` samples `d` samples behind write index `w`.
static inline float rd(const float *b, int size, int w, float d)
{
    int di = (int)d;
    float f = d - (float)di;
    int i = w - di;
    if (i < 0) i += size;
    int j = i - 1;
    if (j < 0) j += size;
    return b[i] + f * (b[j] - b[i]);
}

// ---------------------------------------------------------------------------
// Voice

// One oscillator's block into the left and right buses: gains ramp from the last block's to gl1 / gr1.
static void osc_render(const Voice *v, Osc *o, float posFrame, float gl1, float gr1, float *dl, float *dr, int n,
                       float invN)
{
    int b = o->bank;
    int fa = (int)posFrame;
    if (fa > NF - 2) fa = NF - 2;
    float fr = posFrame - (float)fa;
    float ka = v->frameGain[b][fa] * (1.0f - fr), kb = v->frameGain[b][fa + 1] * fr;
    uint32_t ph = o->phase, inc = o->inc;
    float gl = o->gPrevL, glStep = (gl1 - gl) * invN;
    float gr = o->gPrevR, grStep = (gr1 - gr) * invN;
    const int L = o->level;
    const int bits = LV_BITS[L], shift = 32 - bits;
    const int16_t *A = v->bank[b] + fa * FRAME_LEN + LV_OFF[L];
    const int16_t *B = A + FRAME_LEN;
    for (int s = 0; s < n; s++) {
        uint32_t idx = ph >> shift;
        float f = (float)((ph << bits) >> 9) * (1.0f / 8388608.0f);
        float a0 = (float)A[idx], b0 = (float)B[idx];
        float ya = a0 + f * ((float)A[idx + 1] - a0);
        float yb = b0 + f * ((float)B[idx + 1] - b0);
        float y = ya * ka + yb * kb;
        dl[s] += y * gl;
        dr[s] += y * gr;
        gl += glStep;
        gr += grStep;
        ph += inc;
    }
    o->phase = ph;
    o->gPrevL = gl1;
    o->gPrevR = gr1;
}

static Osc *free_ghost(Voice *v)
{
    for (int g = 0; g < NGHOST; g++)
        if (!v->ghost[g].active) return &v->ghost[g];
    return 0;
}

static void voice_render(DroneEngine *e, Voice *v, int vi, int n, float dt, float *outL, float *outR)
{
    const int base = DP_VOICE_BASE + vi * DV_COUNT;
    const float *S = e->sm + base;
    const float *E = e->eff + base;
    const float sr = e->sr;
    const float invN = 1.0f / (float)n;

    float bus[NBUS][CTRL];
    memset(bus, 0, sizeof(bus));

    // ---- wavetable banks: the new wave into the free bank, then the swarm moves over -----
    {
        int want = (int)E[DV_WAVE], other = 1 - v->cur;
        if (want != v->bankWave[v->cur] && ST_LOAD(&v->build) == BUILD_IDLE) {
            if (v->bankWave[other] == want) {
                v->cur = other; // built: new notes read it now
            } else {
                int users = 0;
                for (int i = 0; i < NOSC; i++) users += v->osc[i].active && v->osc[i].bank == other;
                for (int g = 0; g < NGHOST; g++) users += v->ghost[g].active && v->ghost[g].bank == other;
                if (!users) {
                    v->bankWave[other] = -1;
                    v->buildBank = other;
                    v->buildFrame = 0;
                    ST_STORE(&v->buildWave, want);
                    ST_STORE(&v->build, BUILD_ASKED);
                }
            }
        } else if (ST_LOAD(&v->build) == BUILD_ASKED) {
            ST_STORE(&v->buildWave, want);
        }
    }

    // ---- notes ------------------------------------------------------------
    int key = (int)e->eff[DP_KEY];
    int scale = (int)e->eff[DP_SCALE];
    int chord = (int)E[DV_CHORD];
    int oct = (int)E[DV_OCT];
    int just = e->eff[DP_JUST] > 0.5f;
    int ntones = CHORD_N[chord];
    int sdeg, soct;
    seq_now(e, vi, &sdeg, &soct);
    float spread = S[DV_SPREAD], swarm = S[DV_SWARM], fl = S[DV_FLUTTER];
    float detCents = S[DV_DETUNE] * S[DV_DETUNE] * 50.0f;
    float rateMul = 0.25f * D_EXP2(e->sm[DP_SPEED] * 4.0f);
    float glide = e->p[DP_GLIDE];
    float tune = e->p[DP_TUNE_REF];
    float layers = swarm * (float)(e->maxLayers - 1);

    float gt[NOSC];
    float sumsq = 0.0f;
    for (int t = 0; t < NTONES; t++) {
        int wantActive = t < ntones;
        int semis = 0;
        if (wantActive) semis = degree_semis(scale, sdeg + CHORD_DEG[chord][t]);
        for (int u = 0; u < NUNI; u++) {
            int i = t * NUNI + u;
            Osc *o = &v->osc[i];
            int shift = 0;
            if (wantActive) {
                float w = W_U[u] + (u == 0 ? W_T[t] : 0.3f * W_T[t]);
                shift = oct + soct + d_round(spread * w);
                int midi = 36 + key + semis + 12 * shift;
                while (midi > 100) {
                    midi -= 12;
                    shift--;
                }
                while (midi < 24) {
                    midi += 12;
                    shift++;
                }
            }
            float ug = (u == 0) ? 1.0f : 0.85f * clampf(layers - (float)(u - 1), 0.0f, 1.0f);
            if (u >= e->maxLayers) ug = 0.0f;
            int ss = shift - oct - soct;
            float att = ss > 0 ? D_POW(0.7f, (float)ss) : D_POW(0.9f, (float)(-ss));
            float rate = dt / (0.4f * glide * o->glideRand);
            int same = o->active && o->key == key && o->semis == semis && o->shift == shift && o->bank == v->cur;
            int assign = 0;
            if (!o->active) {
                assign = wantActive;
            } else if (!wantActive) { // the chord has fewer notes now: this one fades away
                o->env -= rate;
                o->wait = -1.0f;
                if (o->env <= 0.0f) {
                    o->env = 0.0f;
                    o->active = 0;
                }
            } else if (!same && v->choir && o->bst == 2 && e->sm[DP_BREATHE] >= 0.9f) {
                // breathing in, silent: the new note at once, sung when the singer comes in again
                assign = 1;
            } else if (!same) {
                // a new note (or wave): at its own moment, hand the old one to a ghost and come in anew
                if (o->wait < 0.0f) o->wait = 0.6f * glide * frand(&o->rng);
                o->wait -= dt;
                if (o->env < 1.0f) o->env = o->env + rate > 1.0f ? 1.0f : o->env + rate;
                if (o->wait <= 0.0f) {
                    Osc *g = o->g0 > 1e-4f && o->env > 0.0f ? free_ghost(v) : 0;
                    if (g) {
                        *g = *o; // (its pan factors, phase, table and level go with it)
                        g->rate = rate;
                        assign = 1;
                    } else if (NGHOST == 0 || o->env <= 0.0f || o->g0 <= 1e-4f) {
                        assign = 1; // (nothing to hand over)
                    } else {
                        o->wait = 0.05f; // every ghost busy: try again in a moment
                    }
                }
            } else {
                o->wait = -1.0f;
                if (o->env < 1.0f) o->env = o->env + rate > 1.0f ? 1.0f : o->env + rate;
            }
            if (assign) {
                int keep = o->active && v->choir && o->bst == 2 && e->sm[DP_BREATHE] >= 0.9f; // (silent: the breath brings it in)
                o->active = 1;
                o->env = keep ? 1.0f : 0.0f;
                o->wait = -1.0f;
                o->key = key;
                o->semis = semis;
                o->shift = shift;
                o->bank = v->cur;
                o->level = -1;
                o->gPrevL = o->gPrevR = 0.0f;
            }
            o->att = att;
            o->g0 = ug * att;
            float g = o->active ? smooth3(o->env) * o->g0 : 0.0f;
            gt[i] = g;
            sumsq += g * g;
        }
    }
    // ---- breathing (the choir): each singer its own phrases; at most a share of them breathe at once ----
    if (v->choir) {
        float depth = e->sm[DP_BREATHE], phrase = e->sm[DP_BR_PHRASE], variety = e->sm[DP_BR_VARIETY];
        float inhale = e->sm[DP_BR_INHALE];
        int singing = 0, breathing = 0;
        for (int i = 0; i < NOSC; i++) {
            if (!v->osc[i].active || gt[i] < 1e-3f) continue;
            singing++;
            breathing += v->osc[i].bst == 1 || v->osc[i].bst == 2;
        }
        int limit = (int)(e->eff[DP_BR_ATONCE] * (float)singing + 0.5f);
        if (limit < 1) limit = 1;
        for (int i = 0; i < NOSC; i++) {
            Osc *o = &v->osc[i];
            if (o->blen <= 0.0f) { // a new singer: somewhere in a phrase of its own
                o->blen = phrase * (1.0f + variety * frands(&o->rng));
                if (o->blen < 2.0f) o->blen = 2.0f;
                o->bt = frand(&o->rng) * o->blen;
                o->bst = 0;
            }
            o->bt += dt;
            switch (o->bst) {
            case 0:
                if (o->bt >= o->blen && depth > 0.0f && gt[i] >= 1e-3f) {
                    if (breathing < limit) {
                        o->bst = 1;
                        o->bt = 0.0f;
                        breathing++;
                    }
                } else if (o->bt >= o->blen && depth <= 0.0f) {
                    o->bt = 0.0f; // (not breathing: the phrase goes on)
                }
                break;
            case 1:
                if (o->bt >= BR_RELEASE) {
                    o->bst = 2;
                    o->bt = 0.0f;
                }
                break;
            case 2:
                if (o->bt >= inhale) {
                    o->bst = 3;
                    o->bt = 0.0f;
                }
                break;
            default:
                if (o->bt >= BR_ATTACK) {
                    o->bst = 0;
                    o->bt = 0.0f;
                    o->blen = phrase * (1.0f + variety * frands(&o->rng));
                    if (o->blen < 2.0f) o->blen = 2.0f;
                }
                break;
            }
            float b = o->bst == 0 ? 1.0f : o->bst == 1 ? 1.0f - o->bt / BR_RELEASE : o->bst == 2 ? 0.0f : o->bt / BR_ATTACK;
            b = smooth3(clampf(b, 0.0f, 1.0f));
            o->bshow = b;
            o->bmul = 1.0f - depth * (1.0f - b);
        }
    }

    float normT = 1.0f / D_SQRT(sumsq > 1.0f ? sumsq : 1.0f);
    v->norm += (normT - v->norm) * clampf(dt * 20.0f, 0.0f, 1.0f);
    v->act = sumsq > 1.0f ? 1.0f : sumsq;

    // ---- oscillators ------------------------------------------------------
    float posBase = S[DV_POS];
    float stereo = S[DV_STEREO];
    for (int i = 0; i < NOSC; i++) {
        Osc *o = &v->osc[i];
        int t = i / NUNI, u = i % NUNI;
        float w1 = wander_tick(&o->w1, &o->rng, dt, 0.6f * rateMul);
        float w2 = wander_tick(&o->w2, &o->rng, dt, 0.15f * rateMul);
        float w3 = wander_tick(&o->w3, &o->rng, dt, 0.3f * rateMul);
        float w4 = wander_tick(&o->w4, &o->rng, dt, 0.08f * rateMul);
        float g1 = gt[i] * v->norm * (v->choir ? o->bmul : 1.0f);
        // its place in the stereo field, drifting slowly; equal-power (approximated without trig)
        float pan = clampf(stereo * (PAN_U[u] + PAN_T[t] * (u == 0 ? 1.0f : 0.4f) + 0.3f * w4), -1.0f, 1.0f);
        float pw = 0.5f * (1.0f + 0.4142f * (1.0f - pan * pan));
        o->panL = (1.0f - pan) * pw;
        o->panR = (1.0f + pan) * pw;
        float gl1 = g1 * o->panL, gr1 = g1 * o->panR;
        o->dispGain = gt[i];
        o->dispPan = pan;
        if (!o->active || v->bankWave[o->bank] < 0 || (g1 < 1e-5f && o->gPrevL + o->gPrevR < 1e-5f)) {
            o->phase += o->inc * (uint32_t)n;
            o->gPrevL = gl1;
            o->gPrevR = gr1;
            continue;
        }
        float sgn = (t & 1) ? -1.0f : 1.0f;
        float cents;
        if (v->choir) {
            o->vibPh += TWO_PI_F * o->vibRate * dt;
            if (o->vibPh > TWO_PI_F) o->vibPh -= TWO_PI_F;
            cents = detCents * (0.35f * DET_U[u] * sgn + 0.9f * w2) + fl * fl * 22.0f * w1 +
                    fl * 6.0f * D_SIN(o->vibPh) * (0.6f + 0.4f * w3);
            // a breath bends the note: it sags as the singer lets go, and comes in from below
            float bd = e->sm[DP_BREATHE];
            if (o->bst == 1) cents -= bd * 10.0f * (o->bt / BR_RELEASE);
            else if (o->bst == 3) cents -= bd * 18.0f * (1.0f - o->bt / BR_ATTACK);
        } else {
            cents = detCents * DET_U[u] * sgn * (1.0f + 0.11f * (float)t) + fl * fl * 22.0f * w1;
        }
        int pc = o->semis % 12, po = o->semis / 12;
        if (pc < 0) {
            pc += 12;
            po--;
        }
        float rel = just ? JUST[pc] * D_EXP2((float)po) : D_EXP2((float)o->semis / 12.0f);
        float hz = tune * D_EXP2((float)(36 + o->key - 69 + 12 * o->shift) / 12.0f) * rel;
        if (o->level < 0) {
            float maxH = 0.5f * sr / (hz * 1.15f);
            int L = 0;
            while (L < NL - 1 && (float)LV_HARM[L] > maxH) L++;
            o->level = L;
        }
        o->dispMidi = (float)(36 + o->key + o->semis + 12 * o->shift);
        o->dispCents = cents;
        hz *= D_EXP2(cents * (1.0f / 1200.0f));
        float x = hz * e->invSr;
        if (x > 0.49f) x = 0.49f;
        o->inc = ((uint32_t)(int32_t)(x * 2147483648.0f)) << 1;
        float fp = clampf(posBase + fl * 0.22f * w3, 0.0f, 1.0f) * (float)(NF - 1);
        osc_render(v, o, fp, gl1, gr1, bus[0], bus[1], n, invN);
    }
    // ghosts: the old notes and waves, fading out where they were
    float fpg = clampf(posBase, 0.0f, 1.0f) * (float)(NF - 1);
    for (int gi = 0; gi < NGHOST; gi++) {
        Osc *g = &v->ghost[gi];
        if (!g->active) continue;
        g->env -= g->rate;
        if (g->env <= 0.0f) {
            g->env = 0.0f;
            g->active = 0;
        }
        float a = g->g0 * smooth3(g->env) * v->norm * (v->choir ? g->bmul : 1.0f); // (the breath it had)
        osc_render(v, g, fpg, a * g->panL, a * g->panR, bus[0], bus[1], n, invN);
    }

    // ---- vowel bank -------------------------------------------------------
    float vmTarget = E[DV_VOWEL_ON] > 0.5f ? 1.0f : 0.0f;
    float vm0 = v->vowelMix, vm1 = vm0;
    float vmTime = e->vowelTime * 5.0f > 0.2f ? e->vowelTime * 5.0f : 0.2f; // the vowel filter in or out: the glide too
    if (vm1 < vmTarget) {
        vm1 += dt / vmTime;
        if (vm1 > 1.0f) vm1 = 1.0f;
    } else if (vm1 > vmTarget) {
        vm1 -= dt / vmTime;
        if (vm1 < 0.0f) vm1 = 0.0f;
    }
    v->vowelMix = vm1;
    {
        int a = (int)E[DV_VOWEL1], b = (int)E[DV_VOWEL2];
        float c = v->vInit ? clampf(dt / e->vowelTime, 0.0f, 1.0f) : 1.0f;
        v->vInit = 1;
        // two stages: a new vowel sets off slowly, moves, and settles (an S over the glide time)
        for (int f = 0; f < NFORM; f++) {
            v->wLogF[0][f] += (D_LOG(VOW_F[a][f]) - v->wLogF[0][f]) * c;
            v->wLogF[1][f] += (D_LOG(VOW_F[b][f]) - v->wLogF[1][f]) * c;
            v->wDb[0][f] += (VOW_DB[a][f] - v->wDb[0][f]) * c;
            v->wDb[1][f] += (VOW_DB[b][f] - v->wDb[1][f]) * c;
            v->wLogBw[0][f] += (D_LOG(VOW_BW[a][f]) - v->wLogBw[0][f]) * c;
            v->wLogBw[1][f] += (D_LOG(VOW_BW[b][f]) - v->wLogBw[1][f]) * c;
            for (int k = 0; k < 2; k++) {
                v->vLogF[k][f] += (v->wLogF[k][f] - v->vLogF[k][f]) * c;
                v->vDb[k][f] += (v->wDb[k][f] - v->vDb[k][f]) * c;
                v->vLogBw[k][f] += (v->wLogBw[k][f] - v->vLogBw[k][f]) * c;
            }
        }
    }
    float mix = S[DV_VMIX];
    // SIZE up: a bigger voice, its formants lower (0.5 neutral, 0..1 = x1.37..x0.73)
    float size = D_EXP2((0.5f - e->sm[DP_VOICE_SIZE]) * 0.9f);
    float bwScale = 2.2f * D_EXP2(-S[DV_VRES] * 3.8f);
    if (vm0 > 0.0f || vm1 > 0.0f) {
        float breath = e->sm[DP_BREATH] * 0.05f * v->act;
        // LOWS: everything below the crossover skips the vowel bank and is
        // added back untouched ("reintroduce the lows").
        v->bodyCoef = 1.0f - D_EXP(-TWO_PI_F * 20.0f * D_POW(25.0f, S[DV_LOWS]) / sr);
        for (int b = 0; b < NBUS; b++) {
            float hum = 1.0f + 0.03f * fl * wander_tick(&v->busW[b], &v->rng, dt, 0.25f * rateMul);
            float sz = size * BUS_SIZE[b] * hum;
            float fg[NFORM];
            for (int f = 0; f < NFORM; f++) {
                float hz = clampf(D_EXP(lerpf(v->vLogF[0][f], v->vLogF[1][f], mix)) * sz, 40.0f, 0.45f * sr);
                float bw = D_EXP(lerpf(v->vLogBw[0][f], v->vLogBw[1][f], mix)) * bwScale;
                float q = clampf(hz / bw, 0.7f, 90.0f);
                float amp = D_EXP2(lerpf(v->vDb[0][f], v->vDb[1][f], mix) * 0.16609640f) * D_POW(q * 0.1f, 0.25f);
                svf_set(&v->form[b][f], hz, q, sr);
                // normalised band-pass (k * v1); alternating sign avoids notches between formants
                fg[f] = amp / q * ((f & 1) ? -1.0f : 1.0f);
                if (b == 0) {
                    v->dispF[f] = hz;
                    v->dispA[f] = amp;
                    v->dispQ[f] = q;
                }
            }
            float *x = bus[b];
            float m = vm0, mStep = (vm1 - vm0) * invN;
            float b1 = v->bodyLp[b][0], b2 = v->bodyLp[b][1], bc = v->bodyCoef;
            Svf *F = v->form[b];
            for (int s = 0; s < n; s++) {
                float in = x[s];
                b1 += (in - b1) * bc;
                b2 += (b1 - b2) * bc;
                float xin = in - b2 + frands(&v->rng) * breath;
                float y = 0.0f;
                for (int f = 0; f < NFORM; f++) {
                    Svf *q = &F[f];
                    float v3 = xin - q->ic2;
                    float v1 = q->a1 * q->ic1 + q->a2 * v3;
                    float v2 = q->ic2 + q->a2 * q->ic1 + q->a3 * v3;
                    q->ic1 = 2.0f * v1 - q->ic1;
                    q->ic2 = 2.0f * v2 - q->ic2;
                    y += fg[f] * v1;
                }
                x[s] = in + m * (b2 + y * 3.2f - in);
                m += mStep;
            }
            v->bodyLp[b][0] = b1;
            v->bodyLp[b][1] = b2;
        }
    } else {
        for (int f = 0; f < NFORM; f++) {
            float hz = D_EXP(lerpf(v->vLogF[0][f], v->vLogF[1][f], mix)) * size;
            float bw = D_EXP(lerpf(v->vLogBw[0][f], v->vLogBw[1][f], mix)) * bwScale;
            v->dispF[f] = hz;
            v->dispQ[f] = clampf(hz / bw, 0.7f, 90.0f);
            v->dispA[f] = D_EXP2(lerpf(v->vDb[0][f], v->vDb[1][f], mix) * 0.16609640f);
        }
    }

    // ---- stereo, low-pass, drive, volume ----------------------------------
    // mid / side: WIDTH 0 mono, 0.7 as the oscillators were placed, 1 wider still
    float side = e->sm[DP_WIDTH] * 1.43f;
    float sl[CTRL], srr[CTRL];
    for (int s = 0; s < n; s++) {
        float mid = 0.5f * (bus[0][s] + bus[1][s]), dif = 0.5f * (bus[0][s] - bus[1][s]) * side;
        sl[s] = mid + dif;
        srr[s] = mid - dif;
    }

    float fc = 30.0f * D_EXP2(S[DV_LPF] * 9.4f);
    float res = S[DV_RES];
    float q2 = 0.7f + res * res * 11.0f;
    for (int c = 0; c < 2; c++) {
        svf_set(&v->lp[c][0], fc, 0.6f, sr);
        svf_set(&v->lp[c][1], fc, q2, sr);
    }
    v->lpGain = 1.0f / (1.0f + res * res * 1.5f);
    float d = S[DV_DRIVE];
    v->drvG = 1.0f + d * d * 24.0f;
    v->drvComp = 1.0f / D_SQRT(v->drvG);
    float vol1 = S[DV_VOL] * S[DV_VOL] * 2.0f;
    float pre = v->lpGain * v->drvG, comp = v->drvComp;
    for (int c = 0; c < 2; c++) {
        float *x = c ? srr : sl;
        Svf *f1 = &v->lp[c][0], *f2 = &v->lp[c][1];
        float vol = v->volPrev, volStep = (vol1 - v->volPrev) * invN;
        for (int s = 0; s < n; s++) {
            float v3 = x[s] - f1->ic2;
            float v1 = f1->a1 * f1->ic1 + f1->a2 * v3;
            float v2 = f1->ic2 + f1->a2 * f1->ic1 + f1->a3 * v3;
            f1->ic1 = 2.0f * v1 - f1->ic1;
            f1->ic2 = 2.0f * v2 - f1->ic2;
            v3 = v2 - f2->ic2;
            v1 = f2->a1 * f2->ic1 + f2->a2 * v3;
            v2 = f2->ic2 + f2->a2 * f2->ic1 + f2->a3 * v3;
            f2->ic1 = 2.0f * v1 - f2->ic1;
            f2->ic2 = 2.0f * v2 - f2->ic2;
            x[s] = D_TANH(v2 * pre) * comp * vol;
            vol += volStep;
        }
    }
    v->volPrev = vol1;

    // ---- chorus -----------------------------------------------------------
    Chorus *ch = &v->ch;
    static const float CH_HZ[3] = {0.19f, 0.33f, 0.53f};
    static const float CH_BASE[3] = {0.011f, 0.013f, 0.017f};
    static const float CH_DEPTH[3] = {0.0035f, 0.0035f, 0.004f};
    float dNew[3], dStep[3], dCur[3];
    for (int k = 0; k < 3; k++) {
        ch->ph[k] += TWO_PI_F * CH_HZ[k] * dt;
        if (ch->ph[k] > TWO_PI_F) ch->ph[k] -= TWO_PI_F;
        dNew[k] = (CH_BASE[k] + CH_DEPTH[k] * D_SIN(ch->ph[k])) * sr;
        dCur[k] = ch->dPrev[k];
        dStep[k] = (dNew[k] - dCur[k]) * invN;
        ch->dPrev[k] = dNew[k];
    }
    float cm1 = S[DV_CHORUS];
    float cm = v->chMixPrev, cmStep = (cm1 - cm) * invN;
    v->chMixPrev = cm1;
    int csz = ch->size;
    for (int s = 0; s < n; s++) {
        float l = sl[s], r = srr[s];
        ch->b[0][ch->w] = l;
        ch->b[1][ch->w] = r;
        float tap[3];
        for (int k = 0; k < 3; k++) {
            tap[k] = rd(ch->b[k == 1 ? 1 : 0], csz, ch->w, dCur[k]);
            dCur[k] += dStep[k];
        }
        // extra tap reads the right channel for width
        float tapR = rd(ch->b[1], csz, ch->w, (dCur[2] - dStep[2]) * 1.07f);
        float wetL = 0.62f * tap[0] + 0.38f * tapR;
        float wetR = 0.62f * tap[1] + 0.38f * tap[2];
        if (++ch->w >= csz) ch->w = 0;
        float dry = 1.0f - 0.35f * cm;
        outL[s] += l * dry + wetL * cm * 0.9f;
        outR[s] += r * dry + wetR * cm * 0.9f;
        cm += cmStep;
    }
}

// ---------------------------------------------------------------------------
// Reverb: 8-line feedback delay network with input diffusion

static void reverb_tick(Reverb *r, float decayParam, float sr)
{
    float rt60 = 2.0f * D_POW(20.0f, decayParam); // 2 .. 40 s
    float gsum = 0.0f;
    for (int i = 0; i < RV_N; i++) {
        r->g[i] = D_POW(10.0f, -3.0f * (r->len[i] / sr) / rt60);
        gsum += r->g[i] * r->g[i];
    }
    float g2 = gsum / (float)RV_N;
    r->outGain = 0.42f * D_SQRT(1.0f - g2 > 1e-5f ? 1.0f - g2 : 1e-5f);
}

static void reverb_process(Reverb *r, const float *inL, const float *inR, float *outL, float *outR, int n,
                           float shimmer)
{
    const float shGain = shimmer * 6.5f;
    for (int s = 0; s < n; s++) {
        float x[2];
        x[0] = r->pre[0][r->preIdx];
        x[1] = r->pre[1][r->preIdx];
        r->pre[0][r->preIdx] = inL[s];
        r->pre[1][r->preIdx] = inR[s];
        if (++r->preIdx >= r->preLen) r->preIdx = 0;

        // shimmer: the last output an octave up (a delay read at twice the speed, two windows
        // half a cycle apart), its lows taken out, fed back in; rises in octaves as it rings
        r->sh[r->shW] = r->shPrev;
        if (shGain > 0.0f) {
            float p1 = r->shPh, p2 = p1 + 0.5f;
            if (p2 >= 1.0f) p2 -= 1.0f;
            float w1 = 1.0f - D_FABS(2.0f * p1 - 1.0f), w2 = 1.0f - D_FABS(2.0f * p2 - 1.0f);
            float y = rd(r->sh, r->shSize, r->shW, 2.0f + (1.0f - p1) * r->shWin) * w1 +
                      rd(r->sh, r->shSize, r->shW, 2.0f + (1.0f - p2) * r->shWin) * w2;
            r->shLp += (y - r->shLp) * 0.03f;
            y = D_TANH((y - r->shLp) * shGain);
            x[0] += y;
            x[1] += y;
        }
        r->shPh += r->shInc;
        if (r->shPh >= 1.0f) r->shPh -= 1.0f;
        if (++r->shW >= r->shSize) r->shW = 0;

        for (int c = 0; c < 2; c++) {
            float y = x[c];
            for (int a = 0; a < 4; a++) {
                float *b = r->ap[c][a];
                int i = r->apIdx[c][a];
                float dly = b[i];
                float o = dly - 0.6f * y;
                b[i] = y + 0.6f * o;
                if (++i >= r->apLen[c][a]) i = 0;
                r->apIdx[c][a] = i;
                y = o;
            }
            x[c] = y;
        }

        float d[RV_N];
        float sum = 0.0f;
        for (int i = 0; i < RV_N; i++) {
            float len = r->len[i];
            if (i < 4) {
                r->modPh[i] += r->modInc[i];
                if (r->modPh[i] > TWO_PI_F) r->modPh[i] -= TWO_PI_F;
                len += r->modDepth * D_SIN(r->modPh[i]);
            }
            float v = rd(r->buf[i], r->size[i], r->w[i], len);
            r->lp[i] += (v - r->lp[i]) * r->damp;
            d[i] = r->lp[i];
            sum += d[i];
        }
        sum *= 2.0f / (float)RV_N;
        for (int i = 0; i < RV_N; i++) {
            r->buf[i][r->w[i]] = (d[i] - sum) * r->g[i] + x[i & 1] * 0.5f;
            if (++r->w[i] >= r->size[i]) r->w[i] = 0;
        }

        outL[s] = (d[0] - d[2] + d[4] - d[6]) * r->outGain;
        outR[s] = (d[1] - d[3] + d[5] - d[7]) * r->outGain;
        r->shPrev = 0.5f * (outL[s] + outR[s]);
    }
}

// ---------------------------------------------------------------------------
// Migration

int drone_migrate(const float *in, int n, float *out, int mods)
{
    float dv[DP_COUNT], dm[NLFO * DP_COUNT];
    if (n == DP_COUNT) {
        memcpy(out, in, sizeof(float) * DP_COUNT);
        return 1;
    }
    if (n != DRONE_COUNT_V1 && n != DRONE_COUNT_V2 && n != DRONE_COUNT_V3) return 0;
    // v1: 16 globals (DP_KEY..DP_POWER), then two voices of 19 (DV_CHORD..DV_LOWS);
    // v2: 17 globals (+DP_SHIMMER), two voices of 20 (+DV_STEREO);
    // since then the LFOs 2 and 3, the sequencer and DV_FOLLOW came, each after the last of its kind
    // v3: 43 globals (+ LFOs 2 and 3, the sequencer), two voices of 21 (+DV_FOLLOW); then the breathing came
    int ng = n == DRONE_COUNT_V1 ? 16 : n == DRONE_COUNT_V2 ? 17 : 43;
    int nv = n == DRONE_COUNT_V1 ? 19 : n == DRONE_COUNT_V2 ? 20 : 21;
    drone_preset_get(0, dv, dm);
    for (int i = 0; i < DP_COUNT; i++) out[i] = mods ? 0.0f : dv[i];
    for (int i = 0; i < ng; i++) out[i] = in[i];
    for (int v = 0; v < 2; v++)
        for (int d = 0; d < nv; d++) out[DP_VOICE_BASE + v * DV_COUNT + d] = in[ng + v * nv + d];
    // v1's voice size ran the other way (up: formants higher); now up is a bigger voice
    if (n == DRONE_COUNT_V1) out[DP_VOICE_SIZE] = mods ? -out[DP_VOICE_SIZE] : 1.0f - out[DP_VOICE_SIZE];
    return 1;
}

// ---------------------------------------------------------------------------
// Render

void drone_render(DroneEngine *e, float *left, float *right, int frames)
{
    drone_render_input(e, 0, 0, 0.0f, 0.0f, 0.0f, left, right, frames);
}

void drone_render_input(DroneEngine *e, const float *inL, const float *inR, float wet, float decay, float shimmer,
                        float *left, float *right, int frames)
{
#ifdef DRONE_INPUT
    if (!inR) inR = inL;
    wet = clampf(wet, 0.0f, 1.0f);
    decay = clampf(decay, 0.0f, 1.0f);
    shimmer = clampf(shimmer, 0.0f, 1.0f);
#else
    (void)inL; // (built without the input's reverb: the input is ignored)
    (void)inR;
    (void)wet;
    (void)decay;
    (void)shimmer;
#endif
#if defined(__aarch64__)
    uint64_t fpcr;
    __asm__ volatile("mrs %0, fpcr" : "=r"(fpcr));
    __asm__ volatile("msr fpcr, %0" : : "r"(fpcr | (1ull << 24)));
#endif
    const float sr = e->sr;
    const float dcR = 1.0f - TWO_PI_F * 12.0f / sr;
    const float limAtt = 1.0f - D_EXP(-1.0f / (0.0008f * sr));
    const float limRel = 1.0f - D_EXP(-1.0f / (0.25f * sr));

    int done = 0;
    while (done < frames) {
        int n = frames - done;
        if (n > CTRL) n = CTRL;
        float dt = (float)n / sr;

        lfo_tick(e, dt);
        params_tick(e, dt);
        seq_tick(e, dt);

        float ml[CTRL], mr[CTRL], wl[CTRL], wr[CTRL];
        memset(ml, 0, sizeof(ml));
        memset(mr, 0, sizeof(mr));
        voice_render(e, &e->voice[0], 0, n, dt, ml, mr);
        voice_render(e, &e->voice[1], 1, n, dt, ml, mr);

        reverb_tick(&e->rev, e->sm[DP_REV_DECAY], sr);
        reverb_process(&e->rev, ml, mr, wl, wr, n, e->sm[DP_SHIMMER]);

        // audio from outside: through a reverb of its own, wet / dry, beside the drone (not through it, and
        // not switched off with it); only the limiter is shared
        float xL[CTRL], xR[CTRL];
        int hasIn = 0;
#ifdef DRONE_INPUT
        if (inL) {
            float c = 1.0f - D_EXP(-dt / 0.03f);
            float w0 = e->inWet;
            e->inWet += (wet - e->inWet) * c;
            e->inDecay += (decay - e->inDecay) * c;
            float il[CTRL], ir[CTRL];
            reverb_tick(&e->inRev, e->inDecay, sr);
            reverb_process(&e->inRev, inL + done, inR + done, il, ir, n, shimmer);
            float d0 = D_COS(w0 * 0.5f * PI_F), d1 = D_COS(e->inWet * 0.5f * PI_F);
            float g0 = D_SIN(w0 * 0.5f * PI_F) * 2.6f, g1 = D_SIN(e->inWet * 0.5f * PI_F) * 2.6f; // (a voice is no drone: its reverb louder)
            float ds = (d1 - d0) / (float)n, gs = (g1 - g0) / (float)n;
            for (int s = 0; s < n; s++) {
                xL[s] = inL[done + s] * d0 + il[s] * g0;
                xR[s] = inR[done + s] * d0 + ir[s] * g0;
                d0 += ds;
                g0 += gs;
            }
            hasIn = 1;
        }
#endif

        float rv = e->sm[DP_REVERB];
        float dryG = D_COS(rv * 0.4f * PI_F), wetG = D_SIN(rv * 0.5f * PI_F) * 1.3f;

        // power fades in over ~1.5 s, out over ~2.5 s
        float pt = e->p[DP_POWER] > 0.5f ? 1.0f : 0.0f;
        if (e->power < pt) {
            e->power += dt / 1.5f;
            if (e->power > 1.0f) e->power = 1.0f;
        } else if (e->power > pt) {
            e->power -= dt / 2.5f;
            if (e->power < 0.0f) e->power = 0.0f;
        }
        float vol = e->sm[DP_VOLUME];
        float m1 = vol * vol * 1.5f * e->power * e->power;
        float m = e->masterPrev, mStep = (m1 - m) / (float)n;
        e->masterPrev = m1;

        float pk = e->peak;
        for (int s = 0; s < n; s++) {
            float x[2];
            x[0] = (ml[s] * dryG + wl[s] * wetG) * m;
            x[1] = (mr[s] * dryG + wr[s] * wetG) * m;
            if (hasIn) {
                x[0] += xL[s];
                x[1] += xR[s];
            }
            m += mStep;
            for (int c = 0; c < 2; c++) {
                float y = x[c] - e->dcX[c] + dcR * e->dcY[c];
                e->dcX[c] = x[c];
                e->dcY[c] = y;
                x[c] = y;
            }
            float a = D_FABS(x[0]) > D_FABS(x[1]) ? D_FABS(x[0]) : D_FABS(x[1]);
            e->limEnv += (a - e->limEnv) * (a > e->limEnv ? limAtt : limRel);
            float g = e->limEnv > 0.85f ? 0.85f / e->limEnv : 1.0f;
            float l = clampf(x[0] * g, -0.98f, 0.98f), r = clampf(x[1] * g, -0.98f, 0.98f);
            left[done + s] = l;
            right[done + s] = r;
            float al = D_FABS(l) > D_FABS(r) ? D_FABS(l) : D_FABS(r);
            if (al > pk) pk = al;
        }
        e->peak = pk;
        done += n;
    }
#if defined(__aarch64__)
    __asm__ volatile("msr fpcr, %0" : : "r"(fpcr));
#endif
}
