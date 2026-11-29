/* STRING: a Karplus-Strong plucked string, with its physics on the screen.
 *
 * How it works: each voice is a loop of N samples (a delay line). A pluck fills the loop with noise; then the
 * loop plays round and round. N samples per trip = one period, so the pitch is 44100 / N Hz. On every trip each
 * sample is averaged with its neighbour (TONE: highs lose more than lows, so the sound mellows like a real
 * string) and scaled down a little (DECAY). That's the whole instrument.
 *
 *   keys        pluck (lift the key to damp the string, like a finger)
 *   OCT- OCT+   octave
 *   KNOB1 DECAY  how long it rings (seconds until -60 dB)
 *   KNOB2 TONE   dark (averages a lot) .. bright (barely)
 *   KNOB3 POS    where along the string it's plucked: the harmonics at multiples of 1/POS vanish
 *   KNOB4 PICK   soft (rounded noise) .. hard (raw noise)
 *   HOME         a page explaining it
 *   USB-MIDI     notes in play too
 *
 * The screen: the string itself (rebuilt from the loop), its first 16 harmonics live, and the numbers.
 * Integers only (the FM-1 has no FPU): Q15 / Q16 fixed point throughout. */
#include "fm1.h"

#define VOICES 6
#define BUF 2048 /* longest loop: notes below ~22 Hz go up an octave */
#define MASK (BUF - 1)

/* samples per period of each MIDI note at 44100 Hz, Q16 (generated: 44100 / f * 65536) */
static const uint32_t PERIOD[128] = {
    353499105u, 333658725u, 314931900u, 297256130u, 280572426u, 264825105u, 249961614u, 235932347u,
    222690482u, 210191825u, 198394665u, 187259628u, 176749553u, 166829362u, 157465950u, 148628065u,
    140286213u, 132412553u, 124980807u, 117966173u, 111345241u, 105095913u, 99197332u, 93629814u,
    88374776u, 83414681u, 78732975u, 74314033u, 70143106u, 66206276u, 62490404u, 58983087u,
    55672620u, 52547956u, 49598666u, 46814907u, 44187388u, 41707341u, 39366487u, 37157016u,
    35071553u, 33103138u, 31245202u, 29491543u, 27836310u, 26273978u, 24799333u, 23407453u,
    22093694u, 20853670u, 19683244u, 18578508u, 17535777u, 16551569u, 15622601u, 14745772u,
    13918155u, 13136989u, 12399667u, 11703727u, 11046847u, 10426835u, 9841622u, 9289254u,
    8767888u, 8275785u, 7811300u, 7372886u, 6959078u, 6568495u, 6199833u, 5851863u,
    5523424u, 5213418u, 4920811u, 4644627u, 4383944u, 4137892u, 3905650u, 3686443u,
    3479539u, 3284247u, 3099917u, 2925932u, 2761712u, 2606709u, 2460405u, 2322314u,
    2191972u, 2068946u, 1952825u, 1843221u, 1739769u, 1642124u, 1549958u, 1462966u,
    1380856u, 1303354u, 1230203u, 1161157u, 1095986u, 1034473u, 976413u, 921611u,
    869885u, 821062u, 774979u, 731483u, 690428u, 651677u, 615101u, 580578u,
    547993u, 517237u, 488206u, 460805u, 434942u, 410531u, 387490u, 365741u,
    345214u, 325839u, 307551u, 290289u, 273997u, 258618u, 244103u, 230403u};

static int32_t loopbuf[VOICES][BUF] POOL; /* the strings: samples x 256 (8 bits finer than the output, so a
                                           * quiet string fades out smoothly instead of being rounded away) */
#define FINE 8
#define LIM (32767 << FINE)
static int16_t exc[VOICES][BUF] POOL; /* a pluck, made in loop(), put in by audio() */
static int16_t scratch[BUF];

static struct {
  volatile uint8_t active;  /* audio() runs it; audio() stops it when it's silent */
  volatile uint8_t pending; /* 1 replace the loop with exc, 2 add exc to it (plucking a ringing string) */
  volatile uint32_t n;      /* the loop: whole samples ... */
  volatile int32_t apc;     /* ... plus a fraction, by an allpass filter (coefficient Q15: lossless, exact) */
  volatile int32_t damp;    /* TONE for this note: weight of the neighbour, Q15 */
  volatile int32_t gain;    /* feedback per trip, Q16 */
  volatile int32_t peak;    /* loudest sample of the last block */
  volatile uint32_t w;      /* write position */
  int32_t prev;             /* last sample read (for the averaging) */
  int32_t ax, ay;           /* the allpass's last input and output */
  uint32_t period;          /* Q16 */
  uint32_t len;             /* samples of the pluck */
  uint8_t note, released;
} voice[VOICES];

static volatile int32_t damp_q15; /* TONE: weight of the neighbour, 0 .. 0.5 */

static struct {
  int8_t octave;
  uint8_t knob[4];
} saved = {0, {70, 64, 46, 90}};

enum { K_DECAY,
       K_TONE,
       K_POS,
       K_PICK };

/* ---- the sound: runs in the audio interrupt */
void audio(int32_t *out, uint32_t frames) {
  for (int v = 0; v < VOICES; v++) {
    int32_t *b = loopbuf[v];
    uint32_t w = voice[v].w;
    if (voice[v].pending) { /* a pluck: lay the noise into the loop, just behind where it reads next */
      const int16_t *e = exc[v];
      uint32_t n = voice[v].len;
      for (uint32_t i = 0; i < n; i++) {
        uint32_t j = (w + BUF - n + i) & MASK;
        int32_t s = (voice[v].pending == 2 ? b[j] : 0) + (e[i] << FINE);
        b[j] = s > LIM ? LIM : s < -LIM ? -LIM
                                        : s;
      }
      if (voice[v].pending == 1) {
        voice[v].prev = voice[v].ax = voice[v].ay = 0;
      }
      voice[v].pending = 0;
      voice[v].active = 1;
    }
    if (!voice[v].active) {
      continue;
    }
    uint32_t n = voice[v].n;
    int32_t g = voice[v].gain, prev = voice[v].prev, pk = 0;
    int32_t c = voice[v].apc, dmp = voice[v].damp, ax = voice[v].ax, ay = voice[v].ay;
    for (uint32_t i = 0; i < frames; i++) {
      int32_t x = b[(w - n) & MASK];                             /* the sample from one trip ago */
      int32_t s = (int32_t)(((int64_t)c * (x - ay)) >> 15) + ax; /* allpass: delays it by the fraction of a sample, keeps every
                                                                  * harmonic's level */
      ax = x, ay = s;
      int32_t y = s - (int32_t)(((int64_t)(s - prev) * dmp) >> 15); /* average with the neighbour: the lowpass */
      prev = s;
      int32_t fb = (int32_t)(((int64_t)y * g) >> 16); /* lose a little every trip */
      fb += fb < 0;                                   /* (rounding to 0: a residue of -1s would circulate for ever) */
      b[w] = fb > LIM ? LIM : fb < -LIM ? -LIM
                                        : fb;
      w = (w + 1) & MASK;
      int32_t o = (y >> FINE) * 3 >> 2;
      out[2 * i] += o;
      out[2 * i + 1] += o;
      pk = y > pk ? y : -y > pk ? -y
                                : pk;
    }
    voice[v].w = w;
    voice[v].prev = prev;
    voice[v].ax = ax, voice[v].ay = ay;
    voice[v].peak = pk;
    if (pk < (4 << FINE)) { /* -78 dB: silent */
      voice[v].active = 0;
    }
  }
}

/* ---- the numbers behind the knobs */
static uint32_t t60_ms(void) { /* DECAY 0..127 -> 150 ms .. 20 s, exponentially */
  int d = saved.knob[K_DECAY];
  uint32_t t = 150u << (d / 18);
  return t + t * (uint32_t)(d % 18) / 26;
}

static int32_t pos_q16(void) { /* POS 0..127 -> 3% .. 50% of the string */
  return 1966 + saved.knob[K_POS] * 30802 / 127;
}

static int32_t gain_for(uint32_t period, uint32_t t60) { /* per-trip gain that reaches -60 dB in t60 ms */
  uint32_t k = 672770000u / t60;                         /* ln(1000) / (SR * t60) * 2^32 */
  uint32_t x = (uint32_t)(((uint64_t)k * period) >> 32); /* loss per trip, Q16 */
  if (x > 65535) {
    x = 65535;
  }
  int32_t g = 65536 - (int32_t)x + (int32_t)((x * x) >> 17); /* e^-x ~ 1 - x + x^2/2 */
  return g < 0 ? 0 : g > 65535 ? 65535
                               : g;
}

static void update_voices(void) { /* the knobs act on ringing strings too */
  damp_q15 = (127 - saved.knob[K_TONE]) * 16384 / 127;
  uint32_t t = t60_ms(), tr = t < 120 ? t : 120; /* a lifted finger damps: 120 ms */
  for (int v = 0; v < VOICES; v++) {
    uint32_t p = voice[v].period;
    if (!p) {
      continue;
    }
    /* TONE weakens above A3 (period 200), as 1/f^2: high strings make many more trips a second, and would
     * otherwise lose their sound in a blink */
    int32_t dmp = damp_q15, pk = (int32_t)(p >> 8);
    if (pk < 200 * 256) {
      int32_t r = pk * 32768 / (200 * 256);
      dmp = (int32_t)(((int64_t)dmp * ((r * r) >> 15)) >> 15);
    }
    /* one trip must take exactly the period: whole samples + the allpass's fraction (0.1 .. 1.1, where it
     * behaves) + the averaging's own delay (dmp samples) */
    uint32_t d = p - (uint32_t)dmp * 2, n = (d - 6554) >> 16;
    int32_t eta = (int32_t)(d - (n << 16));
    voice[v].damp = dmp;
    voice[v].apc = (65536 - eta) * 32768 / (65536 + eta);
    voice[v].n = n;
    voice[v].gain = gain_for(p, voice[v].released ? tr : t);
  }
}

/* ---- plucking */
static uint32_t rng = 0x12345678u;
static int viz = -1; /* the voice on screen: the last one plucked */

static void make_pluck(int16_t *e, uint32_t n, int vel) {
  int32_t a = 1638 + saved.knob[K_PICK] * 31129 / 127; /* PICK: soft = smoothed noise */
  int32_t lp = 0, mean = 0, peak = 1;
  uint32_t p = (uint32_t)(((uint64_t)(uint32_t)pos_q16() * n) >> 16); /* POS, in samples */
  for (uint32_t i = 0; i < n; i++) {
    rng ^= rng << 13, rng ^= rng >> 17, rng ^= rng << 5;
    lp += ((((int32_t)rng >> 18) - lp) * a) >> 15;
    scratch[i] = (int16_t)lp;
  }
  for (uint32_t i = 0; i < n; i++) {     /* plucking at POS: the same shape, flipped, POS later. It cancels */
    int32_t j = (int32_t)i - (int32_t)p; /* the harmonics with a node there */
    if (j < 0) {
      j += (int32_t)n;
    }
    int32_t s = scratch[i] - scratch[j];
    e[i] = (int16_t)(s / 2);
    mean += s / 2;
  }
  mean /= (int32_t)n;
  for (uint32_t i = 0; i < n; i++) {
    int32_t s = e[i] - mean, m = s < 0 ? -s : s;
    e[i] = (int16_t)s;
    peak = m > peak ? m : peak;
  }
  int32_t scale = vel * 100 * 65536 / peak; /* every pluck as loud, whatever the knobs */
  for (uint32_t i = 0; i < n; i++) {
    e[i] = (int16_t)(((int64_t)e[i] * scale) >> 16);
  }
}

static void pluck(int note, int vel) {
  while (note < 22) {
    note += 12;
  }
  if (note > 120) {
    note = 120;
  }
  int pick = -1;
  for (int v = 0; v < VOICES && pick < 0; v++) { /* the same string, still ringing */
    if (voice[v].active && voice[v].note == note) {
      pick = v;
    }
  }
  int add = pick >= 0;
  for (int v = 0; v < VOICES && pick < 0; v++) { /* else a silent one */
    if (!voice[v].active && !voice[v].pending) {
      pick = v;
    }
  }
  if (pick < 0) { /* else the quietest */
    pick = 0;
    for (int v = 1; v < VOICES; v++) {
      if (voice[v].peak < voice[pick].peak) {
        pick = v;
      }
    }
  }
  if (!add) {
    voice[pick].active = 0;
  }
  voice[pick].note = (uint8_t)note;
  voice[pick].released = 0;
  voice[pick].period = PERIOD[note];
  voice[pick].len = PERIOD[note] >> 16;
  make_pluck(exc[pick], voice[pick].len, vel);
  update_voices();
  voice[pick].pending = add ? 2 : 1;
  viz = pick;
}

static void release(int note) {
  for (int v = 0; v < VOICES; v++) {
    if (voice[v].note == note) {
      voice[v].released = 1;
    }
  }
  update_voices();
}

/* ---- the screen */
#define ACCENT RGB(255, 170, 60)
#define DIM RGB(110, 110, 110)
#define RED RGB(255, 70, 70)
#define STR_Y 20 /* the string: 48 rows */
#define STR_H 48
#define SPEC_Y 88 /* the harmonics: 48 rows */
#define SPEC_H 48
#define HARM 16

static uint8_t help;

static void draw_header(void) {
  rect(0, 0, SCREEN_W, 16, BLACK);
  text(4, 0, "KARPLUS-STRONG", ACCENT, FONT_SMALL);
  text(SCREEN_W - 4 - text_width("HOME: HOW", FONT_SMALL), 0, "HOME: HOW", DIM, FONT_SMALL);
}

static void draw_string(void) { /* the string's shape, from the loop: y(x) = loop[x] - loop[N - x] */
  int cy = STR_Y + STR_H / 2;
  rect(0, STR_Y, SCREEN_W, STR_H, BLACK);
  rect(2, STR_Y + 12, 2, STR_H - 24, DIM); /* the two ends it's fixed at */
  rect(SCREEN_W - 4, STR_Y + 12, 2, STR_H - 24, DIM);
  int px = 4 + (int)((pos_q16() * 232) >> 16); /* where it's plucked */
  line(px - 3, STR_Y, px + 3, STR_Y, ACCENT);
  line(px - 2, STR_Y + 1, px + 2, STR_Y + 1, ACCENT);
  pixel(px, STR_Y + 2, ACCENT);
  if (viz < 0 || !voice[viz].active) {
    line(4, cy, SCREEN_W - 5, cy, DIM);
    return;
  }
  const int32_t *b = loopbuf[viz];
  uint32_t w = voice[viz].w, n = voice[viz].period >> 16, half = n / 2;
  int32_t pk = voice[viz].peak >> FINE;
  uint16_t col = pk > 3000 ? WHITE : pk > 600 ? ACCENT
                                              : RGB(160, 100, 40);
  int lx = 4, ly = cy;
  for (int i = 0; i <= 116; i++) {
    uint32_t x = (uint32_t)i * half / 116;
    int32_t val = (b[(w - 1 - x) & MASK] - b[(w - 1 - n + x) & MASK]) >> FINE;
    int32_t dy = (val * 128) >> 16;
    dy = dy > 22 ? 22 : dy < -22 ? -22
                                 : dy;
    int sx = 4 + i * 2 - (i == 116), sy = cy - (int)dy;
    if (i) {
      line(lx, ly, sx, sy, col);
      line(lx, ly + 1, sx, sy + 1, col);
    }
    lx = sx, ly = sy;
  }
}

static int log2q3(uint32_t m) { /* log2 in eighths */
  if (!m) {
    return 0;
  }
  int e = 31;
  while (!(m >> e)) {
    e--;
  }
  uint32_t mant = e >= 3 ? (m >> (e - 3)) & 7 : (m << (3 - e)) & 7;
  return e * 8 + (int)mant;
}

static int missing(int k) { /* harmonic k has a node at POS, so the pluck can't excite it */
  uint32_t f = (uint32_t)(k * pos_q16()) & 0xFFFF;
  return f < 3600 || f > 65536 - 3600;
}

static void draw_spectrum(void) { /* the first 16 harmonics of the string, now: a DFT over one period */
  static int32_t x[128];
  int base = SPEC_Y + SPEC_H - 8;
  rect(0, SPEC_Y, SCREEN_W, SPEC_H, BLACK);
  line(4, base + 1, SCREEN_W - 5, base + 1, DIM);
  int on = viz >= 0 && voice[viz].active;
  if (on) {
    const int32_t *b = loopbuf[viz];
    uint32_t w = voice[viz].w, n = voice[viz].period >> 16;
    for (uint32_t i = 0; i < 128; i++) {
      x[i] = b[(w - n + ((i * n) >> 7)) & MASK] >> (FINE - 4); /* 4 bits finer than the output */
    }
  }
  for (int k = 1; k <= HARM; k++) {
    int bx = 8 + (k - 1) * 14, h = 0;
    if (on) {
      int64_t re = 0, im = 0;
      for (uint32_t i = 0; i < 128; i++) {
        uint32_t ph = (uint32_t)k * i << 25;
        re += (int64_t)x[i] * sine(ph + 0x40000000u);
        im += (int64_t)x[i] * sine(ph);
      }
      uint64_t ar = (uint64_t)(re < 0 ? -re : re) >> 14, ai = (uint64_t)(im < 0 ? -im : im) >> 14;
      uint64_t mx = ar > ai ? ar : ai, mn = ar > ai ? ai : ar;
      uint64_t mag = mx + (mn * 3 >> 3);
      h = (log2q3(mag > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)mag) - 84) / 2; /* 1 px = 1.5 dB */
      h = h < 0 ? 0 : h > 38 ? 38
                             : h;
    }
    if (h) {
      rect(bx, base - h, 11, h, RGB(255, 210 - k * 9, 50 + k * 12));
    }
    if (missing(k)) {
      rect(bx, base + 3, 11, 2, RED);
    }
  }
}

static void draw_caption(void) {
  char s[40] = "GONE:", n[12];
  int at = 5, any = 0;
  for (int k = 1; k <= HARM; k++) {
    if (missing(k) && at < 30) {
      format_int(n, k);
      s[at++] = ' ';
      for (char *c = n; *c; c++) {
        s[at++] = *c;
      }
      any = 1;
    }
  }
  s[at] = 0;
  rect(0, SPEC_Y + SPEC_H, SCREEN_W, 16, BLACK);
  text(4, SPEC_Y + SPEC_H, "HARMONICS", DIM, FONT_SMALL);
  if (any) {
    text(SCREEN_W - 4 - text_width(s, FONT_SMALL), SPEC_Y + SPEC_H, s, RED, FONT_SMALL);
  }
}

static int append(char *s, const char *t) {
  int i = 0;
  while (*t) {
    s[i++] = *t++;
  }
  s[i] = 0;
  return i;
}

static void draw_info(void) { /* the note, its loop length, its pitch */
  static const char *const NAME[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
  char s[48], n[12];
  int at = 0;
  rect(0, 154, SCREEN_W, 16, BLACK);
  if (viz < 0) {
    text(4, 154, "PLAY A KEY", DIM, FONT_SMALL);
    return;
  }
  int note = voice[viz].note;
  uint32_t per = voice[viz].period;
  at += append(s + at, NAME[note % 12]);
  format_int(n, note / 12 - 1);
  at += append(s + at, n);
  at += append(s + at, "  LOOP ");
  format_int(n, (int32_t)(per >> 16));
  at += append(s + at, n);
  at += append(s + at, " = ");
  format_int(n, (int32_t)((SAMPLE_RATE * 65536u) / per));
  at += append(s + at, n);
  append(s + at, " HZ");
  text(4, 154, s, WHITE, FONT_SMALL);
}

static void knob_value(int k, char *v) {
  switch (k) {
    case K_DECAY: { /* seconds, one decimal under 10 */
      uint32_t t = t60_ms();
      format_int(v, (int32_t)(t / 1000));
      if (t < 10000) {
        int i = 0;
        while (v[i]) {
          i++;
        }
        v[i] = '.', v[i + 1] = (char)('0' + t % 1000 / 100), v[i + 2] = 0;
      }
      break;
    }
    case K_POS:
      format_int(v, (pos_q16() * 100 + 32768) >> 16);
      break;
    default:
      format_int(v, saved.knob[k] * 99 / 127);
  }
}

static void draw_knob(int k) {
  static const char *const LABEL[4] = {"DECAY S", "TONE", "POS %", "PICK"};
  char v[16];
  int x = k * 60;
  knob_value(k, v);
  rect(x, 178, 60, 52, BLACK);
  text(x + (60 - text_width(LABEL[k], FONT_SMALL)) / 2, 178, LABEL[k], DIM, FONT_SMALL);
  text(x + (60 - text_width(v, FONT_BIG)) / 2, 196, v, ACCENT, FONT_BIG);
}

static void draw_all(void) {
  clear(BLACK);
  draw_header();
  draw_string();
  draw_spectrum();
  draw_caption();
  draw_info();
  for (int k = 0; k < 4; k++) {
    draw_knob(k);
  }
}

static void draw_help(void) {
  static const char *const L[] = {
      "HOW A STRING IS FAKED",
      "",
      "1 Fill a loop of N samples",
      "  with noise: the pluck.",
      "2 Play it round and round.",
      "  One trip = one period:",
      "  pitch = 44100 / N Hz.",
      "3 Each trip, average each",
      "  sample with the next one",
      "  (TONE): highs fade first.",
      "4 Scale it down (DECAY).",
      "POS: plucking at 1/5 kills",
      "  harmonics 5, 10, 15...",
      "",
      "HOME: back",
  };
  clear(BLACK);
  for (int i = 0; i < (int)(sizeof L / sizeof L[0]); i++) {
    text(4, i * 16, L[i], i ? WHITE : ACCENT, FONT_SMALL);
  }
}

/* detents turned this pass -> steps: a slow turn is 1 a detent, a fast spin up to 4 */
static int accel(int e, int32_t detents) {
  static uint32_t last[ENC_COUNT];
  uint32_t now = millis(), dt = now - last[e];
  if (!detents) {
    return 0;
  }
  last[e] = now;
  return detents * (dt < 25 ? 4 : dt < 60 ? 2
                                          : 1);
}

void setup(void) {
  settings_load(&saved, sizeof saved);
  if (saved.octave < -2 || saved.octave > 2) {
    saved.octave = 0;
  }
  for (int k = 0; k < 4; k++) {
    if (saved.knob[k] > 127) {
      saved.knob[k] = 64;
    }
  }
  update_voices();
  draw_all();
  print("STRING: Karplus-Strong. Play the keys; HOME explains.");
}

void loop(void) {
  static uint8_t held[KEY_COUNT];
  static uint32_t changed_at, last_string, last_spec;
  static int dirty, was_on;
  int base = KEY_FIRST_NOTE + 12 * saved.octave;
  uint8_t st, d1, d2;
  int plucked = 0;

  for (int k = 0; k < KEY_COUNT; k++) {
    if (key_pressed(k)) {
      held[k] = (uint8_t)(base + k); /* a key damps the note it plucked, whatever the octave is now */
      pluck(held[k], 100);
      midi_send(0x90, held[k], 100);
      plucked = 1;
    }
    if (key_released(k)) {
      release(held[k]);
      midi_send(0x80, held[k], 0);
    }
    led_key(k, key_held(k));
  }
  while (midi_read(&st, &d1, &d2)) {
    if ((st & 0xF0) == 0x90 && d2) {
      pluck(d1, d2);
      plucked = 1;
    } else if ((st & 0xF0) == 0x80 || (st & 0xF0) == 0x90) {
      release(d1);
    }
  }

  int changed = 0;
  int oct = saved.octave + button_pressed(BTN_OCT_UP) - button_pressed(BTN_OCT_DOWN);
  if (oct != saved.octave && oct >= -2 && oct <= 2) {
    saved.octave = (int8_t)oct;
    changed = 1;
  }
  led_button(BTN_OCT_DOWN, saved.octave < 0);
  led_button(BTN_OCT_UP, saved.octave > 0);
  for (int k = 0; k < 4; k++) {
    int v = saved.knob[k] + accel(ENC_KNOB1 + k, encoder(ENC_KNOB1 + k));
    v = v < 0 ? 0 : v > 127 ? 127
                            : v;
    if (v != saved.knob[k]) {
      saved.knob[k] = (uint8_t)v;
      changed = 1;
      update_voices();
      if (!help) {
        draw_knob(k);
        if (k == K_POS) {
          draw_caption();
          draw_string();
        }
      }
    }
  }
  if (changed) {
    dirty = 1;
    changed_at = millis();
  }

  if (button_pressed(BTN_HOME)) {
    help = !help;
    help ? draw_help() : draw_all();
  }
  led_button(BTN_HOME, help);
  if (help) {
    return;
  }

  /* the moving pictures: the string ~25 times a second, the harmonics ~8 (each row sent costs ~0.3 ms) */
  uint32_t now = millis();
  int on = viz >= 0 && voice[viz].active;
  if (plucked) {
    draw_info();
  }
  if ((on || was_on) && now - last_string >= 40) {
    last_string = now;
    draw_string();
  }
  if ((on || was_on || plucked) && now - last_spec >= 120) {
    last_spec = now;
    draw_spectrum();
    was_on = on;
  }

  int quiet = 1;
  for (int v = 0; v < VOICES; v++) {
    quiet &= !voice[v].active;
  }
  if (dirty && quiet && now - changed_at > 2000) { /* saving stalls the sound: wait for silence */
    settings_save(&saved, sizeof saved);
    dirty = 0;
  }
}
