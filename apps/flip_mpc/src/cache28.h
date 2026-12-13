#pragma once
#include "cache_data.h"
#include "extra28.h"
#include "trajectory28.h"
_Static_assert(FLIP_H == 12 && FLIP_NX == 16 && FLIP_NU == 4,
               "review R28 cache shape");
// Mode 0/1: previous fixed/adaptive. 2/3: extended hover without/with trim.
// Mode 4/5: time-varying adaptive/fixed. 6: time-varying adaptive without trim.
enum { GROUP = 4, SLOTS = 4, STEPS = 800, FACTORS = 400 };
_Static_assert(sizeof(kv28) / sizeof(kv28[0]) >= STEPS + FLIP_H - 1,
               "short trajectory");
_Static_assert(GROUP *(SLOTS - 1) >= FLIP_H - 1, "short cache");
static float tiles[SLOTS][320], gains[FLIP_H][80];
static int tileTag[SLOTS], gainTag[FLIP_H];
static int origin28;
static float shift28[16], bias[3], corr[FACTORS], feed28[FLIP_H][4];
float hover26(void) { return HOVER26; }
float delta26(int i) { return shift28[i]; }
float trim28(int i) { return bias[i]; }
static void invalidate28(void) {
  memset(tileTag, 0, sizeof tileTag);
  memset(gainTag, 0, sizeof gainTag);
}
static void resetModel(void) {
  memset(shift28, 0, sizeof shift28);
  memset(corr, 0, sizeof corr);
  memset(bias, 0, sizeof bias);
  memset(feed28, 0, sizeof feed28);
  invalidate28();
}
void update28(const Id26 *id, const float alpha[3], const float trim[4],
              int mode) {
  memset(shift28, 0, sizeof shift28);
  memset(bias, 0, sizeof bias);
  for (int j = 0; j < 3; j++) {
    const float *q = id->theta[j], *p = prior26[j];
    shift28[j] = alpha[j] * clamp26(q[0] / p[0] - 1.f, -.05f, .05f);
    if (mode >= 2) {
      if (j < 2)
        shift28[11 + j] = alpha[j] * clamp26(q[1] / p[1] - 1.f, -.25f, .25f);
      // d=1 is an additive +2/s, including axes whose nominal drag is zero.
      shift28[13 + j] = alpha[j] * clamp26((q[2] - p[2]) / 6.f, -1.f, 1.f);
      if (mode == 3 || mode == 4)
        bias[j] = alpha[j] *
                  clamp26(q[3] + 10.f * q[0] * mix26(trim, j, 1), -4.f, 4.f);
    }
  }
  for (int j = 0; j < 4; j++) {
    shift28[3 + j] = clamp26(id->motor[j].gain - 1.f, -.05f, .05f);
    shift28[7 + j] = clamp26(id->motor[j].lag / .05f - 1.f, -.05f, .05f);
  }
  // First-order shift about hover, shared across nominal trajectory slices.
  memset(corr, 0, sizeof corr);
  for (int j = 0; j < (mode == 1 ? 11 : 16); j++) {
    const float *df = j < 11 ? bank26[j + 1] : extra28[j - 11];
    for (int i = 0; i < FACTORS; i++)
      corr[i] += shift28[j] * df[i];
  }
  invalidate28();
}
#define STAGE_POINTERS(k, s)                                                   \
  const int s = origin28 < 0 ? 0 : origin28 + (k);                             \
  const float *ab = tiles[(s / GROUP) % SLOTS], *kv = gains[s % FLIP_H];       \
  const float (*a_matrix)[16] = (const float (*)[16])ab;                       \
  const float (*b_matrix)[4] = (const float (*)[4])(ab + 256);                 \
  const float (*k_matrix)[16] = (const float (*)[16])kv;                       \
  const float (*v_matrix)[4] = (const float (*)[4])(kv + 64)
static void applyA(const float a[16][16], const float x[16], float b[16]) {
  for (int i = 0; i < 16; i++) {
    float z = 0;
    for (int j = 0; j < 16; j++)
      z += a[i][j] * x[j];
    b[i] = z;
  }
}
static void applyAT(const float a[16][16], const float x[16], float b[16]) {
  for (int i = 0; i < 16; i++) {
    float z = 0;
    for (int j = 0; j < 16; j++)
      z += a[j][i] * x[j];
    b[i] = z;
  }
}
// Response to a constant angular acceleration alone. Superposition is valid
// for the linear primal ADMM step. The subsequent projection uses the sum.
static void affine28(void) {
  float p[16] = {0}, x[16] = {0};
  for (int k = FLIP_H - 1; k >= 0; k--) {
    STAGE_POINTERS(k, s);
    const float (*pc)[3] =
        origin28 < 0 ? pcHover : (const float (*)[3])pc28[s / GROUP];
    float g[16], h[4] = {0};
    for (int i = 0; i < 16; i++) {
      g[i] = p[i];
      for (int j = 0; j < 3; j++)
        g[i] += pc[i][j] * bias[j];
      for (int j = 0; j < 4; j++)
        h[j] += b_matrix[i][j] * g[i];
    }
    applyAT(a_matrix, g, p);
    for (int i = 0; i < 16; i++)
      for (int j = 0; j < 4; j++)
        p[i] -= k_matrix[j][i] * h[j];
    for (int i = 0; i < 4; i++) {
      feed28[k][i] = 0;
      for (int j = 0; j < 4; j++)
        feed28[k][i] -= v_matrix[i][j] * h[j];
    }
  }
  for (int k = 0; k < FLIP_H; k++) {
    STAGE_POINTERS(k, s);
    (void)v_matrix;
    const float (*c)[3] =
        origin28 < 0 ? cHover : (const float (*)[3])acc28[s / GROUP];
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 16; j++)
        feed28[k][i] -= k_matrix[i][j] * x[j];
    float ax[16];
    applyA(a_matrix, x, ax);
    for (int i = 0; i < 16; i++) {
      x[i] = ax[i];
      for (int j = 0; j < 4; j++)
        x[i] += b_matrix[i][j] * feed28[k][j];
      for (int j = 0; j < 3; j++)
        x[i] += c[i][j] * bias[j];
    }
  }
}
int prepare28(int phase, int mode) {
  if (phase < 0 || phase >= STEPS || mode < 0 || mode > 6)
    return -1;
  const int tv = mode >= 4;
  origin28 = tv ? phase : -1;
  for (int k = 0; k < (tv ? FLIP_H : 1); k++) {
    int s = tv ? phase + k : 0, b = s / GROUP, i = b % SLOTS, j = s % FLIP_H;
    int tag = tv ? b + 1 : -1;
    if (tileTag[i] != tag) {
      const float *base = tv ? ab28[b] : bank26[0];
      for (int l = 0; l < 320; l++)
        tiles[i][l] = base[l] + corr[l];
      tileTag[i] = tag;
    }
    tag = tv ? s + 1 : -1;
    if (gainTag[j] != tag) {
      const float *base = tv ? kv28[s] : bank26[0] + 320;
      for (int l = 0; l < 80; l++)
        gains[j][l] = base[l] + corr[l + 320];
      gainTag[j] = tag;
    }
  }
  if (mode == 3 || mode == 4)
    affine28();
  else
    memset(feed28, 0, sizeof feed28);
  return 0;
}
