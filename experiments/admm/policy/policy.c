#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "inputs.h"
#define LOOP(i, n) for (int i = 0; i < (n); i++)
typedef union {
  struct {
    float z[12][4], y[12][4];
  };
  float vec[96];
} State;
static State s, b, trial, cand, hist[4], res[4];
static float alpha, model[12][320], gain[12][80], D[12][4], ffram[12][4],
    weights[12][4], initial[16];
static float dot(const float *x, const float *y, int n) {
  float v = 0;
  LOOP(i, n) v += x[i] * y[i];
  return v;
}
static inline float bound(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }
static void sweep(const State *a, State *o) {
  float p[16] = {0}, tmp[16], h[4], x[16];
  for (int k = 11; k >= 0; k--) {
    const float *mat = model[k], *g = gain[k];
    LOOP(i, 4) {
      h[i] = weights[k][i] * (a->y[k][i] + ffram[k][i] - a->z[k][i]);
      LOOP(j, 16) h[i] += mat[256 + 4 * j + i] * p[j];
    }
    LOOP(i, 4) D[k][i] = dot(g + 64 + 4 * i, h, 4);
    LOOP(i, 16) {
      float v = 0;
      LOOP(j, 16) v += mat[16 * j + i] * p[j];
      LOOP(j, 4) v -= g[16 * j + i] * h[j];
      tmp[i] = v;
    }
    memcpy(p, tmp, sizeof p);
  }
  memcpy(x, initial, sizeof x);
  LOOP(k, 12) {
    float du[4];
    const float *mat = model[k], *g = gain[k];
    LOOP(i, 4) {
      du[i] = -D[k][i];
      LOOP(j, 16) du[i] -= g[16 * i + j] * x[j];
      float u = ffram[k][i] + du[i];
      float r = alpha == 1.f ? u : alpha * u + (1 - alpha) * a->z[k][i];
      o->z[k][i] = bound(r + a->y[k][i]);
      o->y[k][i] = a->y[k][i] + (r - o->z[k][i]);
    }
    LOOP(i, 16) {
      tmp[i] = dot(mat + 16 * i, x, 16);
      LOOP(j, 4) tmp[i] += mat[256 + 4 * i + j] * du[j];
    }
    memcpy(x, tmp, sizeof x);
  }
}
static int trials;
static int accelerate(int it) {
  int h = it % 4, n = it < 3 ? it : 3;
  hist[h] = b;
  LOOP(i, 96) res[h].vec[i] = b.vec[i] - s.vec[i];
  if (it % 3 != 2)
    return 0;
  float G[3][3] = {{0}}, c[3] = {0}, norm = 0;
  LOOP(i, 96) {
    float d[3], f = res[h].vec[i];
    norm += f * f;
    LOOP(j, n) {
      int a = (it - n + j) % 4;
      d[j] = res[(a + 1) % 4].vec[i] - res[a].vec[i];
      c[j] += d[j] * f;
      LOOP(k, j + 1) G[j][k] += d[j] * d[k];
    }
  }
  float ridge = 1e-10f * fmaxf(1, G[0][0] + G[1][1] + G[2][2]);
  LOOP(j, n) {
    G[j][j] += ridge;
    LOOP(k, j) G[k][j] = G[j][k];
  }
  LOOP(j, n) {
    if (!(G[j][j] > 0))
      return 0;
    for (int k = j + 1; k < n; k++) {
      float a = G[k][j] / G[j][j];
      c[k] -= a * c[j];
      for (int l = j + 1; l < n; l++)
        G[k][l] -= a * G[j][l];
    }
  }
  for (int j = n - 1; j >= 0; j--) {
    for (int k = j + 1; k < n; k++)
      c[j] -= G[j][k] * c[k];
    c[j] /= G[j][j];
  }
  if (!(dot(c, c, n) < 400))
    return 0;
  cand = b;
  LOOP(j, n) {
    int a = (it - n + j) % 4;
    LOOP(i, 96)
    cand.vec[i] -= c[j] * (hist[(a + 1) % 4].vec[i] - hist[a].vec[i]);
  }
  ++trials;
  sweep(&cand, &trial);
  float sum = 0;
  LOOP(i, 96) {
    float d = trial.vec[i] - cand.vec[i];
    sum += d * d;
  }
  if (sum < .81f * norm) {
    b = trial;
    return 1;
  }
  return 0;
}
// Desktop replay only. Bits 0..3 denote low limits and 4..7 high limits.
static unsigned active(const float *u) {
  unsigned bits = 0;
  LOOP(i, 4) {
    if (u[i] <= 1e-6f)
      bits |= 1u << i;
    if (u[i] >= 1.f - 1e-6f)
      bits |= 1u << (4 + i);
  }
  return bits;
}
enum policy { SHIFT, RELAX, ALWAYS, ON_CHANGE };
static void replay(enum policy mode) {
  unsigned previous = 0;
  alpha = mode == SHIFT ? 1.f : 1.8f;
  LOOP(p, NCASE) {
    if (starts[p]) {
      memcpy(s.vec, seed[starts[p] - 1], sizeof s);
      previous = 0; // Each new clip starts clear of all limits.
    }
    memcpy(initial, init[p], sizeof initial);
    memcpy(ffram, ff[p], sizeof ffram);
    LOOP(k, 12) {
      memcpy(model[k], ab[ix[p][k]], sizeof model[k]);
      memcpy(gain[k], kg[ki[p][k]], sizeof gain[k]);
      LOOP(i, 4) {
        weights[k][i] = 2.f;
        s.z[k][i] = (k < 11) ? s.z[k + 1][i] : bound(ffram[k][i]);
        s.y[k][i] = (k < 11) ? s.y[k + 1][i] : 0;
      }
    }
    trials = 0;
    int accepted = 0;
    unsigned estimate = 0;
    bool enable = false;
    LOOP(it, 5) {
      sweep(&s, &b);
      if (it == 0) {
        estimate = active(b.z[0]);
        enable = mode == ALWAYS || (mode == ON_CHANGE && estimate != previous);
      }
      if (enable)
        accepted += accelerate(it);
      s = b;
    }
    printf("%d,%d,%u,%u,%d,%d", mode, p, previous, estimate, trials, accepted);
    LOOP(j, 4) printf(",%.9g", s.z[0][j]);
    puts("");
    previous = active(s.z[0]);
  }
}
int main(void) {
  puts("mode,index,previous,estimate,trials,accepted,u1,u2,u3,u4");
  for (int m = SHIFT; m <= ON_CHANGE; m++)
    replay((enum policy)m);
}
