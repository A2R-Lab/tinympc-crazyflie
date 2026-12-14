#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "data.h"
#ifdef HOST
#include <stdio.h>
#define now() 0u
#else
#include "FreeRTOS.h"
#include "task.h"
#include "app.h"
#include "log.h"
#include "param.h"
#include "usec_time.h"
#define now() ((uint32_t)usecTimestamp())
bool tiltPidShadow;
#endif
#define LOOP(i, n) for (int i = 0; i < (n); i++)
/* Compare the same single-precision, 12-stage motor-consensus step as R31.
   Flags 1=shift 2=relax 4=metric 8=Anderson. 16..23 use the actual flight
   Taylor factors. 24 is a fresh feedforward start every tick. */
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
typedef struct {
  uint16_t id;
  uint8_t p, accepted;
  uint32_t raw;
  float u[4], planError;
} Result;
static Result results[NCASE];
static void group(uint16_t id) {
  const int cfg = id & 63, budget = (id >> 6) & 63;
  const int flight = cfg >= 16 && cfg < 24;
  const int flags = flight      ? ((cfg & 3) | ((cfg & 4) << 1))
                    : cfg == 24 ? 0
                                : cfg;
  const int metric = (flags & 4) != 0;
  alpha = (flags & 2) ? 1.8f : 1.f;
  for (int p = 0; p < NCASE; p++) {
    Result *rr = &results[p];
    // Supply the previous flight iterate to every method when starting a clip.
    if (starts[p]) {
      memcpy(s.vec, seed[starts[p] - 1], sizeof s);
      if (metric) {
        LOOP(k, 12) LOOP(i, 4) s.y[k][i] *= 2.f / wt[p][4 * k + i];
      }
    }
    memcpy(initial, init[p], sizeof initial);
    memcpy(ffram, ff[p], sizeof ffram);
    LOOP(k, 12) {
      memcpy(model[k], ab[ix[p][k]], sizeof model[k]);
      memcpy(gain[k], flight ? kg[ki[p][k]] : kv[p][metric][k], sizeof gain[k]);
    }
    // Maintain the unscaled multiplier across shifted diagonal penalties.
    unsigned start = now();
    LOOP(k, 12) LOOP(i, 4) {
      float w = metric ? wt[p][k * 4 + i] : 2.f;
      int j = k + ((flags & 1) != 0);
      if (cfg == 24 || j >= 12) {
        s.z[k][i] = bound(ffram[k][i]);
        s.y[k][i] = 0;
      } else {
        s.z[k][i] = s.z[j][i];
        float old = (starts[p] && metric) ? wt[p][j * 4 + i] : weights[j][i];
        s.y[k][i] = metric ? s.y[j][i] * (old / w) : s.y[j][i];
      }
      weights[k][i] = w;
    }
    int accepted = 0;
    LOOP(it, budget) {
      sweep(&s, &b);
      if (flags & 8)
        accepted += accelerate(it);
      s = b;
    }
    unsigned elapsed = now() - start;
    rr->id = id;
    rr->p = p;
    rr->accepted = accepted;
    rr->raw = elapsed;
    memcpy(rr->u, s.z[0], sizeof rr->u);
    float err = 0;
    LOOP(k, 12) LOOP(j, 4) {
      float dif = s.z[k][j] - opt[p][4 * k + j];
      err += dif * dif;
    }
    rr->planError = sqrtf(err);
#ifndef HOST
    vTaskDelay(1);
#endif
  }
}
#ifdef HOST
int main(void) {
  for (int budget = 1; budget <= 18; budget++) {
    LOOP(c, 25) {
      group((budget << 6) | c);
      LOOP(i, NCASE) {
        Result *r = results + i;
        printf("%u,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g\n", r->id, i, r->accepted,
               r->u[0], r->u[1], r->u[2], r->u[3], r->planError);
      }
    }
  }
}
#else
#include "app_channel.h"
_Static_assert(sizeof(Result) == 28, "wire format");
void appMain(void) {
  uint16_t last = 0;
  for (;;) {
    uint16_t req[2];
    if (appchannelReceivePacket(req, sizeof req, 100) != sizeof req)
      continue;
    const uint16_t id = req[0], cfg = id & 63, it = (id >> 6) & 63;
    if (!it || it > 18 || cfg >= 25 || req[1] >= NCASE)
      continue;
    if (last != id) {
      group(id);
      last = id;
    }
    for (int j = req[1]; j < NCASE; j++)
      appchannelSendDataPacketBlock(&results[j], sizeof(Result));
  }
}
#endif
