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
typedef union {
  struct {
    float v[10][12], z[9][4], g[10][12], y[9][4];
  };
  float vec[312];
} State;
static State s, b, trial, cand, hist[4], res[4];
static float X[10][12], U[9][4], D[9][4], L[10][12], savedX[10][12],
    savedU[9][4];
static int p, m;
static float alpha, tol;
static float clip(float a, float h) { return a > h ? h : (a < -h ? -h : a); }
static float dot(const float *a, const float *w, int n) {
  float f = 0;
  LOOP(i, n) f += a[i] * w[i];
  return f;
}
static void step(float *next, const float *x, const float *u) {
  LOOP(i, 12) next[i] = dot(A[i], x, 12) + dot(B[i], u, 4);
}
static void warm(int flags) {
  if (resetCase[p]) {
    memset(&s, 0, sizeof s);
    return;
  }
  if (!(flags & 1))
    return;
  memmove(s.z, s.z + 1, 8 * sizeof s.z[0]);
  memmove(s.g, s.g + 1, 9 * sizeof s.g[0]);
  memmove(s.y, s.y + 1, 8 * sizeof s.y[0]);
  memset(s.g[9], 0, sizeof s.g[9]);
  memset(s.y[8], 0, sizeof s.y[8]);
  memcpy(s.v[0], x0[p], sizeof s.v[0]);
  LOOP(k, 9) {
    if (k == 8) {
      float err[12];
      LOOP(i, 12) err[i] = terminal[p][i] - s.v[k][i];
      LOOP(i, 4) s.z[k][i] = clip(dot(Kt[i], err, 12), ub[i]);
    }
    step(s.v[k + 1], s.v[k], s.z[k]);
  }
  LOOP(k, 10) LOOP(i, 12) s.v[k][i] = clip(s.v[k][i], xb[i]);
}
static void sweep(const State *a, State *o) {
  LOOP(k, 10)
  LOOP(i, 12) L[k][i] = qref[p][k][i] + dx[m][i] * (a->g[k][i] - a->v[k][i]);
  for (int k = 8; k >= 0; k--) {
    float r[4], w[4];
    LOOP(i, 4) {
      w[i] = r[i] = du[m][i] * (a->y[k][i] - a->z[k][i]);
      LOOP(j, 12) w[i] += B[j][i] * L[k + 1][j];
    }
    LOOP(i, 4) D[k][i] = dot(Hinv[m][k][i], w, 4);
    LOOP(i, 12) {
      L[k][i] += dot(F[m][k][i], L[k + 1], 12);
      LOOP(j, 4) L[k][i] -= K[m][k][j][i] * r[j];
    }
  }
  memcpy(X[0], x0[p], sizeof X[0]);
  LOOP(k, 9) {
    LOOP(i, 4) U[k][i] = -dot(K[m][k][i], X[k], 12) - D[k][i];
    step(X[k + 1], X[k], U[k]);
  }
  LOOP(k, 10) LOOP(i, 12) {
    float f = a->g[k][i] + alpha * X[k][i] + (1 - alpha) * a->v[k][i];
    o->v[k][i] = clip(f, xb[i]);
    o->g[k][i] = f - o->v[k][i];
  }
  LOOP(k, 9) LOOP(i, 4) {
    float f = a->y[k][i] + alpha * U[k][i] + (1 - alpha) * a->z[k][i];
    o->z[k][i] = clip(f, ub[i]);
    o->y[k][i] = f - o->z[k][i];
  }
}
static int accelerate(int it) {
  int h = it % 4, n = it < 3 ? it : 3;
  hist[h] = b;
  LOOP(i, 312) res[h].vec[i] = b.vec[i] - s.vec[i];
  if (it % 3 != 2)
    return 0;
  float G[3][3] = {{0}}, c[3] = {0}, norm = 0;
  LOOP(i, 312) {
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
    LOOP(i, 312)
    cand.vec[i] -= c[j] * (hist[(a + 1) % 4].vec[i] - hist[a].vec[i]);
  }
  memcpy(savedX, X, sizeof X);
  memcpy(savedU, U, sizeof U);
  sweep(&cand, &trial);
  float sum = 0;
  LOOP(i, 312) {
    float d = trial.vec[i] - cand.vec[i];
    sum += d * d;
  }
  if (sum < .81f * norm) {
    b = trial;
    return 1;
  }
  memcpy(X, savedX, sizeof X);
  memcpy(U, savedU, sizeof U);
  return 0;
}
static int converged(void) {
  float r = 0, t = 0;
  LOOP(k, 10) LOOP(i, 12) r = fmaxf(r, fabsf(X[k][i] - s.v[k][i]));
  LOOP(k, 9) LOOP(i, 4) r = fmaxf(r, fabsf(U[k][i] - s.z[k][i]));
  for (int k = 9; k >= 0; k--) {
    if (k < 9) {
      LOOP(i, 4) {
        float a = dot(R[i], U[k], 4) + du[m][i] * s.y[k][i];
        LOOP(j, 12) a += B[j][i] * L[k + 1][j];
        t = fmaxf(t, fabsf(a));
      }
    }
    LOOP(i, 12) {
      float a = qref[p][k][i] + dot(k == 9 ? P[i] : Q[i], X[k], 12) +
                dx[m][i] * s.g[k][i];
      if (k < 9) {
        LOOP(j, 12) a += A[j][i] * L[k + 1][j];
      }
      L[k][i] = a;
    }
  }
  return r <= 1e-4f && t <= tol;
}
static const int configs[] = {0, 1, 2, 4, 8, 3, 7, 15, 5};
static const int budgets[] = {2, 3, 5, 10, 20, 0, 0};
static float times[150], errors[150], meanUs, medianUs, p99, maxUs, meanErr,
    maxErr, p95, meanIt;
static uint16_t passed, accepted;
static volatile uint8_t done, run;
static void sort(float *v) {
  for (int i = 1; i < 150; i++) {
    float a = v[i];
    int j = i;
    while (j > 0 && v[j - 1] > a) {
      v[j] = v[j - 1];
      j--;
    }
    v[j] = a;
  }
}
static void group(int id) {
  int flags = configs[(id - 1) % 9], budget = budgets[(id - 1) / 9];
  tol = id > 54 ? 1e-3f : 1e-1f;
  m = (flags & 4) != 0;
  alpha = flags & 2 ? 1.8f : 1;
  passed = accepted = 0;
  meanIt = meanUs = meanErr = 0;
  for (p = 0; p < 150; p++) {
    unsigned start = now();
    warm(flags);
    int count = 0, pass = 0;
    while (count < (budget ? budget : (id > 54 ? 500 : 1500))) {
      sweep(&s, &b);
      if (flags & 8)
        accepted += accelerate(count);
      s = b;
      count++;
      if (!budget && (pass = converged()))
        break;
    }
    times[p] = (now() - start) * (85.0f / 84.0f);
    if (budget)
      pass = converged();
    float e = 0;
    LOOP(i, 4) {
      float a = s.z[0][i] - opt[p][i];
      e += a * a;
    }
    errors[p] = sqrtf(e);
    if (!isfinite(e)) {
      errors[p] = 1e6f;
      pass = 0;
    }
    passed += pass;
    meanIt += count;
    meanUs += times[p];
    meanErr += errors[p];
#ifndef HOST
    if (!budget || p % 10 == 9)
      vTaskDelay(1);
#endif
  }
  sort(times);
  sort(errors);
  meanUs /= 150;
  meanIt /= 150;
  meanErr /= 150;
  medianUs = (times[74] + times[75]) / 2;
  p99 = times[148];
  maxUs = times[149];
  p95 = errors[142];
  maxErr = errors[149];
}
#ifdef HOST
int main(void) {
  for (int id = 1; id <= 63; id++) {
    group(id);
    printf("%d,%d,%d,%.8g,%.8g,%.8g,%.8g\n", id, passed, accepted, meanIt,
           meanErr, p95, maxErr);
  }
}
#else
void appMain(void) {
  for (;;) {
    uint8_t id = run;
    if (id && id <= 63 && id != done) {
      done = 0;
      group(id);
      done = id;
    }
    vTaskDelay(M2T(10));
  }
}
PARAM_GROUP_START(accel)
PARAM_ADD(PARAM_UINT8, run, &run)
PARAM_GROUP_STOP(accel)
LOG_GROUP_START(accel)
LOG_ADD(LOG_UINT8, done, &done)
LOG_ADD(LOG_UINT16, passed, &passed)
LOG_ADD(LOG_UINT16, accepted, &accepted)
LOG_ADD(LOG_FLOAT, meanUs, &meanUs)
LOG_ADD(LOG_FLOAT, medianUs, &medianUs)
LOG_ADD(LOG_FLOAT, p99, &p99)
LOG_ADD(LOG_FLOAT, maxUs, &maxUs)
LOG_ADD(LOG_FLOAT, meanIt, &meanIt)
LOG_ADD(LOG_FLOAT, meanErr, &meanErr)
LOG_ADD(LOG_FLOAT, p95, &p95)
LOG_ADD(LOG_FLOAT, maxErr, &maxErr)
LOG_GROUP_STOP(accel)
#endif
