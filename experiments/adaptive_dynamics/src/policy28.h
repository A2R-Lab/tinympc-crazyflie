#pragma once
#include "flip_core.h"
typedef struct {
  float w0[3], w[3], r[4], v[2], theta[3][4], gain[4], tau[4];
  float top[3], bottom[3], alpha[3];
  uint32_t time;
  unsigned len, windows;
} Trust27;
typedef struct {
  Id26 id;
  Trust27 score;
  float trim[4], last[3];
  int adaptive;
} Policy27;
static inline void init27(Policy27 *p, int adaptive) {
  memset(p, 0, sizeof *p);
  reset26(&p->id);
  p->adaptive = adaptive;
  const float zero[4] = {0};
  flipCoreReset(zero);
}
// Score non-overlapping 5-interval command forecasts before learning from the
// end sample. Motor, airframe and velocity parameters are held fixed at the
// start of each window.
static inline void score27(Trust27 *s, const Id26 *id, uint32_t now,
                           const float *cmd, const float *r, const float *w,
                           const float *v) {
  uint32_t elapsed = now - s->time;
  s->time = now;
  if (s->len && elapsed >= 7000 && elapsed <= 13000) {
    float t = elapsed * .000001f, b[4], a[3];
    for (int i = 0; i < 4; i++) {
      float u = cmd[i] * s->gain[i];
      b[i] = u + (s->r[i] - u) * expf(-t / s->tau[i]);
    }
    for (int j = 0; j < 3; j++) {
      float *q = s->theta[j];
      float f = 5.f * (mix26(s->r, j, 1) + mix26(b, j, 1));
      float crossvel = (j == 0 ? s->v[1] : (j == 1 ? -s->v[0] : 0.f));
      a[j] = s->w[j] + t * (priorTerm26(s->w, j) + q[0] * f + q[1] * crossvel +
                            q[2] * s->w[j] / 3.f + q[3]);
    }
    a[2] += 3.f * (mix26(b, 2, 0) - mix26(s->r, 2, 0));
    memcpy(s->r, b, sizeof b);
    memcpy(s->w, a, sizeof a);
    if (++s->len <= 5)
      return;
    for (int j = 0; j < 3; j++) {
      float x = s->w[j] - s->w0[j];
      s->top[j] += x * (w[j] - s->w0[j]);
      s->bottom[j] += x * x;
      s->alpha[j] = clamp26(s->top[j] / (s->bottom[j] + 1e-10f), 0.f, 1.f);
    }
    s->windows++;
  }
  memcpy(s->w0, w, sizeof s->w0);
  memcpy(s->w, w, sizeof s->w);
  memcpy(s->r, r, sizeof s->r);
  memcpy(s->v, v, sizeof s->v);
  memcpy(s->theta, id->theta, sizeof s->theta);
  for (int i = 0; i < 4; i++) {
    s->tau[i] = id->motor[i].lag;
    s->gain[i] = id->motor[i].gain;
  }
  s->len = 1;
}
void update28(const Id26 *id, const float alpha[3], const float trim[4],
              int mode);
int prepare28(int phase, int mode);
// Active residual with zero collective. Slots are FLU roll, pitch and yaw motor
// differentials. L1 bound limits each pre-mixer motor perturbation. Preserve
// stock stabilization.
static inline int solve27(Policy27 *p, int k, float *e, const float *r,
                          float *res) {
  if (!k)
    memcpy(p->trim, r, sizeof p->trim);
  for (int j = 0; j < 4; j++)
    e[12 + j] = r[j] - p->trim[j];
  if (prepare28(k, p->adaptive))
    return -6;
  if (p->adaptive >= 4) {
    // Position and velocity arrive in the measured heading frame.
    float c = cosf(e[8]), s = sinf(e[8]);
    for (int i = 0; i < 6; i += 3) {
      float x = e[i], y = e[i + 1];
      e[i] = c * x - s * y;
      e[i + 1] = s * x + c * y;
    }
  }
  float u[4];
  flipCoreShift();
  int rc = flipCoreSolve(0, e, u);
  if (rc)
    return rc;
  float norm = 0, fade = clamp26(fminf(k, 799 - k) / 25.f, 0, 1);
  for (int j = 0; j < 3; j++) {
    float d = .025f * mix26(u, j, 0); // 10% of projected MPC command
    res[j] = p->last[j] + clamp26(.32f * (d - p->last[j]), -.0007f, .0007f);
    norm += fabsf(res[j]);
  }
  float scale = norm > .005f ? .005f / norm : 1.f;
  for (int j = 0; j < 3; j++) {
    p->last[j] = scale * res[j];
    res[j] = p->last[j] * fade;
    if (!isfinite(res[j]))
      return -5;
  }
  return 0;
}
