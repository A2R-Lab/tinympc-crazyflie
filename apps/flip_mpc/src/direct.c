// Desktop-only TV-TinyMPC. The simulator supplies time-aligned measurements.
// The four projected motor commands go directly to the plant after one tick.
#include "flip_core.h"

#include "cache28.h"
#include "policy28.h"
enum { FEEDBACK = 1, MOTOR = 2, BODY = 4 };
static struct {
  Id26 id;
  Trust27 trust;
  int mode, step;
  float bias0[3], center, gain0[4], gain[4], beta[4], theta[3][4], yaw;
  float z[FLIP_H][4], y[FLIP_H][4], u[FLIP_H][4], d[FLIP_H][4];
  float ff[FLIP_H + 1][4], rotor[FLIP_H + 2][4];
  float primal, dual;
} d;

static void configure(void) {
  for (int i = 0; i < 4; i++) {
    d.gain[i] = d.gain0[i];
    float lag = .05f;
    if (d.mode & MOTOR) {
      d.gain[i] = clamp26(d.id.motor[i].gain, .95f, 1.05f);
      lag = clamp26(d.id.motor[i].lag, .035f, .065f);
    }
    d.beta[i] = -expm1f(-.01f / lag);
  }
  for (int j = 0; j < 3; j++) {
    const float *t = prior26[j], *q = d.id.theta[j];
    const float a = (d.mode & BODY) ? d.trust.alpha[j] : 0.f;
    d.theta[j][0] = 10.f * t[0] * (1 + a * clamp26(q[0] / t[0] - 1, -.5f, .5f));
    d.theta[j][1] = t[1] + a * clamp26(q[1] - t[1], -16, 16);
    d.theta[j][2] = (t[2] + a * clamp26(q[2] - t[2], -9, 6)) / 3;
    d.theta[j][3] = d.bias0[j] + a * clamp26(q[3] - d.bias0[j], -6, 6);
  }
}
// Planner rows: desired thrust / hover thrust, body angular acceleration
// with inertial coupling removed, lateral airspeed terms, body rates.
static float torque(const float *p, int j) {
  return p[1 + j] - d.theta[j][1] * p[4 + j] - d.theta[j][2] * p[7 + j] -
         d.theta[j][3];
}
static int plan(const float path[][10]) {
  float yaw = 0, spin = 0, last = 0;
  for (int k = 0; k < FLIP_H + 2; k++) {
    const float *p = path[k];
    float x = torque(p, 0) / d.theta[0][0], y = torque(p, 1) / d.theta[1][0],
          t = torque(p, 2);
    float base[4], *r = d.rotor[k];
    for (int j = 0; j < 4; j++)
      base[j] = d.center * d.center * p[0] +
                .25f * (signs26[0][j] * x + signs26[1][j] * y);
    // Yaw includes rotor momentum. Solve the scalar trapezoidal balance for
    // signed squared speed. The other three allocation channels are fixed.
    float z = k ? yaw : (d.step ? d.yaw : t / d.theta[2][0]);
    for (int it = 0;; it++) {
      float slope = 0;
      for (int j = 0; j < 4; j++) {
        float v = base[j] + .25f * signs26[2][j] * z;
        if (!(v > 0.f))
          return -2;
        r[j] = sqrtf(v);
        slope += .125f / r[j];
      }
      if (!k || it == 3)
        break;
      float f = 300 * (mix26(r, 2, 0) - spin) +
                .5f * (d.theta[2][0] * (z + yaw) - t - last);
      z -= f / (300 * slope + .5f * d.theta[2][0]);
    }
    if (k == 1)
      d.yaw = z;
    spin = mix26(r, 2, 0);
    yaw = z;
    last = t;
    if (k)
      for (int j = 0; j < 4; j++) {
        float prev = d.rotor[k - 1][j];
        d.ff[k - 1][j] = (prev + (r[j] - prev) / d.beta[j]) / d.gain[j];
      }
  }
  return 0;
}
static void propagate(int k, const float *x, const float *du, float *next) {
  STAGE_POINTERS(k, s);
  (void)k_matrix;
  (void)v_matrix;
  applyA(a_matrix, x, next);
  for (int i = 0; i < 16; i++)
    for (int j = 0; j < 4; j++)
      next[i] += b_matrix[i][j] * du[j];
}
// TinyMPC's input-consensus ADMM in absolute command coordinates.
// The primal variables are deviations around a moving rotor/command plan.
static int solve(const float *initial, const float ff[][4], int budget) {
  for (int k = 0; k < FLIP_H; k++) {
    for (int j = 0; j < 4; j++) {
      if (d.step && k < FLIP_H - 1) {
        d.z[k][j] = d.z[k + 1][j];
        d.y[k][j] = d.y[k + 1][j];
      } else {
        d.z[k][j] = clamp26(ff[k][j], 0, 1);
        d.y[k][j] = 0;
      }
    }
  }
  for (int it = 0; it < budget; it++) {
    float p[16] = {0};
    for (int k = FLIP_H - 1; k >= 0; k--) {
      STAGE_POINTERS(k, s);
      float h[4], ax[16];
      for (int j = 0; j < 4; j++) {
        h[j] = FLIP_RHO * (d.y[k][j] + ff[k][j] - d.z[k][j]);
        for (int l = 0; l < 16; l++)
          h[j] += b_matrix[l][j] * p[l];
      }
      for (int i = 0; i < 4; i++) {
        float v = 0;
        for (int j = 0; j < 4; j++)
          v += v_matrix[i][j] * h[j];
        d.d[k][i] = v;
      }
      applyAT(a_matrix, p, ax);
      for (int i = 0; i < 16; i++) {
        p[i] = ax[i];
        for (int j = 0; j < 4; j++)
          p[i] -= k_matrix[j][i] * h[j];
      }
    }
    float x[16];
    memcpy(x, initial, sizeof x);
    d.primal = d.dual = 0;
    for (int k = 0; k < FLIP_H; k++) {
      STAGE_POINTERS(k, s);
      (void)v_matrix;
      (void)a_matrix;
      (void)b_matrix;
      float du[4], next[16];
      for (int i = 0; i < 4; i++) {
        du[i] = -d.d[k][i];
        for (int j = 0; j < 16; j++)
          du[i] -= k_matrix[i][j] * x[j];
        float u = ff[k][i] + du[i], last = d.z[k][i];
        if (!isfinite(u))
          return -3;
        d.u[k][i] = u;
        d.z[k][i] = clamp26(u + d.y[k][i], 0, 1);
        d.y[k][i] += u - d.z[k][i];
        d.primal = fmaxf(d.primal, fabsf(u - d.z[k][i]));
        d.dual = fmaxf(d.dual, FLIP_RHO * fabsf(d.z[k][i] - last));
      }
      propagate(k, x, du, next);
      memcpy(x, next, sizeof x);
    }
  }
  return 0;
}
void init29(int mode, float hover, const float *initialGain,
            const float *rpmTrim, int calibrated) {
  memset(&d, 0, sizeof d);
  reset26(&d.id);
  resetModel();
  d.mode = mode;
  d.center = hover;
  memcpy(d.gain0, initialGain, sizeof d.gain0);
  for (int j = 0; j < 3; j++) {
    d.bias0[j] = calibrated ? -10.f * prior26[j][0] * mix26(rpmTrim, j, 1)
                            : prior26[j][3];
    d.id.theta[j][3] = d.bias0[j];
  }
  for (int j = 0; j < 4; j++)
    d.id.motor[j].gain = initialGain[j];
  if (calibrated)
    update28(&d.id, d.trust.alpha, rpmTrim, 2);
  configure();
}
// Shared linear tracking step. The caller owns validation, learning and timekeeping.
static int track29(int k, const float *queued, const float *r,
                   const float *error,const float planRows[][10],float *out) {
  int rc = plan(planRows);
  if (rc)
    return rc;
  // Advance once using the command currently being executed. The optimizer
  // controls the following twelve samples, starting at phase k+1.
  if (prepare28(k, 5))
    return -5;
  float e[16], du[4], next[16];
  memcpy(e, error, sizeof(float) * 12);
  for (int j = 0; j < 4; j++) {
    e[j + 12] = r[j] - d.rotor[0][j];
    du[j] = queued[j] - d.ff[0][j];
  }
  propagate(0, e, du, next);
  if (prepare28(k + 1, 5))
    return -5;
  rc = solve(next, d.ff + 1, FLIP_ITERATIONS);
  if (rc)
    return rc;
  memcpy(out, d.z[0], 4 * sizeof(float));
  memcpy(out + 4, d.ff[1], 4 * sizeof(float));
  out[8] = d.primal;
  out[9] = d.dual;
  memcpy(out + 10, d.trust.alpha, 3 * sizeof(float));
  memcpy(out + 13, d.gain, 4 * sizeof(float));
  memcpy(out + 17, d.beta, 4 * sizeof(float));
  memcpy(out + 21, d.theta, 12 * sizeof(float));
  memcpy(out + 33, shift28, sizeof shift28);
  d.step++;
  return 0;
}

int tick29(int k, const float *prev, const float *queued, const float *r,
           const float *gyro, const float *vel, const float *error,
           const float planRows[][10], float *out) {
  if (k != d.step || k < 0 || k >= 799)
    return -1;
  if (!step26(&d.id, k * 10000, prev, r, gyro, vel, k < 400))
    return -4;
  if (k < 400) {
    score27(&d.trust, &d.id, k * 10000, prev, r, gyro, vel);
    if ((k + 1) % 25 == 0) {
      if (d.mode & FEEDBACK)
        update28(&d.id, d.trust.alpha, r, 2);
      configure();
    }
  }
  return track29(k,queued,r,error,planRows,out);
}
