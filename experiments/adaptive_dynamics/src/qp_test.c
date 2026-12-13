// Desktop numerical test only. Reuse the production static workspace in this
// TU.
#include "direct.c"
int qp_test(int phase, const float *x, const float ff[][4], float *out) {
  float initial[4] = {1, 1, 1, 1};
  init29(0, .55f, initial, initial, 0);
  if (prepare28(phase, 5))
    return -1;
  int rc = solve(x, ff, FLIP_ITERATIONS);
  memcpy(out, d.z, sizeof d.z);
  return rc;
}
