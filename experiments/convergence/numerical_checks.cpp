// Independent condensed solve verifies the Riccati primal subproblem.
#define main benchmark_entry
#include "benchmark.cpp"
#undef main
#include <stdexcept>
int main() {
  double worst = 0;
  for (int trial = 0; trial < 12; trial++) {
    Model m;
    m.nx = 3;
    m.nu = 2;
    m.N = 6;
    m.A = .7 * M::Identity(3, 3) + .05 * M::Random(3, 3);
    m.B = .2 * M::Random(3, 2);
    m.Q = V::LinSpaced(3, 1, 3).asDiagonal();
    m.R = V::LinSpaced(2, 1, 2).asDiagonal();
    m.P = 4 * m.Q;
    m.xb = V::Constant(3, 10);
    m.ub = V::Constant(2, 10);
    Config c;
    c.rho = .1 * std::pow(2., trial);
    c.metric = trial % 2;
    Solver solver(m, c);
    solver.s.v.setRandom();
    solver.s.z.setRandom();
    solver.s.g.setRandom();
    solver.s.y.setRandom();
    Problem p;
    p.x0 = V::Random(3);
    p.ref = M::Random(3, 6);
    const int nxall = m.nx * m.N, nuall = m.nu * (m.N - 1);
    M L = M::Zero(nxall, nuall);
    V offset = V::Zero(nxall);
    offset.head(3) = p.x0;
    for (int k = 0; k < m.N - 1; k++) {
      offset.segment(3 * (k + 1), 3) = m.A * offset.segment(3 * k, 3);
      L.block(3 * (k + 1), 0, 3, nuall) = m.A * L.block(3 * k, 0, 3, nuall);
      L.block(3 * (k + 1), 2 * k, 3, 2) += m.B;
    }
    M Q = M::Zero(nxall, nxall), R = M::Zero(nuall, nuall);
    V q(nxall), r(nuall);
    for (int k = 0; k < m.N; k++) {
      M Qk = k == m.N - 1 ? m.P : m.Q;
      Q.block(3 * k, 3 * k, 3, 3) = Qk;
      Q.block(3 * k, 3 * k, 3, 3).diagonal() += c.rho * solver.dx;
      q.segment(3 * k, 3) =
          -Qk * p.ref.col(k) + c.rho * solver.dx.asDiagonal() *
                                   (solver.s.g.col(k) - solver.s.v.col(k));
    }
    for (int k = 0; k < m.N - 1; k++) {
      R.block(2 * k, 2 * k, 2, 2) = m.R;
      R.block(2 * k, 2 * k, 2, 2).diagonal() += c.rho * solver.du;
      r.segment(2 * k, 2) = c.rho * solver.du.asDiagonal() *
                            (solver.s.y.col(k) - solver.s.z.col(k));
    }
    M H = R + L.transpose() * Q * L;
    V controls = -H.ldlt().solve(L.transpose() * (Q * offset + q) + r);
    solver.map(solver.s, p);
    worst = std::max(
        worst,
        inf(Eigen::Map<const V>(solver.u.data(), solver.u.size()) - controls));
    worst = std::max(worst,
                     inf(Eigen::Map<const V>(solver.x.data(), solver.x.size()) -
                         (offset + L * controls)));
    if (worst > 1e-10)
      throw std::runtime_error("Riccati disagrees with condensed solve");
    M lambda = c.rho * solver.dx.asDiagonal() * solver.s.g;
    double newrho = 3 * c.rho;
    solver.s.g *= c.rho / newrho;
    if (inf(lambda - newrho * solver.dx.asDiagonal() * solver.s.g) > 1e-12)
      throw std::runtime_error("dual rescaling changed multiplier");
  }
  std::cout << "PASS: 12 condensed/Riccati comparisons and dual-rescaling "
               "checks; max absolute error "
            << worst << '\n';
}
