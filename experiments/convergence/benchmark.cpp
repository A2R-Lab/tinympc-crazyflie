// Controlled research harness. Uses TinyMPC's Eigen and Riccati/ADMM split.
// Fixed finite-horizon objective; box constraints; double precision.
#include <Eigen.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
using M = Eigen::MatrixXd;
using V = Eigen::VectorXd;
using Clock = std::chrono::steady_clock;
double inf(const M &a) { return a.cwiseAbs().maxCoeff(); }
struct Model {
  int nx, nu, N;
  M A, B, Q, R, P;
  V xb, ub;
};
struct Problem {
  int id, split, scenario, step;
  V x0;
  M ref;
  double oracle;
};
struct Cache {
  std::vector<M> K, H, F;
};
struct Anchor {
  double rho;
  Cache c, d, dd;
};
struct State {
  M v, z, g, y;
};
struct Config {
  std::string name, mode = "fixed", warm = "reuse";
  double rho = 5, alpha = 1;
  int anchors = 1, order = 1, memory = 0;
  bool metric = false, safe = false;
};
struct Solver {
  Model m;
  Config cfg;
  V dx, du;
  double rho;
  Cache cache;
  std::vector<Anchor> anchors;
  State s;
  M x, u;
  Cache initial;
  int sweeps = 0, updates = 0, fallbacks = 0, accepted = 0;
  bool exact = false;
  std::vector<V> histF, histT;
  Solver(const Model &model, Config c) : m(model), cfg(c), rho(c.rho) {
    dx = V::Ones(m.nx);
    du = V::Ones(m.nu);
    if (c.metric) {
      dx = m.Q.diagonal() / 4.;
      du = m.R.diagonal() / 4.;
    }
    cache = makeCache(rho);
    initial = cache;
    if (cfg.mode == "taylor") {
      for (int j = 0; j < cfg.anchors; j++) {
        double r = cfg.anchors == 1
                       ? rho
                       : std::exp(std::log(.1) +
                                  j * std::log(10000.) / (cfg.anchors - 1));
        double h = r * 1e-3;
        Cache a = makeCache(r), b = makeCache(r + h), c0 = makeCache(r - h);
        Cache d = a, dd = a;
        for (int k = 0; k < m.N - 1; k++) {
          d.K[k] = (b.K[k] - c0.K[k]) / (2 * h);
          d.H[k] = (b.H[k] - c0.H[k]) / (2 * h);
          d.F[k] = (b.F[k] - c0.F[k]) / (2 * h);
          dd.K[k] = (b.K[k] - 2 * a.K[k] + c0.K[k]) / (h * h);
          dd.H[k] = (b.H[k] - 2 * a.H[k] + c0.H[k]) / (h * h);
          dd.F[k] = (b.F[k] - 2 * a.F[k] + c0.F[k]) / (h * h);
        }
        if (cfg.order == 1)
          dd = Cache{};
        anchors.push_back({r, a, d, dd});
      }
    }
    reset();
  }
  Cache makeCache(double r) const {
    Cache c;
    c.K.resize(m.N - 1);
    c.H.resize(m.N - 1);
    c.F.resize(m.N - 1);
    M P = m.P;
    P.diagonal() += r * dx;
    M Q = m.Q, R = m.R;
    Q.diagonal() += r * dx;
    R.diagonal() += r * du;
    for (int k = m.N - 2; k >= 0; k--) {
      M H = R + m.B.transpose() * P * m.B;
      c.H[k] = H.ldlt().solve(M::Identity(m.nu, m.nu));
      c.K[k] = c.H[k] * m.B.transpose() * P * m.A;
      c.F[k] = (m.A - m.B * c.K[k]).transpose();
      P = Q + m.A.transpose() * P * (m.A - m.B * c.K[k]);
      P = ((P + P.transpose()) * .5).eval();
    }
    return c;
  }
  void setCache() {
    if (cfg.mode != "taylor" || exact) {
      cache = makeCache(rho);
      return;
    }
    int j = 0;
    for (int i = 1; i < (int)anchors.size(); i++)
      if (std::abs(std::log(rho / anchors[i].rho)) <
          std::abs(std::log(rho / anchors[j].rho)))
        j = i;
    const Anchor &a = anchors[j];
    double d = rho - a.rho;
    cache = a.c;
    for (int k = 0; k < m.N - 1; k++) {
      cache.K[k] += d * a.d.K[k];
      cache.H[k] += d * a.d.H[k];
      cache.F[k] += d * a.d.F[k];
      if (cfg.order == 2) {
        cache.K[k] += .5 * d * d * a.dd.K[k];
        cache.H[k] += .5 * d * d * a.dd.H[k];
        cache.F[k] += .5 * d * d * a.dd.F[k];
      }
    }
  }
  void reset() {
    s = {M::Zero(m.nx, m.N), M::Zero(m.nu, m.N - 1), M::Zero(m.nx, m.N),
         M::Zero(m.nu, m.N - 1)};
    x = s.v;
    u = s.z;
    rho = cfg.rho;
    cache = initial;
    exact = false;
  }
  static void shift(M &a) {
    a.leftCols(a.cols() - 1) = a.rightCols(a.cols() - 1).eval();
  }
  void warm(const Problem &p) {
    if (p.step == 0 || cfg.warm == "cold")
      reset();
    else if (cfg.warm == "shift") {
      shift(s.z);
      shift(s.g);
      shift(s.y);
      s.g.col(m.N - 1).setZero();
      s.y.col(m.N - 2).setZero();
      s.v.col(0) = p.x0;
      for (int k = 0; k < m.N - 1; k++) {
        if (k == m.N - 2) {
          // A terminal feedback policy, clipped to the input box.
          M H = m.R + m.B.transpose() * m.P * m.B;
          s.z.col(k) = -H.ldlt().solve(m.B.transpose() * m.P * m.A *
                                       (s.v.col(k) - p.ref.col(k)));
          s.z.col(k) = s.z.col(k).cwiseMax(-m.ub).cwiseMin(m.ub);
        }
        s.v.col(k + 1) = m.A * s.v.col(k) + m.B * s.z.col(k);
      }
      for (int k = 0; k < m.N; k++)
        s.v.col(k) = s.v.col(k).cwiseMax(-m.xb).cwiseMin(m.xb);
    }
    histF.clear();
    histT.clear();
  }
  V pack(const State &a) const {
    V v(2 * (m.nx * m.N + m.nu * (m.N - 1)));
    int i = 0;
    for (const M *b : {&a.v, &a.z, &a.g, &a.y}) {
      v.segment(i, b->size()) = Eigen::Map<const V>(b->data(), b->size());
      i += b->size();
    }
    return v;
  }
  State unpack(const V &v) const {
    State a = s;
    int i = 0;
    for (M *b : {&a.v, &a.z, &a.g, &a.y}) {
      *b = Eigen::Map<const M>(v.data() + i, b->rows(), b->cols());
      i += b->size();
    }
    return a;
  }
  State map(const State &a, const Problem &p) {
    sweeps++;
    M q = -m.Q * p.ref + rho * dx.asDiagonal() * (a.g - a.v);
    q.col(m.N - 1) =
        -m.P * p.ref.col(m.N - 1) +
        rho * dx.asDiagonal() * (a.g.col(m.N - 1) - a.v.col(m.N - 1));
    M r = rho * du.asDiagonal() * (a.y - a.z), costate = q, d(m.nu, m.N - 1);
    for (int k = m.N - 2; k >= 0; k--) {
      d.col(k) = cache.H[k] * (m.B.transpose() * costate.col(k + 1) + r.col(k));
      costate.col(k) = q.col(k) + cache.F[k] * costate.col(k + 1) -
                       cache.K[k].transpose() * r.col(k);
    }
    x.col(0) = p.x0;
    for (int k = 0; k < m.N - 1; k++) {
      u.col(k) = -cache.K[k] * x.col(k) - d.col(k);
      x.col(k + 1) = m.A * x.col(k) + m.B * u.col(k);
    }
    M xx = cfg.alpha * x + (1 - cfg.alpha) * a.v,
      uu = cfg.alpha * u + (1 - cfg.alpha) * a.z;
    State b = a;
    b.v = xx + a.g;
    b.z = uu + a.y;
    for (int k = 0; k < m.N; k++)
      b.v.col(k) = b.v.col(k).cwiseMax(-m.xb).cwiseMin(m.xb);
    for (int k = 0; k < m.N - 1; k++)
      b.z.col(k) = b.z.col(k).cwiseMax(-m.ub).cwiseMin(m.ub);
    b.g = a.g + xx - b.v;
    b.y = a.y + uu - b.z;
    return b;
  }
  std::pair<double, double> residual(const State &a, const Problem &p) const {
    double pri = std::max(inf(x - a.v), inf(u - a.z)), stat = 0;
    V t = m.P * (x.col(m.N - 1) - p.ref.col(m.N - 1)) +
          rho * dx.asDiagonal() * a.g.col(m.N - 1);
    for (int k = m.N - 2; k >= 0; k--) {
      V grad = m.R * u.col(k) + rho * du.asDiagonal() * a.y.col(k) +
               m.B.transpose() * t;
      stat = std::max(stat, inf(grad));
      t = m.Q * (x.col(k) - p.ref.col(k)) + rho * dx.asDiagonal() * a.g.col(k) +
          m.A.transpose() * t;
    }
    return {pri, stat};
  }
  struct Result {
    int iter;
    bool solved;
    double pri, stat, us, obj, violation;
  };
  Result solve(const Problem &p) {
    auto start = Clock::now();
    warm(p);
    sweeps = updates = fallbacks = accepted = 0;
    double pri = 1e100, stat = 1e100, best = 1e100;
    int stale = 0, it = 0;
    for (; it < 5000; it++) {
      State old = s;
      State next = map(old, p);
      if (cfg.memory) {
        V f = pack(next) - pack(old), t = pack(next);
        histF.push_back(f);
        histT.push_back(t);
        if (histF.size() > size_t(cfg.memory + 1)) {
          histF.erase(histF.begin());
          histT.erase(histT.begin());
        }
        if (histF.size() > 1 && it % 3 == 2) {
          int n = histF.size() - 1;
          M DF(f.size(), n), DT(f.size(), n);
          for (int j = 0; j < n; j++) {
            DF.col(j) = histF[j + 1] - histF[j];
            DT.col(j) = histT[j + 1] - histT[j];
          }
          M G = DF.transpose() * DF;
          G.diagonal().array() += 1e-10 * std::max(1., G.trace());
          V coeff = G.ldlt().solve(DF.transpose() * f);
          if (coeff.allFinite() && coeff.norm() < 20) {
            V candidate = t - DT * coeff;
            M savedX = x, savedU = u;
            State trial = map(unpack(candidate), p);
            V tf = pack(trial) - candidate;
            if (tf.allFinite() && tf.norm() < .9 * f.norm()) {
              next = trial;
              accepted++;
            } else {
              x = savedX;
              u = savedU;
            }
          }
        }
      }
      s = next;
      auto res = residual(s, p);
      pri = res.first;
      stat = res.second;
      if (!std::isfinite(pri + stat) || pri + stat > 1e15)
        break;
      if (pri <= 1e-4 && stat <= 1e-3) {
        it++;
        break;
      }
      double merit = std::max(pri / 1e-4, stat / 1e-3);
      if (merit < .9 * best) {
        best = merit;
        stale = 0;
      } else
        stale++;
      if (cfg.safe && !exact && stale >= 25) {
        exact = true;
        cache = makeCache(rho);
        fallbacks++;
        histF.clear();
        histT.clear();
      }
      if (cfg.mode != "fixed" && (it + 1) % 5 == 0) {
        double dual = std::max(inf(rho * dx.asDiagonal() * (s.v - old.v)),
                               inf(rho * du.asDiagonal() * (s.z - old.z)));
        double pn = pri / std::max(1., std::max(inf(x), inf(u)));
        double dn =
            dual / std::max(1., std::max(inf(rho * dx.asDiagonal() * s.g),
                                         inf(rho * du.asDiagonal() * s.y)));
        double target =
            std::clamp(rho * std::sqrt((pn + 1e-12) / (dn + 1e-12)), .1, 1000.);
        // Hysteresis avoids continuous cache/history churn.
        if (target > 2 * rho || target < rho / 2) {
          s.g *= rho / target;
          s.y *= rho / target;
          rho = target;
          setCache();
          updates++;
          histF.clear();
          histT.clear();
        }
      }
    }
    double elapsed =
        std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    double obj = 0, violation = 0;
    for (int k = 0; k < m.N; k++) {
      V e = x.col(k) - p.ref.col(k);
      obj += .5 * e.dot((k == m.N - 1 ? m.P : m.Q) * e);
      violation = std::max(violation, (x.col(k).cwiseAbs() - m.xb).maxCoeff());
    }
    for (int k = 0; k < m.N - 1; k++) {
      obj += .5 * u.col(k).dot(m.R * u.col(k));
      violation = std::max(violation, (u.col(k).cwiseAbs() - m.ub).maxCoeff());
    }
    return {it,       pri <= 1e-4 && stat <= 1e-3, pri, stat, elapsed, obj,
            violation};
  }
};
void readM(std::istream &f, M &a, int rows, int cols) {
  a.resize(rows, cols);
  for (int i = 0; i < rows; i++)
    for (int j = 0; j < cols; j++)
      f >> a(i, j);
}
int main(int argc, char **argv) {
  if (argc != 4) {
    std::cerr << "usage: benchmark model.txt problems.txt configs.txt\n";
    return 2;
  }
  std::ifstream f(argv[1]);
  Model m;
  f >> m.nx >> m.nu >> m.N;
  readM(f, m.A, m.nx, m.nx);
  readM(f, m.B, m.nx, m.nu);
  readM(f, m.Q, m.nx, m.nx);
  readM(f, m.R, m.nu, m.nu);
  readM(f, m.P, m.nx, m.nx);
  m.xb.resize(m.nx);
  m.ub.resize(m.nu);
  for (double &v : m.xb)
    f >> v;
  for (double &v : m.ub)
    f >> v;
  std::ifstream pf(argv[2]);
  int count;
  pf >> count;
  std::vector<Problem> probs;
  for (int j = 0; j < count; j++) {
    Problem p;
    pf >> p.id >> p.split >> p.scenario >> p.step >> p.oracle;
    p.x0.resize(m.nx);
    for (double &v : p.x0)
      pf >> v;
    readM(pf, p.ref, m.nx, m.N);
    probs.push_back(p);
  }
  std::ifstream cf(argv[3]);
  Config c;
  std::cout << "config,id,split,scenario,step,iterations,sweeps,solved,primal,"
               "stationarity,time_us,objective,oracle,violation,rho_updates,"
               "fallbacks,aa_accepted,rho,cache_bytes,setup_us\n"
            << std::setprecision(12);
  while (cf >> c.name >> c.mode >> c.warm >> c.rho >> c.alpha >> c.anchors >>
         c.order >> c.memory >> c.metric >> c.safe) {
    auto start = Clock::now();
    Solver solver(m, c);
    double setup =
        std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    size_t cachebytes =
        8 * (m.N - 1) * (m.nu * m.nx + m.nu * m.nu + m.nx * m.nx) *
        (2 + (c.mode == "taylor" ? c.anchors * (c.order + 1) : 0));
    for (const auto &p : probs) {
      auto r = solver.solve(p);
      std::cout << c.name << ',' << p.id << ',' << p.split << ',' << p.scenario
                << ',' << p.step << ',' << r.iter << ',' << solver.sweeps << ','
                << r.solved << ',' << r.pri << ',' << r.stat << ',' << r.us
                << ',' << r.obj << ',' << p.oracle << ',' << r.violation << ','
                << solver.updates << ',' << solver.fallbacks << ','
                << solver.accepted << ',' << solver.rho << ',' << cachebytes
                << ',' << setup << '\n';
    }
    std::cerr << "completed " << c.name << '\n';
  }
  return 0;
}
