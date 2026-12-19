// Checks the replay helpers: CSV and manifest parsing, chunk truncation at episode end, percentile, the
// train cutoff, and the percentile + margin envelope.
#include "replay_core.hpp"
#include "check.hpp"

#include <cmath>
#include <cstdio>

using namespace kinguard;
using namespace kinguard::replay;

static Frame make_frame(int ep, double t, double q0, double a0) {
  Frame g;
  g.episode = ep;
  g.t = t;
  g.q.fill(0.0);
  g.a.fill(0.0);
  g.q[0] = q0;
  g.a[0] = a0;
  return g;
}

int main() {
  std::puts("test_replay");
  const double dt = 1.0 / 30.0;

  // Parsing: 14 fields; a short line is rejected.
  Frame f;
  KG_CHECK(parse_line("3,0.500000,0.1,0.2,0.3,0.4,0.5,0.6,1.1,1.2,1.3,1.4,1.5,1.6", f));
  KG_CHECK(f.episode == 3 && std::fabs(f.t - 0.5) < 1e-12);
  KG_CHECK(std::fabs(f.q[5] - 0.6) < 1e-12 && std::fabs(f.a[0] - 1.1) < 1e-12);
  KG_CHECK(!parse_line("3,0.5,0.1,0.2", f));
  std::puts("  parse_line: ok");

  // Manifest: header skipped; rows with fps <= 0 or missing fields are dropped.
  const char* mpath = "test_replay_manifest.csv";
  if (std::FILE* fp = std::fopen(mpath, "w")) {
    std::fputs("name,csv,fps,dims\nok_a,ok_a.csv,50,6\nbad_fps,bad.csv,0,6\nshort,short.csv\n", fp);
    std::fclose(fp);
  }
  std::vector<DatasetSpec> specs;
  KG_CHECK(load_manifest(mpath, specs));
  KG_CHECK(specs.size() == 1 && specs[0].name == "ok_a" && specs[0].csv == "ok_a.csv" && specs[0].fps == 50.0);
  std::remove(mpath);
  std::puts("  load_manifest: ok");

  // Chunk: two episodes of 3 frames each; frame 1 of episode 0 has only 2 actions left in its episode.
  std::vector<Frame> fr;
  for (int e = 0; e < 2; ++e)
    for (int k = 0; k < 3; ++k) {
      Frame g = make_frame(e, k * dt, 0.0, 10.0 * e + k);
      g.a.fill(10.0 * e + k);
      fr.push_back(g);
    }
  const Chunk c = build_chunk(fr, 1);
  KG_CHECK(c.horizon == 2);
  KG_CHECK(std::fabs(c.q[0][0] - 1.0) < 1e-12 && std::fabs(c.q[1][0] - 2.0) < 1e-12);
  KG_CHECK(std::fabs(c.t_stamp - dt) < 1e-12);
  KG_CHECK(build_chunk(fr, 5).horizon == 1);  // last frame of episode 1
  std::puts("  build_chunk: ok");

  // Percentile: nearest rank on 1..100.
  std::vector<double> v;
  for (int k = 1; k <= 100; ++k) v.push_back(k);
  KG_CHECK(percentile(v, 0.50) == 50.0);
  KG_CHECK(percentile(v, 0.995) == 100.0);
  KG_CHECK(percentile(v, 0.01) == 1.0);
  std::puts("  percentile: ok");

  // Train cutoff: 5 episodes, frac 0.8 -> episodes 0..3 train, 4 held out. Two episodes -> one trains.
  std::vector<Frame> five;
  for (int e = 0; e < 5; ++e) five.push_back(make_frame(e, 0.0, 0.0, 0.0));
  KG_CHECK(train_cutoff(five, 0.8) == 4);
  std::vector<Frame> two(five.begin(), five.begin() + 2);
  KG_CHECK(train_cutoff(two, 0.8) == 1);
  std::puts("  train_cutoff: ok");

  // Envelope, margin 0: box is the observed [min, max] (trim 0) of train values; test rows of episode 1 are ignored.
  std::vector<Frame> train;
  for (int k = 0; k < 4; ++k) train.push_back(make_frame(0, k * dt, 0.1 * k, 0.1 * k));
  train.push_back(make_frame(1, 0.0, 0.0, 9.0));  // held out: must not widen the envelope
  const Limits lim = fit_envelope(train, 1, dt, 0.0, 0.0);
  KG_CHECK(std::fabs(lim.q_max[0] - 0.3) < 1e-12 && std::fabs(lim.q_min[0] - 0.0) < 1e-12);
  KG_CHECK(std::fabs(lim.v_max[0] - kRateMargin * 0.1 / dt) < 1e-9);
  KG_CHECK(limits_valid(lim));
  // Margin widens each side by margin * range: range 0.3, margin 0.5 -> [-0.15, 0.45].
  const Limits wide = fit_envelope(train, 1, dt, 0.0, 0.5);
  KG_CHECK(std::fabs(wide.q_max[0] - 0.45) < 1e-12 && std::fabs(wide.q_min[0] + 0.15) < 1e-12);
  std::puts("  fit_envelope margin: ok");

  // Trim: one outlier among 99 frames. Trim 0 keeps it; trim 1% drops it (P99 of 200 values is 98).
  std::vector<Frame> outl;
  for (int k = 0; k < 99; ++k) outl.push_back(make_frame(0, k * dt, k, k));
  outl.push_back(make_frame(0, 99 * dt, 1000.0, 1000.0));
  KG_CHECK(fit_envelope(outl, 1, dt, 0.0, 0.0).q_max[0] == 1000.0);
  KG_CHECK(fit_envelope(outl, 1, dt, 1.0, 0.0).q_max[0] == 98.0);
  std::puts("  fit_envelope trim: ok");

  std::puts("test_replay: all passed");
  return 0;
}
