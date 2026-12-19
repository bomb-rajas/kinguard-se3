// Checks the replay helpers: CSV line parsing, chunk truncation at episode end, and the fitted envelope.
#include "replay_core.hpp"
#include "check.hpp"

#include <cmath>
#include <cstdio>

using namespace kinguard;
using namespace kinguard::replay;

int main() {
  std::puts("test_replay");

  // Parsing: 14 fields; a short line is rejected.
  Frame f;
  KG_CHECK(parse_line("3,0.500000,0.1,0.2,0.3,0.4,0.5,0.6,1.1,1.2,1.3,1.4,1.5,1.6", f));
  KG_CHECK(f.episode == 3 && std::fabs(f.t - 0.5) < 1e-12);
  KG_CHECK(std::fabs(f.q[5] - 0.6) < 1e-12 && std::fabs(f.a[0] - 1.1) < 1e-12);
  KG_CHECK(!parse_line("3,0.5,0.1,0.2", f));
  std::puts("  parse_line: ok");

  // Chunk: two episodes of 3 frames each; frame 1 of episode 0 has only 2 actions left in its episode.
  std::vector<Frame> fr;
  for (int e = 0; e < 2; ++e)
    for (int k = 0; k < 3; ++k) {
      Frame g;
      g.episode = e;
      g.t = k * kDt;
      g.q.fill(0.0);
      g.a.fill(10.0 * e + k);
      fr.push_back(g);
    }
  const Chunk c = build_chunk(fr, 1);
  KG_CHECK(c.horizon == 2);
  KG_CHECK(std::fabs(c.q[0][0] - 1.0) < 1e-12 && std::fabs(c.q[1][0] - 2.0) < 1e-12);
  KG_CHECK(std::fabs(c.t_stamp - kDt) < 1e-12);
  KG_CHECK(build_chunk(fr, 5).horizon == 1);  // last frame of episode 1
  std::puts("  build_chunk: ok");

  // Envelope from episode 0 only: position = observed extremes +/- margin; velocity from per-frame change.
  std::vector<Frame> train;
  for (int k = 0; k < 4; ++k) {
    Frame g;
    g.episode = 0;
    g.t = k * kDt;
    g.q.fill(0.0);
    g.a.fill(0.0);
    g.q[0] = 0.1 * k;  // state climbs 0.1 rad per frame: max |delta a| is taken on the action only
    g.a[0] = 0.1 * k;
    train.push_back(g);
  }
  Frame other = train[0];
  other.episode = 1;
  other.a[0] = 9.0;  // outside the training episodes: must not widen the envelope
  train.push_back(other);
  const Limits lim = fit_envelope(train, 1);
  KG_CHECK(std::fabs(lim.q_max[0] - (0.3 + kPosMargin)) < 1e-12);
  KG_CHECK(std::fabs(lim.q_min[0] - (0.0 - kPosMargin)) < 1e-12);
  KG_CHECK(std::fabs(lim.v_max[0] - kRateMargin * 0.1 / kDt) < 1e-9);
  KG_CHECK(limits_valid(lim));
  std::puts("  fit_envelope: ok");

  std::puts("test_replay: all passed");
  return 0;
}
