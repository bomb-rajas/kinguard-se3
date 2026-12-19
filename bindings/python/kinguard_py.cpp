// pybind11 module "kinguard" over the header-only library. Nominal 6-DoF placeholder arm (see poe.hpp).
// Built only with -DKINGUARD_PYTHON=ON. Arrays are numpy float64; joint vectors have 6 entries.
#include "kinguard/dynamics/rnea.hpp"
#include "kinguard/kinematics/ik.hpp"
#include "kinguard/kinematics/poe.hpp"
#include "kinguard/planning/rrt_connect.hpp"
#include "kinguard/safety/gate.hpp"

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace py = pybind11;
using namespace py::literals;
using namespace kinguard;

namespace {

using MatX6 = Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>;

const PoeModel& model() {
  static const PoeModel m = nominal_arm_poe();
  return m;
}

const char* verdict_name(Verdict v) {
  switch (v) {
    case Verdict::Allow: return "Allow";
    case Verdict::Projected: return "Projected";
    case Verdict::VetoHold: return "VetoHold";
    case Verdict::VetoRecover: return "VetoRecover";
  }
  return "?";
}

const char* guard_name(std::size_t g) {
  static const char* names[] = {"NonFinite", "Embodiment", "Stale", "Position", "Velocity", "StepJump", "Floor"};
  return names[g];
}

// Copies an (H, 6) numpy array into a Chunk. The gate's embodiment check rejects H == 0 or H > kMaxHorizon.
Chunk to_chunk(const MatX6& qs, double t_stamp) {
  if (qs.rows() > static_cast<Eigen::Index>(kMaxHorizon)) throw std::invalid_argument("chunk horizon exceeds kMaxHorizon");
  Chunk c;
  c.horizon = static_cast<std::size_t>(qs.rows());
  c.t_stamp = t_stamp;
  for (Eigen::Index k = 0; k < qs.rows(); ++k) {
    c.q[static_cast<std::size_t>(k)].setZero();
    c.q[static_cast<std::size_t>(k)].head<kArmDof>() = qs.row(k).transpose();
  }
  return c;
}

Vec6 vec6_or(const std::optional<Vec6>& v, double fill) {
  return v ? *v : Vec6::Constant(fill);
}

}  // namespace

PYBIND11_MODULE(kinguard, m) {
  m.doc() = "KinGuard-SE3: pre-execution safety gate, PoE/DH kinematics, IK, RNEA, RRT-Connect (nominal arm geometry)";

  m.def("fk", [](const Vec6& q) { return fk_poe(model(), q); }, "q"_a,
        "Forward kinematics (PoE). Returns the 4x4 base-to-EE homogeneous transform.");

  m.def(
      "ik",
      [](const Mat4& target, const Vec6& q0, const std::optional<Vec6>& q_min, const std::optional<Vec6>& q_max) {
        IkOptions o;
        o.q_min = vec6_or(q_min, -std::numeric_limits<double>::infinity());
        o.q_max = vec6_or(q_max, std::numeric_limits<double>::infinity());
        const IkResult r = ik_dls(model(), target, q0, o);
        return py::dict("q"_a = r.q, "converged"_a = r.converged, "iters"_a = r.iters, "err"_a = r.err);
      },
      "target"_a, "q0"_a, "q_min"_a = py::none(), "q_max"_a = py::none(),
      "Damped-least-squares IK. Joints are clamped to [q_min, q_max] at every step when given.");

  m.def(
      "rnea",
      [](const Vec6& q, const Vec6& qd, const Vec6& qdd) {
        return rnea<kArmDof>(kNominalArmDh, kNominalArmLinks, q, qd, qdd, kGravity);
      },
      "q"_a, "qd"_a, "qdd"_a, "Inverse dynamics tau for the placeholder link inertias (not identified).");

  m.def(
      "rrt_connect",
      [](const Vec6& start, const Vec6& goal, double floor_z, const Vec6& q_min, const Vec6& q_max, double step,
         double resolution, std::size_t max_iters, std::uint64_t seed) -> std::optional<MatX6> {
        RrtOptions o;
        o.q_min = q_min;
        o.q_max = q_max;
        o.step = step;
        o.resolution = resolution;
        o.max_iters = max_iters;
        o.seed = seed;
        const auto path = rrt_connect(start, goal, arm_validity(model(), floor_z, q_min, q_max), o);
        if (!path) return std::nullopt;
        MatX6 out(static_cast<Eigen::Index>(path->size()), 6);
        for (std::size_t i = 0; i < path->size(); ++i) out.row(static_cast<Eigen::Index>(i)) = (*path)[i].transpose();
        return out;
      },
      "start"_a, "goal"_a, "floor_z"_a = 0.0, "q_min"_a = Vec6::Constant(-2.0), "q_max"_a = Vec6::Constant(2.0),
      "step"_a = 0.1, "resolution"_a = 0.01, "max_iters"_a = 5000, "seed"_a = 1,
      "RRT-Connect in joint space. Returns an (N, 6) path from start to goal, or None if no path was found.");

  py::class_<Limits>(m, "Limits")
      .def(py::init<>())
      .def_property(
          "q_min", [](const Limits& l) { return Vec6(l.q_min.head<kArmDof>()); },
          [](Limits& l, const Vec6& v) { l.q_min.head<kArmDof>() = v; })
      .def_property(
          "q_max", [](const Limits& l) { return Vec6(l.q_max.head<kArmDof>()); },
          [](Limits& l, const Vec6& v) { l.q_max.head<kArmDof>() = v; })
      .def_property(
          "v_max", [](const Limits& l) { return Vec6(l.v_max.head<kArmDof>()); },
          [](Limits& l, const Vec6& v) { l.v_max.head<kArmDof>() = v; })
      .def_readwrite("dt", &Limits::dt)
      .def_readwrite("step_jump_max", &Limits::step_jump_max)
      .def_readwrite("floor_z", &Limits::floor_z)
      .def_readwrite("heartbeat_timeout", &Limits::heartbeat_timeout);

  py::class_<SafetyGate>(m, "SafetyGate")
      .def(py::init([](const Limits& l) { return SafetyGate(l, model()); }), "limits"_a)
      .def(
          "evaluate",
          [](const SafetyGate& g, const Vec6& q, const MatX6& chunk, double t_stamp, double now,
             double last_heartbeat) {
            State s;
            s.q.head<kArmDof>() = q;
            const GateVerdict v = g.evaluate(s, to_chunk(chunk, t_stamp), Context{now, last_heartbeat});
            py::list names;
            for (std::size_t i = 0; i < kNumGuards; ++i)
              if (v.triggered & (1u << i)) names.append(guard_name(i));
            MatX6 proj(static_cast<Eigen::Index>(v.projected.horizon), 6);
            for (std::size_t k = 0; k < v.projected.horizon; ++k)
              proj.row(static_cast<Eigen::Index>(k)) = v.projected.q[k].head<kArmDof>().transpose();
            return py::dict("verdict"_a = verdict_name(v.verdict), "mask"_a = v.triggered,
                            "triggered"_a = names, "projected"_a = proj);
          },
          "q"_a, "chunk"_a, "t_stamp"_a, "now"_a, "last_heartbeat"_a,
          "Checks one proposed chunk (H x 6, H <= 16) against the current state. Returns verdict name, guard mask,\n"
          "names of triggered guards, and the projected chunk.");
}
