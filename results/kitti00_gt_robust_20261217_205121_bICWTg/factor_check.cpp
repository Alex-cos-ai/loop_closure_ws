#include "sc_pgo/loop_noise.hpp"
#include <gtsam/linear/GaussianFactorGraph.h>
#include <cassert>
#include <iostream>
#include <limits>

int main() {
  using namespace gtsam;
  const Pose3 prev(Rot3::RzRyRx(0.1, 0.2, -0.4), Point3(2, -3, 3));
  const Pose3 curr = prev.compose(Pose3::Expmap((Vector6() << 0, 0, 0.2, 2, 0, 0).finished()));
  const Pose3 measured;
  const Values poses({{1, genericValue(prev)}, {2, genericValue(curr)}});
  const double tol = 1e-9;
  const auto run = [&](const std::string& mode, double expected_rot, double expected_trans) {
    sc_pgo::LoopNoise noise(mode, 1.0, 0.1);
    NonlinearFactorGraph graph;
    noise.add(graph, 1, 2, measured);
    const auto d = noise.diagnostics(prev, curr, measured);
    assert(std::abs(d.residual.head<3>().norm()-0.2) < tol);
    assert(std::abs(d.residual.tail<3>().norm()-2.0) < tol);
    std::cout << mode << ' ' << d.rotation_weight << ' ' << d.translation_weight << std::endl;
    assert(std::abs(d.rotation_weight-expected_rot) < tol);
    assert(std::abs(d.translation_weight-expected_trans) < tol);
    assert(graph.size() == (mode == "none" ? 1u : 2u));
    const auto linear = graph.linearize(poses);
    assert(linear->size() == graph.size());
    auto base = BetweenFactor<Pose3>(1, 2, measured,
      noiseModel::Diagonal::Variances(Vector6::Constant(sc_pgo::LoopNoise::kVariance)));
    for (size_t i=0; i<graph.size(); ++i) {
      const auto& factor = graph.at(i);
      assert(std::abs(factor->clone()->error(poses)-factor->error(poses)) < tol);
      const auto& actual = dynamic_cast<const BetweenFactor<Pose3>&>(*factor);
      Matrix H1, H2, full1, full2;
      const auto err = actual.evaluateError(prev,curr,H1,H2);
      base.evaluateError(prev,curr,full1,full2);
      const int rows = mode == "none" ? 6 : 3;
      assert(H1.rows() == rows && H1.cols() == 6 && H2.rows() == rows && H2.cols() == 6);
      assert((H1-full1.middleRows(3*i,rows)).norm() < tol);
      assert((H2-full2.middleRows(3*i,rows)).norm() < tol);
      assert((err-d.residual.segment(3*i,rows)).norm() < tol);
      const double expected_w = i == 0 ? expected_rot : expected_trans;
      assert((actual.noiseModel()->whiten(err) - std::sqrt(expected_w / 0.5) * err).norm() < tol);
    }
    return graph.error(poses);
  };
  const auto none = run("none", 1, 1);
  assert(std::abs(none-4.04) < tol);
  const auto huber = run("huber", 0.5, 0.5);
  assert(huber < none);
  const auto cauchy = run("cauchy", 0.2, 0.2);
  assert(cauchy < huber);
  // Only the rotation block exceeds its Huber threshold here.
  const sc_pgo::LoopNoise independent("huber", 3.0, 0.1);
  const auto d = independent.diagnostics(prev, curr, measured);
  assert(std::abs(d.rotation_weight-0.5) < tol && d.translation_weight == 1.0);
  for(const auto& conf : {std::make_pair("invalid", 1.0), std::make_pair("huber", 0.0),
                          std::make_pair("cauchy", std::numeric_limits<double>::infinity())}) {
    bool rejected = false;
    try { sc_pgo::LoopNoise invalid(conf.first, conf.second, 0.1); }
    catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
  }
  std::cout << "Loop residual, Jacobian, clone, covariance and independent weights OK\n";
}
