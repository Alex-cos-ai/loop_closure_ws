// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

#include <boost/make_shared.hpp>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

namespace sc_pgo
{
// Take one tangent-space block of the original BetweenFactor. Keep GTSAM's
// Pose3 chart and slice its Jacobians as well as its residual.
template<int Offset>
class LoopBetweenBlock final : public gtsam::BetweenFactor<gtsam::Pose3>
{
  using Base = gtsam::BetweenFactor<gtsam::Pose3>;
  static_assert(Offset == 0 || Offset == 3);

public:
  using Base::Base;

  gtsam::NonlinearFactor::shared_ptr clone() const override
  {
    return boost::make_shared<LoopBetweenBlock>(*this);
  }

  gtsam::Vector evaluateError(
    const gtsam::Pose3 & prev, const gtsam::Pose3 & curr,
    boost::optional<gtsam::Matrix &> H1 = boost::none,
    boost::optional<gtsam::Matrix &> H2 = boost::none) const override
  {
    const gtsam::Vector full = Base::evaluateError(prev, curr, H1, H2);
    if (H1) {*H1 = H1->middleRows<3>(Offset).eval();}
    if (H2) {*H2 = H2->middleRows<3>(Offset).eval();}
    return full.segment<3>(Offset);
  }
};

class LoopNoise
{
public:
  // Preserve the original diagonal covariance for the loop edge.
  static constexpr double kVariance = 0.5;

  struct Diagnostics
  {
    gtsam::Vector6 residual;  // [rotation tangent in rad, translation tangent in m]
    double rotation_weight;
    double translation_weight;
  };

  LoopNoise(const std::string & mode, double translation_delta_m, double rotation_delta_rad)
  {
    if (mode != "none" && mode != "huber" && mode != "cauchy" &&
      mode != "legacy_cauchy")
    {
      throw std::invalid_argument(
        "robust_kernel must be none, huber, cauchy, or legacy_cauchy; got " + mode);
    }
    if (!std::isfinite(translation_delta_m) || translation_delta_m <= 0.0 ||
      !std::isfinite(rotation_delta_rad) || rotation_delta_rad <= 0.0)
    {
      throw std::invalid_argument("loop deltas must be finite and strictly positive");
    }
    gaussian_ = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Constant(kVariance));
    if (mode == "legacy_cauchy") {
      legacy_ = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Cauchy::Create(1),
        gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Constant(kVariance)));
    } else if (mode != "none") {
      rotation_ = makeBlock(mode, rotation_delta_rad);
      translation_ = makeBlock(mode, translation_delta_m);
    }
  }

  void add(
    gtsam::NonlinearFactorGraph & graph, gtsam::Key prev, gtsam::Key curr,
    const gtsam::Pose3 & measured) const
  {
    if (legacy_) {
      graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        prev, curr, measured, legacy_);
    } else if (rotation_) {
      graph.emplace_shared<LoopBetweenBlock<0>>(prev, curr, measured, rotation_);
      graph.emplace_shared<LoopBetweenBlock<3>>(prev, curr, measured, translation_);
    } else {
      graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(prev, curr, measured, gaussian_);
    }
  }

  Diagnostics diagnostics(
    const gtsam::Pose3 & prev, const gtsam::Pose3 & curr,
    const gtsam::Pose3 & measured) const
  {
    const gtsam::Vector6 r = gtsam::traits<gtsam::Pose3>::Local(measured, prev.between(curr));
    if (legacy_) {
      const double weight = legacy_->robust()->weight(legacy_->unweightedWhiten(r).norm());
      return {r, weight, weight};
    }
    return {r, blockWeight(rotation_, r.head<3>()), blockWeight(translation_, r.tail<3>())};
  }

private:
  static double blockWeight(
    const gtsam::noiseModel::Robust::shared_ptr & model, const gtsam::Vector3 & r)
  {
    if (!model) {return 1.0;}
    return model->robust()->weight(model->unweightedWhiten(r).norm());
  }

  static gtsam::noiseModel::Robust::shared_ptr makeBlock(
    const std::string & mode, double physical_delta)
  {
    namespace nm = gtsam::noiseModel;
    // GTSAM applies the kernel after whitening; convert the physical threshold
    // to sigma units without modifying the underlying information matrix.
    const double delta = physical_delta / std::sqrt(kVariance);
    const auto scheme = nm::mEstimator::Base::Block;
    nm::mEstimator::Base::shared_ptr kernel;
    if (mode == "huber") {
      kernel = nm::mEstimator::Huber::Create(delta, scheme);
    } else {
      kernel = nm::mEstimator::Cauchy::Create(delta, scheme);
    }
    return nm::Robust::Create(
      kernel, nm::Diagonal::Variances(gtsam::Vector3::Constant(kVariance)));
  }

  gtsam::noiseModel::Diagonal::shared_ptr gaussian_;
  gtsam::noiseModel::Robust::shared_ptr legacy_;
  gtsam::noiseModel::Robust::shared_ptr rotation_;
  gtsam::noiseModel::Robust::shared_ptr translation_;
};
}  // namespace sc_pgo
