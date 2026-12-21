#pragma once

// 3-model IMM-EKF (CV / CA / CT) for small-UAS Cartesian plots.
// Output is a common 6-state [p, v] blend + covariance. CA keeps accel
// internally; CT keeps turn rate. Do not copy this filter onto the interceptor
// (air fusion is IMF + seeker in cuas_core).

#include "cuas_core/types.hpp"

#include <array>

namespace cuas_ground {

struct ImmOutput {
  cuas::KinematicState state;
  cuas::Mat6 P = cuas::Mat6::Identity();
  std::array<double, 3> mu{{1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0}};  // CV, CA, CT
  double nis = 0.0;
  bool valid = false;
};

class ImmEkf {
 public:
  void reset();
  void init(const cuas::Vec3& p, const cuas::Vec3& v, double t_s, double sigma_m);

  void predict(double t_now_s);

  /// Position-only update (CAT 048 converted plots).
  bool update_p(const cuas::Vec3& z, double sigma_m, double t_now_s);

  /// Position + velocity (CAT 062 / JSON with vn/ve/vd).
  bool update_pv(const cuas::Vec3& z_p, const cuas::Vec3& z_v, double sigma_p, double sigma_v,
                 double t_now_s);

  ImmOutput output() const;
  bool initialized() const { return init_; }
  double t_state_s() const { return t_; }

 private:
  void mix();
  void combine();
  void predict_cv(double dt, bool add_q = true);
  void predict_ca(double dt, bool add_q = true);
  void predict_ct(double dt, bool add_q = true);
  double update_one_p(int model, const cuas::Vec3& z, double sigma_m);
  double update_one_pv(int model, const cuas::Vec3& z_p, const cuas::Vec3& z_v, double sigma_p,
                       double sigma_v);

  bool init_ = false;
  double t_ = 0.0;
  std::array<double, 3> mu_{{0.8, 0.15, 0.05}};
  cuas::Vec6 x_cv_ = cuas::Vec6::Zero();
  cuas::Mat6 P_cv_ = cuas::Mat6::Identity();
  Eigen::Matrix<double, 9, 1> x_ca_ = Eigen::Matrix<double, 9, 1>::Zero();
  Eigen::Matrix<double, 9, 9> P_ca_ = Eigen::Matrix<double, 9, 9>::Identity();
  Eigen::Matrix<double, 7, 1> x_ct_ = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 7, 7> P_ct_ = Eigen::Matrix<double, 7, 7>::Identity();
  ImmOutput last_;
};

}  // namespace cuas_ground
