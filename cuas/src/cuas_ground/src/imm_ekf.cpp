#include "cuas_ground/imm_ekf.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_ground/radar_plot.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace cuas_ground {
namespace {

using Vec9 = Eigen::Matrix<double, 9, 1>;
using Mat9 = Eigen::Matrix<double, 9, 9>;
using Vec7 = Eigen::Matrix<double, 7, 1>;
using Mat7 = Eigen::Matrix<double, 7, 7>;
using Mat3 = cuas::Mat3;

constexpr double kPiCvCv = 0.90;
constexpr double kPiCvCa = 0.05;
constexpr double kPiCvCt = 0.05;
constexpr double kPiCaCv = 0.10;
constexpr double kPiCaCa = 0.80;
constexpr double kPiCaCt = 0.10;
constexpr double kPiCtCv = 0.10;
constexpr double kPiCtCa = 0.10;
constexpr double kPiCtCt = 0.80;

const double kPi[3][3] = {
    {kPiCvCv, kPiCvCa, kPiCvCt},
    {kPiCaCv, kPiCaCa, kPiCaCt},
    {kPiCtCv, kPiCtCa, kPiCtCt},
};

cuas::Vec6 pv_from_ca(const Vec9& x) { return x.head<6>(); }

cuas::Vec6 pv_from_ct(const Vec7& x) {
  cuas::Vec6 y;
  y << x(0), x(1), x(5), x(2), x(3), x(6);
  return y;
}

void ca_from_pv(const cuas::Vec6& pv, Vec9* x) {
  x->head<6>() = pv;
}

void ct_from_pv(const cuas::Vec6& pv, Vec7* x) {
  (*x)(0) = pv(0);
  (*x)(1) = pv(1);
  (*x)(2) = pv(3);
  (*x)(3) = pv(4);
  (*x)(5) = pv(2);
  (*x)(6) = pv(5);
}

cuas::Mat6 Ppv_from_ca(const Mat9& P) { return P.topLeftCorner<6, 6>(); }

cuas::Mat6 Ppv_from_ct(const Mat7& P) {
  cuas::Mat6 O = cuas::Mat6::Zero();
  // CT order: x y vx vy w z vz  →  p(x,y,z) v(vx,vy,vz)
  const int map[6] = {0, 1, 5, 2, 3, 6};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      O(r, c) = P(map[r], map[c]);
    }
  }
  return O;
}

void Pca_from_pv(const cuas::Mat6& Ppv, Mat9* P) {
  P->topLeftCorner<6, 6>() = Ppv;
}

void Pct_from_pv(const cuas::Mat6& Ppv, Mat7* P) {
  const int map[6] = {0, 1, 5, 2, 3, 6};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      (*P)(map[r], map[c]) = Ppv(r, c);
    }
  }
}

bool inv3(const Mat3& A, Mat3* Ainv) {
  Eigen::LDLT<Mat3> ldlt(A);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  *Ainv = ldlt.solve(Mat3::Identity());
  return Ainv->allFinite();
}

template <int N>
void joseph_p(Eigen::Matrix<double, N, N>* P, const Eigen::Matrix<double, N, 3>& K,
              const Eigen::Matrix<double, 3, N>& H, const Mat3& R) {
  using MatN = Eigen::Matrix<double, N, N>;
  const MatN A = MatN::Identity() - K * H;
  MatN Pn = A * (*P) * A.transpose() + K * R * K.transpose();
  *P = 0.5 * (Pn + Pn.transpose());
}

double gauss_like(double nis, int dof) {
  // Unnormalized exp(-NIS/2) * S^{-1/2} proxy: just exp(-NIS/2) is enough for IMM.
  (void)dof;
  const double x = std::max(0.0, nis);
  return std::exp(-0.5 * x) + 1e-16;
}

cuas::Mat6 F_cv(double dt) {
  cuas::Mat6 F = cuas::Mat6::Identity();
  for (int i = 0; i < 3; ++i) {
    F(i, i + 3) = dt;
  }
  return F;
}

Mat9 F_ca(double dt) {
  Mat9 F = Mat9::Identity();
  const double dt2 = 0.5 * dt * dt;
  for (int i = 0; i < 3; ++i) {
    F(i, i + 3) = dt;
    F(i, i + 6) = dt2;
    F(i + 3, i + 6) = dt;
  }
  return F;
}

void Q_cv(cuas::Mat6* Q, double dt, double q_acc) {
  *Q = cuas::Mat6::Zero();
  cuas::inflate_process_noise(*Q, dt, q_acc);
}

void Q_ca(Mat9* Q, double dt, double q_jerk) {
  *Q = Mat9::Zero();
  const double q = q_jerk * q_jerk;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  const double dt5 = dt4 * dt;
  // Discrete white-jerk, per axis (Li & Jilkov 2003).
  for (int i = 0; i < 3; ++i) {
    (*Q)(i, i) = q * dt5 / 20.0;
    (*Q)(i, i + 3) = q * dt4 / 8.0;
    (*Q)(i, i + 6) = q * dt3 / 6.0;
    (*Q)(i + 3, i) = (*Q)(i, i + 3);
    (*Q)(i + 3, i + 3) = q * dt3 / 3.0;
    (*Q)(i + 3, i + 6) = q * dt2 / 2.0;
    (*Q)(i + 6, i) = (*Q)(i, i + 6);
    (*Q)(i + 6, i + 3) = (*Q)(i + 3, i + 6);
    (*Q)(i + 6, i + 6) = q * dt;
  }
}

}  // namespace

void ImmEkf::reset() {
  init_ = false;
  t_ = 0.0;
  mu_ = {{0.8, 0.15, 0.05}};
  x_cv_.setZero();
  P_cv_ = cuas::Mat6::Identity();
  x_ca_.setZero();
  P_ca_ = Mat9::Identity();
  x_ct_.setZero();
  P_ct_ = Mat7::Identity();
  last_ = {};
}

void ImmEkf::init(const cuas::Vec3& p, const cuas::Vec3& v, double t_s, double sigma_m) {
  reset();
  init_ = true;
  t_ = t_s;
  const double s2 = std::max(0.25, sigma_m * sigma_m);
  x_cv_ << p.x(), p.y(), p.z(), v.x(), v.y(), v.z();
  P_cv_ = cuas::Mat6::Identity();
  for (int i = 0; i < 3; ++i) {
    P_cv_(i, i) = s2;
    P_cv_(i + 3, i + 3) = std::max(1.0, s2);
  }
  x_ca_.setZero();
  x_ca_.head<6>() = x_cv_;
  P_ca_.setIdentity();
  P_ca_.topLeftCorner<6, 6>() = P_cv_;
  for (int i = 0; i < 3; ++i) {
    P_ca_(i + 6, i + 6) = 25.0;
  }
  x_ct_.setZero();
  ct_from_pv(x_cv_, &x_ct_);
  x_ct_(4) = 0.0;
  P_ct_.setIdentity();
  Pct_from_pv(P_cv_, &P_ct_);
  P_ct_(4, 4) = 0.25;
  combine();
}

void ImmEkf::mix() {
  double c[3] = {0, 0, 0};
  double mu_ij[3][3]{};
  for (int j = 0; j < 3; ++j) {
    for (int i = 0; i < 3; ++i) {
      c[j] += kPi[i][j] * mu_[static_cast<size_t>(i)];
    }
    c[j] = std::max(c[j], 1e-12);
    for (int i = 0; i < 3; ++i) {
      mu_ij[i][j] = kPi[i][j] * mu_[static_cast<size_t>(i)] / c[j];
    }
  }

  const cuas::Vec6 x[3] = {x_cv_, pv_from_ca(x_ca_), pv_from_ct(x_ct_)};
  const cuas::Mat6 P[3] = {P_cv_, Ppv_from_ca(P_ca_), Ppv_from_ct(P_ct_)};
  cuas::Vec6 xm[3];
  cuas::Mat6 Pm[3];
  for (int j = 0; j < 3; ++j) {
    xm[j].setZero();
    for (int i = 0; i < 3; ++i) {
      xm[j] += mu_ij[i][j] * x[i];
    }
    Pm[j].setZero();
    for (int i = 0; i < 3; ++i) {
      const cuas::Vec6 d = x[i] - xm[j];
      Pm[j] += mu_ij[i][j] * (P[i] + d * d.transpose());
    }
  }
  x_cv_ = xm[0];
  P_cv_ = Pm[0];
  const Eigen::Matrix<double, 3, 1> a_keep = x_ca_.tail<3>();
  const Eigen::Matrix<double, 3, 3> Pa = P_ca_.bottomRightCorner<3, 3>();
  ca_from_pv(xm[1], &x_ca_);
  x_ca_.tail<3>() = a_keep;
  Pca_from_pv(Pm[1], &P_ca_);
  P_ca_.bottomRightCorner<3, 3>() = Pa;
  const double w_keep = x_ct_(4);
  const double Pw = P_ct_(4, 4);
  ct_from_pv(xm[2], &x_ct_);
  x_ct_(4) = w_keep;
  Pct_from_pv(Pm[2], &P_ct_);
  P_ct_(4, 4) = Pw;
}

void ImmEkf::predict_cv(double dt, bool add_q) {
  const cuas::Mat6 F = F_cv(dt);
  x_cv_ = F * x_cv_;
  P_cv_ = F * P_cv_ * F.transpose();
  if (add_q) {
    cuas::Mat6 Q;
    Q_cv(&Q, std::abs(dt), 1.2);
    P_cv_ += Q;
  }
}

void ImmEkf::predict_ca(double dt, bool add_q) {
  const Mat9 F = F_ca(dt);
  x_ca_ = F * x_ca_;
  P_ca_ = F * P_ca_ * F.transpose();
  if (add_q) {
    Mat9 Q;
    Q_ca(&Q, std::abs(dt), 8.0);
    P_ca_ += Q;
  }
}

void ImmEkf::predict_ct(double dt, bool add_q) {
  const double x = x_ct_(0);
  const double y = x_ct_(1);
  const double vx = x_ct_(2);
  const double vy = x_ct_(3);
  const double w = x_ct_(4);
  const double z = x_ct_(5);
  const double vz = x_ct_(6);

  Mat7 F = Mat7::Identity();
  Vec7 xn = x_ct_;
  if (std::abs(w) < 1e-4) {
    xn(0) = x + vx * dt;
    xn(1) = y + vy * dt;
    xn(5) = z + vz * dt;
    F(0, 2) = dt;
    F(1, 3) = dt;
    F(5, 6) = dt;
  } else {
    const double s = std::sin(w * dt);
    const double c = std::cos(w * dt);
    xn(0) = x + s / w * vx - (1.0 - c) / w * vy;
    xn(1) = y + (1.0 - c) / w * vx + s / w * vy;
    xn(2) = c * vx - s * vy;
    xn(3) = s * vx + c * vy;
    xn(5) = z + vz * dt;
    F(0, 2) = s / w;
    F(0, 3) = -(1.0 - c) / w;
    F(1, 2) = (1.0 - c) / w;
    F(1, 3) = s / w;
    F(2, 2) = c;
    F(2, 3) = -s;
    F(3, 2) = s;
    F(3, 3) = c;
    F(5, 6) = dt;
    const double ds_dw = dt * c;
    const double dc_dw = -dt * s;
    F(0, 4) = (ds_dw * w - s) / (w * w) * vx - ( -dc_dw * w - (1.0 - c) ) / (w * w) * vy;
    F(1, 4) = (-dc_dw * w - (1.0 - c)) / (w * w) * vx + (ds_dw * w - s) / (w * w) * vy;
    F(2, 4) = dc_dw * vx - ds_dw * vy;
    F(3, 4) = ds_dw * vx + dc_dw * vy;
  }
  x_ct_ = xn;
  P_ct_ = F * P_ct_ * F.transpose();
  if (add_q) {
    Mat7 Q = Mat7::Zero();
    cuas::Mat6 q6 = cuas::Mat6::Zero();
    cuas::inflate_process_noise(q6, std::abs(dt), 1.5);
    Pct_from_pv(q6, &Q);
    Q(4, 4) = 0.15 * 0.15 * std::abs(dt);
    P_ct_ += Q;
  }
}

void ImmEkf::predict(double t_now_s) {
  if (!init_) {
    return;
  }
  const double dt = t_now_s - t_;
  if (std::abs(dt) <= 1e-6) {
    t_ = t_now_s;
    combine();
    return;
  }
  if (dt < 0.0) {
    // 1-step OOSM retrodiction: rewind without injecting process noise.
    if (dt < -kOosmHorizonS) {
      combine();
      return;
    }
    predict_cv(dt, false);
    predict_ca(dt, false);
    predict_ct(dt, false);
    t_ = t_now_s;
    combine();
    return;
  }
  if (dt > 2.0) {
    // Hard coast cap: do not integrate a multi-second hole as if it were a scan.
    t_ = t_now_s;
    combine();
    return;
  }
  mix();
  predict_cv(dt);
  predict_ca(dt);
  predict_ct(dt);
  t_ = t_now_s;
  combine();
}

double ImmEkf::update_one_p(int model, const cuas::Vec3& z, double sigma_m) {
  const double r = std::max(0.25, sigma_m * sigma_m);
  Mat3 R = Mat3::Identity() * r;
  cuas::Vec3 x_p;
  if (model == 0) {
    x_p = x_cv_.head<3>();
    Eigen::Matrix<double, 3, 6> Hh = Eigen::Matrix<double, 3, 6>::Zero();
    Hh.leftCols<3>() = Eigen::Matrix3d::Identity();
    const Mat3 S = Hh * P_cv_ * Hh.transpose() + R;
    Mat3 Sinv;
    if (!inv3(S, &Sinv)) {
      return 1e9;
    }
    const cuas::Vec3 y = z - x_p;
    const double nis = y.dot(Sinv * y);
    const Eigen::Matrix<double, 6, 3> K = P_cv_ * Hh.transpose() * Sinv;
    x_cv_ += K * y;
    joseph_p(&P_cv_, K, Hh, R);
    return nis;
  }
  if (model == 1) {
    x_p = x_ca_.head<3>();
    Eigen::Matrix<double, 3, 9> Hh = Eigen::Matrix<double, 3, 9>::Zero();
    Hh.leftCols<3>() = Eigen::Matrix3d::Identity();
    const Mat3 S = Hh * P_ca_ * Hh.transpose() + R;
    Mat3 Sinv;
    if (!inv3(S, &Sinv)) {
      return 1e9;
    }
    const cuas::Vec3 y = z - x_p;
    const double nis = y.dot(Sinv * y);
    const Eigen::Matrix<double, 9, 3> K = P_ca_ * Hh.transpose() * Sinv;
    x_ca_ += K * y;
    joseph_p(&P_ca_, K, Hh, R);
    return nis;
  }
  Eigen::Matrix<double, 3, 7> Hh = Eigen::Matrix<double, 3, 7>::Zero();
  Hh(0, 0) = 1.0;
  Hh(1, 1) = 1.0;
  Hh(2, 5) = 1.0;
  x_p = cuas::Vec3(x_ct_(0), x_ct_(1), x_ct_(5));
  const Mat3 S = Hh * P_ct_ * Hh.transpose() + R;
  Mat3 Sinv;
  if (!inv3(S, &Sinv)) {
    return 1e9;
  }
  const cuas::Vec3 y = z - x_p;
  const double nis = y.dot(Sinv * y);
  const Eigen::Matrix<double, 7, 3> K = P_ct_ * Hh.transpose() * Sinv;
  x_ct_ += K * y;
  joseph_p(&P_ct_, K, Hh, R);
  return nis;
}

double ImmEkf::update_one_pv(int model, const cuas::Vec3& z_p, const cuas::Vec3& z_v, double sigma_p,
                             double sigma_v) {
  const double nis_p = update_one_p(model, z_p, sigma_p);
  // Sequential velocity update on the same model (independent R).
  const double rv = std::max(0.25, sigma_v * sigma_v);
  Mat3 R = Mat3::Identity() * rv;
  if (model == 0) {
    Eigen::Matrix<double, 3, 6> Hh = Eigen::Matrix<double, 3, 6>::Zero();
    Hh.rightCols<3>() = Eigen::Matrix3d::Identity();
    const Mat3 S = Hh * P_cv_ * Hh.transpose() + R;
    Mat3 Sinv;
    if (!inv3(S, &Sinv)) {
      return nis_p;
    }
    const cuas::Vec3 y = z_v - x_cv_.tail<3>();
    const Eigen::Matrix<double, 6, 3> K = P_cv_ * Hh.transpose() * Sinv;
    x_cv_ += K * y;
    joseph_p(&P_cv_, K, Hh, R);
    return nis_p + y.dot(Sinv * y);
  }
  if (model == 1) {
    Eigen::Matrix<double, 3, 9> Hh = Eigen::Matrix<double, 3, 9>::Zero();
    Hh.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
    const Mat3 S = Hh * P_ca_ * Hh.transpose() + R;
    Mat3 Sinv;
    if (!inv3(S, &Sinv)) {
      return nis_p;
    }
    const cuas::Vec3 y = z_v - x_ca_.segment<3>(3);
    const Eigen::Matrix<double, 9, 3> K = P_ca_ * Hh.transpose() * Sinv;
    x_ca_ += K * y;
    joseph_p(&P_ca_, K, Hh, R);
    return nis_p + y.dot(Sinv * y);
  }
  Eigen::Matrix<double, 3, 7> Hh = Eigen::Matrix<double, 3, 7>::Zero();
  Hh(0, 2) = 1.0;
  Hh(1, 3) = 1.0;
  Hh(2, 6) = 1.0;
  const Mat3 S = Hh * P_ct_ * Hh.transpose() + R;
  Mat3 Sinv;
  if (!inv3(S, &Sinv)) {
    return nis_p;
  }
  const cuas::Vec3 x_v(x_ct_(2), x_ct_(3), x_ct_(6));
  const cuas::Vec3 y = z_v - x_v;
  const Eigen::Matrix<double, 7, 3> K = P_ct_ * Hh.transpose() * Sinv;
  x_ct_ += K * y;
  joseph_p(&P_ct_, K, Hh, R);
  return nis_p + y.dot(Sinv * y);
}

bool ImmEkf::update_p(const cuas::Vec3& z, double sigma_m, double t_now_s) {
  if (!init_) {
    init(z, cuas::Vec3::Zero(), t_now_s, sigma_m);
    return true;
  }
  predict(t_now_s);
  const double n0 = update_one_p(0, z, sigma_m);
  const double n1 = update_one_p(1, z, sigma_m);
  const double n2 = update_one_p(2, z, sigma_m);
  const double L[3] = {gauss_like(n0, 3), gauss_like(n1, 3), gauss_like(n2, 3)};
  double s = 0.0;
  for (int i = 0; i < 3; ++i) {
    mu_[static_cast<size_t>(i)] *= L[i];
    s += mu_[static_cast<size_t>(i)];
  }
  s = std::max(s, 1e-18);
  for (double& m : mu_) {
    m /= s;
  }
  last_.nis = mu_[0] * n0 + mu_[1] * n1 + mu_[2] * n2;
  combine();
  return last_.nis < 50.0;
}

bool ImmEkf::update_pv(const cuas::Vec3& z_p, const cuas::Vec3& z_v, double sigma_p, double sigma_v,
                       double t_now_s) {
  if (!init_) {
    init(z_p, z_v, t_now_s, sigma_p);
    return true;
  }
  predict(t_now_s);
  const double n0 = update_one_pv(0, z_p, z_v, sigma_p, sigma_v);
  const double n1 = update_one_pv(1, z_p, z_v, sigma_p, sigma_v);
  const double n2 = update_one_pv(2, z_p, z_v, sigma_p, sigma_v);
  const double L[3] = {gauss_like(n0, 6), gauss_like(n1, 6), gauss_like(n2, 6)};
  double s = 0.0;
  for (int i = 0; i < 3; ++i) {
    mu_[static_cast<size_t>(i)] *= L[i];
    s += mu_[static_cast<size_t>(i)];
  }
  s = std::max(s, 1e-18);
  for (double& m : mu_) {
    m /= s;
  }
  last_.nis = mu_[0] * n0 + mu_[1] * n1 + mu_[2] * n2;
  combine();
  return last_.nis < 80.0;
}

void ImmEkf::combine() {
  const cuas::Vec6 x0 = x_cv_;
  const cuas::Vec6 x1 = pv_from_ca(x_ca_);
  const cuas::Vec6 x2 = pv_from_ct(x_ct_);
  cuas::Vec6 x = mu_[0] * x0 + mu_[1] * x1 + mu_[2] * x2;
  cuas::Mat6 P = mu_[0] * (P_cv_ + (x0 - x) * (x0 - x).transpose()) +
                 mu_[1] * (Ppv_from_ca(P_ca_) + (x1 - x) * (x1 - x).transpose()) +
                 mu_[2] * (Ppv_from_ct(P_ct_) + (x2 - x) * (x2 - x).transpose());
  last_.state.p = {x(0), x(1), x(2)};
  last_.state.v = {x(3), x(4), x(5)};
  last_.state.a = {x_ca_(6), x_ca_(7), x_ca_(8)};
  last_.state.accel_valid = mu_[1] > 0.25;
  last_.P = P;
  last_.mu = mu_;
  last_.valid = init_ && cuas::is_finite(last_.state) && cuas::covariance_usable(P);
}

ImmOutput ImmEkf::output() const { return last_; }

}  // namespace cuas_ground
