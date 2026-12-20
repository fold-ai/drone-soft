#include "cuas_core/fusion.hpp"

#include "cuas_core/kinematics.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace cuas {
namespace {

Vec6 to_vec(const KinematicState& s) {
  Vec6 x;
  x << s.p.x(), s.p.y(), s.p.z(), s.v.x(), s.v.y(), s.v.z();
  return x;
}

void from_vec(const Vec6& x, KinematicState* s) {
  s->p = {x(0), x(1), x(2)};
  s->v = {x(3), x(4), x(5)};
}

Eigen::Matrix<double, 2, 6> azel_jacobian(const Vec3& r) {
  Eigen::Matrix<double, 2, 6> H = Eigen::Matrix<double, 2, 6>::Zero();
  const double xn = r.x();
  const double ye = r.y();
  const double zd = r.z();
  const double h2 = xn * xn + ye * ye;
  const double h = std::sqrt(std::max(h2, 1e-12));
  const double r2 = h2 + zd * zd;
  H(0, 0) = -ye / std::max(h2, 1e-12);
  H(0, 1) = xn / std::max(h2, 1e-12);
  H(1, 0) = xn * zd / std::max(h * r2, 1e-12);
  H(1, 1) = ye * zd / std::max(h * r2, 1e-12);
  H(1, 2) = -h / std::max(r2, 1e-12);
  return H;
}

bool spd_inverse(const Mat6& A, Mat6* Ainv) {
  Eigen::LDLT<Mat6> ldlt(A);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  *Ainv = ldlt.solve(Mat6::Identity());
  return Ainv->allFinite();
}

}  // namespace

void FusionFilter::reset() {
  track_id_ = 0;
  have_uplink_ = false;
  have_state_ = false;
  have_seeker_ = false;
  last_seq_ = 0;
  last_uplink_receive_s_ = -1e9;
  last_uplink_ = {};
  last_seeker_ = {};
  x_ = {};
  P_ = Mat6::Identity();
  t_state_s_ = 0.0;
  have_imf_mem_ = false;
}

void FusionFilter::set_designation(const Designation& d) {
  track_id_ = d.track_id;
  x_ = d.last_state;
  P_ = d.covariance;
  t_state_s_ = d.designated_at_s;
  have_state_ = true;
  have_uplink_ = false;
  last_seq_ = 0;
  have_imf_mem_ = false;
}

bool FusionFilter::ingest_uplink(TrackUpdate u, double t_receive_s) {
  if (track_id_ == 0 || u.track_id != track_id_) {
    return false;
  }
  if (have_uplink_ && u.seq < last_seq_) {
    return false;
  }
  u.t_receive_s = t_receive_s;
  const double dt = t_receive_s - u.t_sent_s;
  u.uplink_latency_ns = dt > 0.0 ? static_cast<uint64_t>(dt * 1e9) : 0;
  last_uplink_ = u;
  last_seq_ = u.seq;
  have_uplink_ = true;
  last_uplink_receive_s_ = t_receive_s;
  return true;
}

void FusionFilter::ingest_seeker(const SeekerMeasurement& s) {
  last_seeker_ = s;
  // Architecture: fusion ignores mismatched associated_track_id.
  have_seeker_ = (s.locked || s.associated) && s.associated_track_id == track_id_ &&
                 track_id_ != 0 && !s.ambiguous;
}

bool FusionFilter::uplink_fresh(double t_now, double stale_s) const {
  if (!have_uplink_) {
    return false;
  }
  if (last_uplink_.quality == TrackQuality::Lost) {
    return false;
  }
  return (t_now - last_uplink_receive_s_) <= stale_s;
}

Mat6 FusionFilter::naive_independent_fuse(const Mat6& P_local, const Mat6& P_uplink) {
  const Mat6 S = P_local + P_uplink;
  const Mat6 K = P_local * S.inverse();
  return (Mat6::Identity() - K) * P_local;
}

bool FusionFilter::imf_equivalent(const Vec6& x_prev, const Mat6& P_prev, const Vec6& x_new,
                                  const Mat6& P_new, Vec6* y_eq, Mat6* Y_eq) {
  Mat6 Y0, Y1;
  if (!spd_inverse(P_prev, &Y0) || !spd_inverse(P_new, &Y1)) {
    return false;
  }
  *Y_eq = Y1 - Y0;
  *y_eq = Y1 * x_new - Y0 * x_prev;
  Eigen::SelfAdjointEigenSolver<Mat6> es(*Y_eq);
  if (es.info() != Eigen::Success) {
    return false;
  }
  return es.eigenvalues().minCoeff() > 1e-9;
}

void FusionFilter::apply_uplink_imf(const KinematicState& up, const Mat6& Pu) {
  const Vec6 xu = to_vec(up);
  if (!have_state_) {
    from_vec(xu, &x_);
    P_ = Pu;
    have_state_ = true;
    x_imf_prev_ = xu;
    P_imf_prev_ = Pu;
    have_imf_mem_ = true;
    return;
  }
  Vec6 y_eq;
  Mat6 Y_eq;
  if (have_imf_mem_ && imf_equivalent(x_imf_prev_, P_imf_prev_, xu, Pu, &y_eq, &Y_eq)) {
    Mat6 Yloc;
    if (spd_inverse(P_, &Yloc)) {
      const Mat6 Y = Yloc + Y_eq;
      Mat6 Pnew;
      if (spd_inverse(Y, &Pnew)) {
        const Vec6 xhat = Pnew * (Yloc * to_vec(x_) + y_eq);
        from_vec(xhat, &x_);
        x_.a = up.a;
        x_.accel_valid = up.accel_valid;
        P_ = Pnew;
        x_imf_prev_ = xu;
        P_imf_prev_ = Pu;
        have_imf_mem_ = true;
        return;
      }
    }
  }
  // Correlated-prior reset (no double-count): take the predicted uplink, keep P_u.
  x_ = up;
  P_ = Pu;
  x_imf_prev_ = xu;
  P_imf_prev_ = Pu;
  have_imf_mem_ = true;
  have_state_ = true;
}

void FusionFilter::apply_seeker_angles(const SeekerMeasurement& s, const Ownship& own) {
  const Vec3 r = x_.p - own.state.p;
  if (r.norm() < 1.0) {
    return;
  }
  double az = 0, el = 0;
  az_el_from_los(r, az, el);
  Eigen::Matrix<double, 2, 1> z, h, nu;
  z << s.az_rad, s.el_rad;
  h << az, el;
  nu = z - h;
  constexpr double kPi = 3.14159265358979323846;
  while (nu(0) > kPi) {
    nu(0) -= 2 * kPi;
  }
  while (nu(0) < -kPi) {
    nu(0) += 2 * kPi;
  }
  const auto H = azel_jacobian(r);
  const double sig = std::max(0.003, 0.02 * (1.0 - std::clamp(s.quality, 0.0, 1.0)));
  Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * (sig * sig);
  const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
  const Eigen::Matrix<double, 6, 2> K = P_ * H.transpose() * S.inverse();
  const Vec6 xhat = to_vec(x_) + K * nu;
  from_vec(xhat, &x_);
  P_ = (Mat6::Identity() - K * H) * P_;
  // Range stays uplink: rescale position onto the new LOS at current range.
  const double Rmag = r.norm();
  const Vec3 los = los_from_az_el(s.az_rad, s.el_rad);
  x_.p = own.state.p + los * Rmag;
}

FusionOutput FusionFilter::update(double t_now, const Ownship& own) {
  FusionOutput out;
  out.track_id = track_id_;
  out.t_s = t_now;

  KinematicState up;
  Mat6 Pu = Mat6::Identity();
  bool up_ok = false;
  if (have_uplink_) {
    const double dt = t_now - last_uplink_.t_valid_s;
    up = cv_predict(last_uplink_.state, dt);
    Pu = last_uplink_.covariance;
    inflate_process_noise(Pu, std::max(dt, 0.0));
    up_ok = is_finite(up);
  }

  if (have_state_ && t_now > t_state_s_) {
    x_ = cv_predict(x_, t_now - t_state_s_);
    inflate_process_noise(P_, t_now - t_state_s_);
    t_state_s_ = t_now;
  }

  if (up_ok) {
    apply_uplink_imf(up, Pu);
    t_state_s_ = t_now;
    out.source = FusedSource::Uplink;
  } else if (!have_state_) {
    out.valid = false;
    out.source = FusedSource::None;
    return out;
  } else {
    out.source = FusedSource::Uplink;
  }

  const bool sk_ok = have_seeker_ && own.valid && (t_now - last_seeker_.t_s) < 0.25;
  if (sk_ok) {
    apply_seeker_angles(last_seeker_, own);
    out.source = FusedSource::Fused;
  }

  have_state_ = true;
  out.state = x_;
  out.covariance = P_;
  out.valid = true;

  if (own.valid) {
    const Vec3 rr = x_.p - own.state.p;
    const Vec3 vr = x_.v - own.state.v;
    out.range_m = rr.norm();
    const auto lead = solve_lead_intercept(own.state.p, x_.p, x_.v);
    out.intercept_feasible = lead.feasible;
    out.intercept_ned = lead.intercept_ned;
    out.t_go_s = lead.feasible ? lead.t_go_s : time_to_go(rr, vr, std::max(own.state.v.norm(), kInterceptorCruiseMps));
    out.predicted_miss_m = predicted_miss(rr, vr, std::min(out.t_go_s, 30.0));
  }
  return out;
}

}  // namespace cuas
