#include "cuas_core/fusion.hpp"

#include "cuas_core/handoff.hpp"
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

bool spd_inverse6(const Mat6& A, Mat6* Ainv) {
  Eigen::LDLT<Mat6> ldlt(A);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  *Ainv = ldlt.solve(Mat6::Identity());
  return Ainv->allFinite();
}

bool spd_inverse2(const Eigen::Matrix2d& A, Eigen::Matrix2d* Ainv) {
  Eigen::LDLT<Eigen::Matrix2d> ldlt(A);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  *Ainv = ldlt.solve(Eigen::Matrix2d::Identity());
  return Ainv->allFinite();
}

void symmetrize(Mat6* P) { *P = 0.5 * (*P + P->transpose()); }

double logdet_spd(const Mat6& P) {
  Eigen::LDLT<Mat6> ldlt(P);
  if (ldlt.info() != Eigen::Success) {
    return 1e300;
  }
  const auto d = ldlt.vectorD();
  if (d.minCoeff() <= 0.0) {
    return 1e300;
  }
  return d.array().log().sum();
}

bool terminalish(Mode mode) {
  return mode == Mode::Terminal || mode == Mode::EngageWindow || mode == Mode::CoastSeeker ||
         mode == Mode::Reacquire;
}

}  // namespace

void FusionFilter::reset() {
  track_id_ = 0;
  have_uplink_ = false;
  have_state_ = false;
  have_seeker_ = false;
  last_seq_ = 0;
  last_imf_seq_ = 0;
  last_uplink_receive_s_ = -1e9;
  last_uplink_ = {};
  last_seeker_ = {};
  x_ = {};
  P_ = Mat6::Identity();
  t_state_s_ = 0.0;
  have_imf_mem_ = false;
  t_imf_mem_s_ = -1e9;
  last_nis_seeker_ = 0.0;
  last_nis_uplink_ = 0.0;
  nis_fail_count_ = 0;
  last_method_ = FusionMethod::None;
  seeker_gated_ = false;
  seeker_updated_ = false;
  have_seeker_info_ = false;
}

void FusionFilter::set_designation(const Designation& d) {
  track_id_ = d.track_id;
  x_ = d.last_state;
  P_ = covariance_usable(d.covariance) ? d.covariance : Mat6::Identity();
  t_state_s_ = d.designated_at_s;
  have_state_ = true;
  have_uplink_ = false;
  last_seq_ = 0;
  last_imf_seq_ = 0;
  have_imf_mem_ = false;
  t_imf_mem_s_ = -1e9;
  nis_fail_count_ = 0;
  last_method_ = FusionMethod::None;
  have_seeker_info_ = false;
}

bool FusionFilter::ingest_uplink(TrackUpdate u, double t_receive_s) {
  if (track_id_ == 0 || u.track_id != track_id_) {
    return false;
  }
  stamp_handoff_rx(&u, t_receive_s);
  if (handoff_drop_reason(u, t_receive_s, last_seq_, have_uplink_) != HandoffDrop::None) {
    return false;
  }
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
  if (!spd_inverse6(P_prev, &Y0) || !spd_inverse6(P_new, &Y1)) {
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

bool FusionFilter::covariance_intersection(const Vec6& xa, const Mat6& Pa, const Vec6& xb,
                                           const Mat6& Pb, Vec6* xc, Mat6* Pc) {
  Mat6 Ya, Yb;
  if (!spd_inverse6(Pa, &Ya) || !spd_inverse6(Pb, &Yb)) {
    return false;
  }
  double best_w = 0.5;
  Mat6 best_P;
  if (!spd_inverse6(0.5 * Ya + 0.5 * Yb, &best_P)) {
    return false;
  }
  double best_ld = logdet_spd(best_P);
  for (int i = 1; i <= 19; ++i) {
    const double w = 0.05 * static_cast<double>(i);
    Mat6 Ptry;
    if (!spd_inverse6(w * Ya + (1.0 - w) * Yb, &Ptry)) {
      continue;
    }
    const double ld = logdet_spd(Ptry);
    if (ld + 1e-12 < best_ld) {
      best_ld = ld;
      best_w = w;
      best_P = Ptry;
    }
  }
  if (best_ld >= 1e299) {
    return false;
  }
  const Mat6 Y = best_w * Ya + (1.0 - best_w) * Yb;
  *Pc = best_P;
  *xc = (*Pc) * (best_w * Ya * xa + (1.0 - best_w) * Yb * xb);
  (void)Y;
  return xc->allFinite() && Pc->allFinite();
}

double FusionFilter::nis2(const Eigen::Matrix<double, 2, 1>& nu, const Eigen::Matrix2d& S) {
  Eigen::Matrix2d Sinv;
  if (!spd_inverse2(S, &Sinv)) {
    return 1e9;
  }
  return nu.dot(Sinv * nu);
}

FusionFilter::UplinkApply FusionFilter::apply_uplink(const KinematicState& up, const Mat6& Pu_in,
                                                     Mode mode) {
  Mat6 Pu = Pu_in;
  if (terminalish(mode) && cfg_.uplink_inflate_terminal > 1.0) {
    Pu.block<3, 3>(0, 0) *= cfg_.uplink_inflate_terminal;
    Pu.block<3, 3>(3, 3) *= std::sqrt(cfg_.uplink_inflate_terminal);
  }
  const Vec6 xu = to_vec(up);
  if (!have_state_) {
    from_vec(xu, &x_);
    P_ = Pu;
    have_state_ = true;
    x_imf_prev_ = xu;
    P_imf_prev_ = Pu;
    have_imf_mem_ = true;
    return UplinkApply::Reset;
  }

  const bool mem_fresh = have_imf_mem_ && (t_state_s_ - t_imf_mem_s_) <= cfg_.imf_mem_max_s;
  Vec6 y_eq;
  Mat6 Y_eq;
  if (mem_fresh && imf_equivalent(x_imf_prev_, P_imf_prev_, xu, Pu, &y_eq, &Y_eq)) {
    Mat6 Yloc;
    if (spd_inverse6(P_, &Yloc)) {
      const Mat6 Y = Yloc + Y_eq;
      Mat6 Pnew;
      if (spd_inverse6(Y, &Pnew)) {
        const Vec6 xhat = Pnew * (Yloc * to_vec(x_) + y_eq);
        from_vec(xhat, &x_);
        x_.a = up.a;
        x_.accel_valid = up.accel_valid;
        P_ = Pnew;
        symmetrize(&P_);
        x_imf_prev_ = xu;
        P_imf_prev_ = Pu;
        have_imf_mem_ = true;
        return UplinkApply::Imf;
      }
    }
  }

  // Keep seeker information when IMF memory is stale/invalid.
  const bool keep_local = have_seeker_info_ || terminalish(mode);
  Vec6 xc;
  Mat6 Pc;
  if (keep_local && covariance_intersection(to_vec(x_), P_, xu, Pu, &xc, &Pc)) {
    from_vec(xc, &x_);
    x_.a = up.a;
    x_.accel_valid = up.accel_valid;
    P_ = Pc;
    symmetrize(&P_);
    x_imf_prev_ = xu;
    P_imf_prev_ = Pu;
    have_imf_mem_ = true;
    return UplinkApply::Ci;
  }

  x_ = up;
  P_ = Pu;
  x_imf_prev_ = xu;
  P_imf_prev_ = Pu;
  have_imf_mem_ = true;
  have_state_ = true;
  return UplinkApply::Reset;
}

bool FusionFilter::apply_seeker_angles(const SeekerMeasurement& s, const Ownship& own) {
  if (!std::isfinite(s.az_rad) || !std::isfinite(s.el_rad) || !std::isfinite(s.quality)) {
    ++nis_fail_count_;
    seeker_gated_ = true;
    last_nis_seeker_ = 1e9;
    return false;
  }
  const Vec3 r = x_.p - own.state.p;
  if (r.norm() < 1.0) {
    return false;
  }
  double az = 0, el = 0;
  az_el_from_los(r, az, el);
  Eigen::Matrix<double, 2, 1> z, h, nu;
  z << s.az_rad, s.el_rad;
  h << az, el;
  nu(0) = wrap_pi(z(0) - h(0));
  nu(1) = z(1) - h(1);
  const auto H = azel_jacobian(r);
  const double sig_det =
      std::max(cfg_.sigma_azel_min_rad, 0.02 * (1.0 - std::clamp(s.quality, 0.0, 1.0)));
  const double sig = std::hypot(sig_det, cfg_.sigma_att_rad);
  Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * (sig * sig);
  const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
  const double nis = nis2(nu, S);
  last_nis_seeker_ = nis;

  const double ang = std::hypot(nu(0), nu(1));
  const double s00 = std::max(S(0, 0), 1e-12);
  const double ang_cap = std::max(cfg_.gate_angle_max_rad, 3.0 * std::sqrt(s00));
  const double gate = nis_fail_count_ > 0 ? cfg_.nis_azel_hold : cfg_.nis_azel_lock;
  if (!(std::isfinite(nis)) || nis > gate || ang > ang_cap) {
    ++nis_fail_count_;
    seeker_gated_ = true;
    return false;
  }
  nis_fail_count_ = 0;
  seeker_gated_ = false;

  Eigen::Matrix2d Sinv;
  if (!spd_inverse2(S, &Sinv)) {
    seeker_gated_ = true;
    return false;
  }
  const Eigen::Matrix<double, 6, 2> K = P_ * H.transpose() * Sinv;
  const Vec6 xhat = to_vec(x_) + K * nu;
  from_vec(xhat, &x_);
  const Mat6 I = Mat6::Identity();
  const Mat6 KH = K * H;
  P_ = (I - KH) * P_ * (I - KH).transpose() + K * R * K.transpose();
  symmetrize(&P_);

  // Range channel stays the uplink: restore |r| after the angle update.
  const double Rmag = r.norm();
  const Vec3 dir = x_.p - own.state.p;
  if (dir.norm() > 1e-6) {
    x_.p = own.state.p + dir.normalized() * Rmag;
  }
  seeker_updated_ = true;
  have_seeker_info_ = true;
  return true;
}

void FusionFilter::score(FusionOutput* out, const Ownship& /*own*/, Mode /*mode*/) const {
  out->nis_seeker = last_nis_seeker_;
  out->nis_uplink = last_nis_uplink_;
  out->method = last_method_;
  out->seeker_gated = seeker_gated_;

  if (!have_state_ || !is_finite(x_) || !covariance_usable(P_)) {
    out->valid = false;
    out->quality = 0.0;
    out->quality_ok = false;
    return;
  }

  const double pos_var = std::max(0.0, (P_(0, 0) + P_(1, 1) + P_(2, 2)) / 3.0);
  const double pos_sig = std::sqrt(pos_var);
  double q_p = 1.0;
  if (pos_sig > cfg_.pos_sigma_max_m) {
    q_p = 0.0;
  } else if (pos_sig < cfg_.pos_sigma_min_m) {
    q_p = 0.25;  // overconfident P
  } else if (pos_sig > 40.0) {
    q_p = std::clamp(1.0 - (pos_sig - 40.0) / (cfg_.pos_sigma_max_m - 40.0), 0.0, 1.0);
  }

  double q_nis = 0.75;
  if (seeker_updated_) {
    q_nis = std::clamp(std::exp(-0.5 * last_nis_seeker_ / 5.991), 0.0, 1.0);
  } else if (seeker_gated_) {
    q_nis = 0.35;
  }

  const double spd = x_.v.norm();
  const double spd_cap = cfg_.v_hostile_max_mps * cfg_.v_hostile_margin;
  const bool spd_ok = std::isfinite(spd) && spd <= spd_cap;
  double q_spd = spd_ok ? 1.0 : 0.0;

  out->quality = std::clamp(0.45 * q_p + 0.40 * q_nis + 0.15 * q_spd, 0.0, 1.0);
  const bool p_ok = pos_sig <= cfg_.pos_sigma_max_m && covariance_usable(P_);
  out->quality_ok = out->quality >= cfg_.quality_min && spd_ok && p_ok &&
                    nis_fail_count_ < cfg_.nis_consec_fail;
  // Coastable state stays valid for PN; fire/terminal is quality_ok (fail-closed).
  out->valid = p_ok && spd_ok && is_finite(x_);
  if (!out->valid) {
    out->quality_ok = false;
    out->quality = 0.0;
  }
}

FusionOutput FusionFilter::update(double t_now, const Ownship& own, Mode mode) {
  FusionOutput out;
  out.track_id = track_id_;
  out.t_s = t_now;
  seeker_gated_ = false;
  seeker_updated_ = false;
  last_nis_seeker_ = 0.0;
  last_nis_uplink_ = 0.0;
  last_method_ = FusionMethod::None;

  KinematicState up;
  Mat6 Pu = Mat6::Identity();
  bool up_ok = false;
  if (have_uplink_) {
    const double dt = t_now - last_uplink_.t_valid_s;
    up = cv_predict(last_uplink_.state, dt);
    Pu = covariance_usable(last_uplink_.covariance) ? last_uplink_.covariance : Mat6::Identity();
    inflate_process_noise(Pu, std::max(dt, 0.0), cfg_.q_acc);
    up_ok = is_finite(up);
  }

  if (have_state_ && t_now > t_state_s_) {
    x_ = cv_predict(x_, t_now - t_state_s_);
    inflate_process_noise(P_, t_now - t_state_s_, cfg_.q_acc);
    symmetrize(&P_);
    t_state_s_ = t_now;
    last_method_ = FusionMethod::Coast;
  }

  const bool new_packet = up_ok && last_seq_ != last_imf_seq_;
  const bool decorr_ok = !have_imf_mem_ || (t_now - t_imf_mem_s_) >= cfg_.decorr_s;
  if (new_packet && decorr_ok) {
    if (have_state_) {
      const Vec3 dp = up.p - x_.p;
      const Mat3 Sp = P_.block<3, 3>(0, 0) + Pu.block<3, 3>(0, 0);
      Eigen::LDLT<Mat3> ldlt(Sp);
      if (ldlt.info() == Eigen::Success && ldlt.vectorD().minCoeff() > 1e-12) {
        last_nis_uplink_ = dp.dot(ldlt.solve(dp));
      }
    }
    const auto how = apply_uplink(up, Pu, mode);
    t_state_s_ = t_now;
    t_imf_mem_s_ = t_now;
    last_imf_seq_ = last_seq_;
    have_state_ = true;
    if (how == UplinkApply::Imf) {
      last_method_ = FusionMethod::Imf;
    } else if (how == UplinkApply::Ci) {
      last_method_ = FusionMethod::Ci;
    } else {
      last_method_ = FusionMethod::Imf;
    }
    out.source = FusedSource::Uplink;
  } else if (!have_state_) {
    out.valid = false;
    out.source = FusedSource::None;
    out.method = FusionMethod::None;
    out.quality_ok = false;
    return out;
  } else {
    out.source = FusedSource::Uplink;
    if (last_method_ == FusionMethod::None) {
      last_method_ = FusionMethod::Coast;
    }
  }

  const bool sk_ok = have_seeker_ && own.valid && (t_now - last_seeker_.t_s) < cfg_.seeker_stale_s;
  if (sk_ok) {
    if (apply_seeker_angles(last_seeker_, own)) {
      out.source = FusedSource::Fused;
    }
  }

  have_state_ = true;
  out.state = x_;
  out.covariance = P_;
  score(&out, own, mode);

  if (own.valid && out.valid) {
    const Vec3 rr = x_.p - own.state.p;
    const Vec3 vr = x_.v - own.state.v;
    out.range_m = rr.norm();
    const auto lead = solve_lead_intercept(own.state.p, x_.p, x_.v);
    out.intercept_feasible = lead.feasible;
    out.intercept_ned = lead.intercept_ned;
    out.t_go_s = lead.feasible ? lead.t_go_s
                               : time_to_go(rr, vr, std::max(own.state.v.norm(), kInterceptorCruiseMps));
    out.predicted_miss_m = predicted_miss(rr, vr, std::min(out.t_go_s, 30.0));
  }
  return out;
}

}  // namespace cuas
