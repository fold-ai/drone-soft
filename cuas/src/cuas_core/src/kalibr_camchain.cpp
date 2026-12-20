#include "cuas_core/kalibr_camchain.hpp"

#include "cuas_core/kinematics.hpp"

#include <Eigen/Geometry>

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace cuas {
namespace {

constexpr double kDeg = 0.017453292519943295;

Vec3 rotate_ned_to_body(const Ownship& own, const Vec3& v_ned) {
  const double n2 = own.qw * own.qw + own.qx * own.qx + own.qy * own.qy + own.qz * own.qz;
  const bool identity = std::abs(own.qw - 1.0) < 1e-6 && std::abs(own.qx) < 1e-6 &&
                        std::abs(own.qy) < 1e-6 && std::abs(own.qz) < 1e-6;
  if (n2 >= 0.25 && !identity) {
    Eigen::Quaterniond q(own.qw, own.qx, own.qy, own.qz);
    q.normalize();
    return q.conjugate() * v_ned;
  }
  const double c = std::cos(own.yaw_rad);
  const double s = std::sin(own.yaw_rad);
  return {c * v_ned.x() + s * v_ned.y(), -s * v_ned.x() + c * v_ned.y(), v_ned.z()};
}

Vec3 rotate_body_to_ned(const Ownship& own, const Vec3& v_body) {
  const double n2 = own.qw * own.qw + own.qx * own.qx + own.qy * own.qy + own.qz * own.qz;
  const bool identity = std::abs(own.qw - 1.0) < 1e-6 && std::abs(own.qx) < 1e-6 &&
                        std::abs(own.qy) < 1e-6 && std::abs(own.qz) < 1e-6;
  if (n2 >= 0.25 && !identity) {
    Eigen::Quaterniond q(own.qw, own.qx, own.qy, own.qz);
    q.normalize();
    return q * v_body;
  }
  const double c = std::cos(own.yaw_rad);
  const double s = std::sin(own.yaw_rad);
  return {c * v_body.x() - s * v_body.y(), s * v_body.x() + c * v_body.y(), v_body.z()};
}

std::string strip_comment(const std::string& line) {
  bool in_q = false;
  for (size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '\'' || c == '"') {
      in_q = !in_q;
    }
    if (!in_q && c == '#') {
      return line.substr(0, i);
    }
  }
  return line;
}

std::string trim(const std::string& s) {
  size_t a = 0;
  while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) {
    ++a;
  }
  size_t b = s.size();
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {
    --b;
  }
  return s.substr(a, b - a);
}

std::optional<double> parse_num(const std::string& raw) {
  const std::string s = trim(raw);
  if (s.empty()) {
    return std::nullopt;
  }
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (end == s.c_str()) {
    return std::nullopt;
  }
  return v;
}

std::vector<double> parse_bracket_list(const std::string& s) {
  std::vector<double> out;
  const auto l = s.find('[');
  const auto r = s.rfind(']');
  if (l == std::string::npos || r == std::string::npos || r <= l) {
    return out;
  }
  std::stringstream ss(s.substr(l + 1, r - l - 1));
  std::string tok;
  while (std::getline(ss, tok, ',')) {
    if (auto v = parse_num(tok)) {
      out.push_back(*v);
    }
  }
  return out;
}

bool parse_bool(const std::string& s, bool* out) {
  const std::string t = trim(s);
  if (t == "true" || t == "True" || t == "yes") {
    *out = true;
    return true;
  }
  if (t == "false" || t == "False" || t == "no") {
    *out = false;
    return true;
  }
  return false;
}

}  // namespace

KalibrCamchain sil_placeholder_camchain() {
  KalibrCamchain c;
  c.T_cam_imu = sil_T_cam_imu();
  c.timeshift_cam_imu = 0.0;
  c.measured = false;
  c.source = "sil_placeholder";
  c.reason = "no camera on this host; cannot run kalibr_calibrate_imu_camera";
  c.sigma_radar_rad = 0.5 * kDeg;
  c.sigma_yaw_rad = 0.2 * kDeg;
  c.sigma_extrinsics_rad = 0.3 * kDeg;
  c.k_sigma = 3.0;
  c.loaded_from_file = false;
  return c;
}

KalibrCamchain identity_camchain() {
  KalibrCamchain c = sil_placeholder_camchain();
  c.T_cam_imu = Eigen::Matrix4d::Identity();
  c.source = "identity_wrong_frame";
  c.reason = "optical=FRD; forward target is not on the optical axis";
  return c;
}

CameraModel camera_from_camchain(const KalibrCamchain& chain) {
  CameraModel cam;
  cam.width = chain.width > 0 ? chain.width : 640;
  cam.height = chain.height > 0 ? chain.height : 480;
  cam.fx = chain.intrinsics[0];
  cam.fy = chain.intrinsics[1];
  cam.cx = chain.intrinsics[2];
  cam.cy = chain.intrinsics[3];
  if (!(cam.fx > 1.0) || !(cam.fy > 1.0)) {
    return CameraModel::from_fov(cam.width, cam.height, 1.745, 1.22);
  }
  return cam;
}

Vec3 ned_to_imu(const Ownship& own, const Vec3& p_ned) { return rotate_ned_to_body(own, p_ned); }

Vec3 imu_to_ned(const Ownship& own, const Vec3& p_imu) { return rotate_body_to_ned(own, p_imu); }

Vec3 imu_to_cam(const KalibrCamchain& chain, const Vec3& p_imu) {
  return chain.R_cam_imu() * p_imu + chain.t_cam_imu();
}

Vec3 cam_to_imu(const KalibrCamchain& chain, const Vec3& p_cam) {
  return chain.R_cam_imu().transpose() * (p_cam - chain.t_cam_imu());
}

bool project_cam(const CameraModel& cam, const Vec3& p_cam, double& u, double& v) {
  if (p_cam.z() <= 1e-6) {
    return false;
  }
  u = cam.fx * (p_cam.x() / p_cam.z()) + cam.cx;
  v = cam.fy * (p_cam.y() / p_cam.z()) + cam.cy;
  return u >= 0.0 && v >= 0.0 && u < static_cast<double>(cam.width) &&
         v < static_cast<double>(cam.height);
}

bool project_ned_to_image(const Ownship& own, const Vec3& p_rel_ned, const KalibrCamchain& chain,
                          const CameraModel& cam, double& u, double& v) {
  const Vec3 p_imu = ned_to_imu(own, p_rel_ned);
  return project_cam(cam, imu_to_cam(chain, p_imu), u, v);
}

CueGate rss_cue_gate(const CameraModel& cam, const KalibrCamchain& chain) {
  CueGate g;
  g.sigma_radar_rad = chain.sigma_radar_rad;
  g.sigma_yaw_rad = chain.sigma_yaw_rad;
  g.sigma_extrinsics_rad = chain.sigma_extrinsics_rad;
  g.k_sigma = chain.k_sigma > 0.0 ? chain.k_sigma : 3.0;
  g.sigma_rss_rad = std::sqrt(g.sigma_radar_rad * g.sigma_radar_rad + g.sigma_yaw_rad * g.sigma_yaw_rad +
                              g.sigma_extrinsics_rad * g.sigma_extrinsics_rad);
  g.gate_rad = g.k_sigma * g.sigma_rss_rad;
  const double fx = std::max(cam.fx, 1.0);
  g.sigma_px = fx * g.sigma_rss_rad;
  g.gate_px = g.k_sigma * g.sigma_px;
  return g;
}

bool in_rss_cue_gate(double u, double v, double u_cue, double v_cue, const CueGate& gate) {
  const double du = u - u_cue;
  const double dv = v - v_cue;
  return std::hypot(du, dv) <= gate.gate_px;
}

bool project_cue_to_image(const PredLos& cue, const KalibrCamchain& chain, const CameraModel& cam,
                          double& u, double& v) {
  if (!cue.valid) {
    return false;
  }
  Ownship own;
  own.valid = true;
  own.yaw_rad = cue.yaw_rad;
  const Vec3 dir = los_from_az_el(cue.az_rad, cue.el_rad);
  if (cue.range_m > 1.0) {
    return project_ned_to_image(own, dir * cue.range_m, chain, cam, u, v);
  }
  // Direction-only: skip lever arm (range unknown).
  const Vec3 p_cam = chain.R_cam_imu() * ned_to_imu(own, dir);
  return project_cam(cam, p_cam, u, v);
}

void unproject_to_ned(const CameraModel& cam, const KalibrCamchain& chain, const Ownship& own,
                      double u, double v, double& az_ned, double& el_ned) {
  const double x = (u - cam.cx) / std::max(cam.fx, 1e-6);
  const double y = (v - cam.cy) / std::max(cam.fy, 1e-6);
  const Vec3 p_cam(x, y, 1.0);
  const Vec3 p_imu = chain.R_cam_imu().transpose() * p_cam;
  const Vec3 p_ned = imu_to_ned(own, p_imu);
  az_el_from_los(p_ned, az_ned, el_ned);
}

bool load_kalibr_camchain(const std::string& path, KalibrCamchain* out, std::string* err) {
  auto fail = [&](const char* m) {
    if (err) {
      *err = m;
    }
    return false;
  };
  if (out == nullptr) {
    return fail("null out");
  }
  std::ifstream in(path);
  if (!in) {
    return fail("cannot open YAML");
  }

  KalibrCamchain c = sil_placeholder_camchain();
  std::vector<std::string> lines;
  for (std::string raw; std::getline(in, raw);) {
    lines.push_back(strip_comment(raw));
  }

  bool have_T = false;
  int t_rows = 0;
  bool in_cam0 = false;
  bool in_sil = false;
  int cam0_indent = -1;

  auto starts_key = [](const std::string& s, const char* key) {
    return s.rfind(key, 0) == 0;
  };

  for (size_t i = 0; i < lines.size(); ++i) {
    const std::string raw = lines[i];
    int indent = 0;
    while (indent < static_cast<int>(raw.size()) &&
           (raw[static_cast<size_t>(indent)] == ' ' || raw[static_cast<size_t>(indent)] == '\t')) {
      ++indent;
    }
    const std::string line = trim(raw);
    if (line.empty()) {
      continue;
    }

    if (line == "cam0:" || starts_key(line, "cam0:")) {
      in_cam0 = true;
      in_sil = false;
      cam0_indent = indent;
      continue;
    }
    if (line == "cuas_sil:" || starts_key(line, "cuas_sil:")) {
      in_sil = true;
      in_cam0 = false;
      continue;
    }
    if (!line.empty() && indent == 0 && line.back() == ':' && line != "cam0:" && line != "cuas_sil:") {
      in_cam0 = false;
      in_sil = false;
    }
    if (in_cam0 && cam0_indent >= 0 && indent <= cam0_indent && line.back() == ':' &&
        !starts_key(line, "cam0")) {
      in_cam0 = false;
    }

    const auto colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const std::string key = trim(line.substr(0, colon));
    const std::string val = trim(line.substr(colon + 1));

    if (in_cam0) {
      if (key == "T_cam_imu") {
        t_rows = 0;
        for (size_t j = i + 1; j < lines.size() && t_rows < 4; ++j) {
          const std::string row = trim(strip_comment(lines[j]));
          if (row.empty()) {
            continue;
          }
          auto nums = parse_bracket_list(row);
          if (nums.size() != 4) {
            if (!row.empty() && row[0] != '-' && row.find(':') != std::string::npos) {
              break;
            }
            continue;
          }
          for (int k = 0; k < 4; ++k) {
            c.T_cam_imu(t_rows, k) = nums[static_cast<size_t>(k)];
          }
          ++t_rows;
        }
        have_T = t_rows == 4;
      } else if (key == "timeshift_cam_imu") {
        if (auto v = parse_num(val)) {
          c.timeshift_cam_imu = *v;
        }
      } else if (key == "intrinsics") {
        auto nums = parse_bracket_list(val.empty() ? line : val);
        if (nums.size() >= 4) {
          for (int k = 0; k < 4; ++k) {
            c.intrinsics[static_cast<size_t>(k)] = nums[static_cast<size_t>(k)];
          }
        }
      } else if (key == "distortion_coeffs") {
        c.distortion_coeffs = parse_bracket_list(val);
      } else if (key == "distortion_model" && !val.empty()) {
        c.distortion_model = val;
      } else if (key == "camera_model" && !val.empty()) {
        c.camera_model = val;
      } else if (key == "resolution") {
        auto nums = parse_bracket_list(val);
        if (nums.size() >= 2) {
          c.width = static_cast<int>(nums[0]);
          c.height = static_cast<int>(nums[1]);
        }
      } else if (key == "rostopic" && !val.empty()) {
        c.rostopic = val;
      }
    }

    if (in_sil) {
      if (key == "measured") {
        parse_bool(val, &c.measured);
      } else if (key == "source" && !val.empty()) {
        c.source = val;
      } else if (key == "reason" && !val.empty()) {
        c.reason = val;
      } else if (key == "sigma_radar_rad") {
        if (auto v = parse_num(val)) {
          c.sigma_radar_rad = *v;
        }
      } else if (key == "sigma_yaw_rad") {
        if (auto v = parse_num(val)) {
          c.sigma_yaw_rad = *v;
        }
      } else if (key == "sigma_extrinsics_rad") {
        if (auto v = parse_num(val)) {
          c.sigma_extrinsics_rad = *v;
        }
      } else if (key == "k_sigma") {
        if (auto v = parse_num(val)) {
          c.k_sigma = *v;
        }
      }
    }
  }

  if (!have_T) {
    return fail("missing cam0.T_cam_imu 4x4");
  }
  if (std::abs(c.T_cam_imu(3, 3) - 1.0) > 1e-6) {
    return fail("T_cam_imu is not homogeneous (T[3,3] != 1)");
  }
  c.loaded_from_file = true;
  *out = c;
  return true;
}

}  // namespace cuas
