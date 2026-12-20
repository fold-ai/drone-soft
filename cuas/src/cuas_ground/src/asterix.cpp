#include "cuas_ground/asterix.hpp"

#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

namespace cuas_ground {
namespace {

constexpr double kNmToM = 1852.0;
constexpr double kRhoLsbM = kNmToM / 256.0;
constexpr double kThetaLsbRad = 2.0 * std::numbers::pi / 65536.0;
constexpr double kTodLsbS = 1.0 / 128.0;
constexpr double kGsLsbMps = kNmToM / 16384.0;  // I048/200, 2^-14 NM/s
constexpr double kFtToM = 0.3048;
constexpr double kI048HLsbM = 25.0 * kFtToM;
constexpr double kI062PosLsbM = 0.5;
constexpr double kI062VelLsb = 0.25;
constexpr double kI062AltLsbM = 6.25 * kFtToM;
constexpr double kI062RocdLsbMps = (6.25 * kFtToM) / 60.0;
constexpr double kKtToMps = kNmToM / 3600.0;

void wr_u8(std::vector<uint8_t>& o, uint8_t v) { o.push_back(v); }

void wr_be16(std::vector<uint8_t>& o, uint16_t v) {
  o.push_back(static_cast<uint8_t>(v >> 8));
  o.push_back(static_cast<uint8_t>(v));
}

void wr_be24(std::vector<uint8_t>& o, uint32_t v) {
  o.push_back(static_cast<uint8_t>(v >> 16));
  o.push_back(static_cast<uint8_t>(v >> 8));
  o.push_back(static_cast<uint8_t>(v));
}

uint16_t rd_be16(const uint8_t* p) {
  return static_cast<uint16_t>((uint16_t(p[0]) << 8) | p[1]);
}

uint32_t rd_be24(const uint8_t* p) {
  return (uint32_t(p[0]) << 16) | (uint32_t(p[1]) << 8) | uint32_t(p[2]);
}

int32_t rd_be24_signed(const uint8_t* p) {
  const uint32_t u = rd_be24(p);
  if (u & 0x800000u) {
    return static_cast<int32_t>(u | 0xFF000000u);
  }
  return static_cast<int32_t>(u);
}

int16_t rd_be16_signed(const uint8_t* p) { return static_cast<int16_t>(rd_be16(p)); }

int32_t sign_extend(uint32_t v, int bits) {
  const uint32_t sign = 1u << (bits - 1);
  const uint32_t mask = (1u << bits) - 1u;
  v &= mask;
  if (v & sign) {
    return static_cast<int32_t>(v | ~mask);
  }
  return static_cast<int32_t>(v);
}

void patch_len(std::vector<uint8_t>& rec) {
  const uint16_t n = static_cast<uint16_t>(rec.size());
  rec[1] = static_cast<uint8_t>(n >> 8);
  rec[2] = static_cast<uint8_t>(n);
}

void write_fspec(std::vector<uint8_t>& o, const int* frns, int nfrn) {
  int max_frn = 0;
  for (int i = 0; i < nfrn; ++i) {
    max_frn = std::max(max_frn, frns[i]);
  }
  const int noctets = (max_frn + 6) / 7;
  for (int oct = 0; oct < noctets; ++oct) {
    uint8_t b = 0;
    for (int bit = 0; bit < 7; ++bit) {
      const int frn = oct * 7 + bit + 1;
      for (int i = 0; i < nfrn; ++i) {
        if (frns[i] == frn) {
          b |= static_cast<uint8_t>(1u << (7 - bit));
          break;
        }
      }
    }
    if (oct + 1 < noctets) {
      b |= 0x01;
    }
    o.push_back(b);
  }
}

bool parse_fspec(const uint8_t* p, size_t n, std::vector<int>* frns, size_t* used) {
  frns->clear();
  size_t i = 0;
  int base = 1;
  while (i < n) {
    const uint8_t b = p[i++];
    for (int bit = 7; bit >= 1; --bit) {
      if (b & (1u << bit)) {
        frns->push_back(base + (7 - bit));
      }
    }
    if ((b & 0x01) == 0) {
      *used = i;
      return true;
    }
    base += 7;
    if (base > 70) {
      return false;
    }
  }
  return false;
}

uint32_t tod_counts(double t_s) {
  if (!std::isfinite(t_s) || t_s < 0.0) {
    return 0;
  }
  double tod = std::fmod(t_s, 86400.0);
  if (tod < 0.0) {
    tod += 86400.0;
  }
  const double c = tod / kTodLsbS;
  return static_cast<uint32_t>(std::min(c, 86400.0 / kTodLsbS - 1.0));
}

int16_t sat_i16(double v) {
  const double r = std::round(v);
  if (r > 32767.0) {
    return 32767;
  }
  if (r < -32768.0) {
    return -32768;
  }
  return static_cast<int16_t>(r);
}

int32_t sat_i24(double v) {
  const double r = std::round(v);
  if (r > 8388607.0) {
    return 8388607;
  }
  if (r < -8388608.0) {
    return -8388608;
  }
  return static_cast<int32_t>(r);
}

bool skip_fx(const uint8_t* p, size_t n, size_t* i) {
  if (*i >= n) {
    return false;
  }
  while (*i < n) {
    const uint8_t b = p[(*i)++];
    if ((b & 0x01) == 0) {
      return true;
    }
  }
  return false;
}

bool skip_explicit(const uint8_t* p, size_t n, size_t* i) {
  if (*i >= n) {
    return false;
  }
  const uint8_t len = p[*i];
  if (len < 1 || *i + static_cast<size_t>(len) > n) {
    return false;
  }
  *i += static_cast<size_t>(len);
  return true;
}

bool skip_n(const uint8_t* p, size_t n, size_t* i, size_t k) {
  (void)p;
  if (*i + k > n) {
    return false;
  }
  *i += k;
  return true;
}

/// Compound primary (FX bitmap) then one fixed-size subfield per set bit.
bool skip_compound_fixed(const uint8_t* p, size_t n, size_t* i, size_t sub_len) {
  std::vector<int> present;
  int base = 0;
  while (*i < n) {
    const uint8_t b = p[(*i)++];
    for (int bit = 7; bit >= 1; --bit) {
      if (b & (1u << bit)) {
        present.push_back(base + (7 - bit));
      }
    }
    if ((b & 0x01) == 0) {
      break;
    }
    base += 7;
    if (base > 70) {
      return false;
    }
  }
  return skip_n(p, n, i, present.size() * sub_len);
}

/// Compound primary then per-subfield sizes (0-indexed). size -1 = FX-extended.
bool skip_compound_sizes(const uint8_t* p, size_t n, size_t* i, const int* sizes, int nsizes) {
  std::vector<int> present;
  int base = 0;
  while (*i < n) {
    const uint8_t b = p[(*i)++];
    for (int bit = 7; bit >= 1; --bit) {
      if (b & (1u << bit)) {
        present.push_back(base + (7 - bit));
      }
    }
    if ((b & 0x01) == 0) {
      break;
    }
    base += 7;
    if (base > 70) {
      return false;
    }
  }
  for (int idx : present) {
    if (idx < 0 || idx >= nsizes) {
      return false;
    }
    const int sz = sizes[idx];
    if (sz < 0) {
      if (!skip_fx(p, n, i)) {
        return false;
      }
    } else if (sz > 0) {
      if (!skip_n(p, n, i, static_cast<size_t>(sz))) {
        return false;
      }
    }
  }
  return true;
}

int32_t rd_be32_signed(const uint8_t* p) {
  const uint32_t u = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) |
                     uint32_t(p[3]);
  return static_cast<int32_t>(u);
}

void wgs84_to_ned(double lat_deg, double lon_deg, cuas::Vec3* p_ned) {
  const double dlat = (lat_deg - kDefaultSiteLatDeg) * (std::numbers::pi / 180.0);
  const double dlon = (lon_deg - kDefaultSiteLonDeg) * (std::numbers::pi / 180.0);
  const double lat0 = kDefaultSiteLatDeg * (std::numbers::pi / 180.0);
  constexpr double kRe = 6378137.0;
  p_ned->x() = dlat * kRe;
  p_ned->y() = dlon * kRe * std::cos(lat0);
}

}  // namespace

std::vector<uint8_t> concat_asterix(const std::vector<std::vector<uint8_t>>& records) {
  std::vector<uint8_t> out;
  size_t n = 0;
  for (const auto& r : records) {
    n += r.size();
  }
  out.reserve(n);
  for (const auto& r : records) {
    out.insert(out.end(), r.begin(), r.end());
  }
  return out;
}

std::vector<uint8_t> encode_cat048(const RadarPlot& plot) {
  std::vector<uint8_t> rec;
  rec.reserve(56);
  wr_u8(rec, kCat048);
  wr_be16(rec, 0);
  // FRN order: 010,140,020,040,130,161,042,200,170,110,120
  const int frns[] = {1, 2, 3, 4, 7, 11, 12, 13, 14, 19, 20};
  write_fspec(rec, frns, 11);

  wr_u8(rec, plot.sac);
  wr_u8(rec, plot.sic);
  wr_be24(rec, tod_counts(plot.t_valid_s));
  wr_u8(rec, 0x20);  // TYP=001 single PSR, FX=0

  double range = plot.range_m;
  double az = plot.az_rad;
  double el = plot.el_rad;
  cuas::Vec3 p = plot.p_ned;
  if (plot.cartesian_valid && !plot.polar_valid) {
    cuas::az_el_from_los(p, az, el);
    range = p.norm();
  } else if (plot.polar_valid && !plot.cartesian_valid) {
    p = cuas::los_from_az_el(az, el) * range;
  } else if (plot.cartesian_valid) {
    if (!plot.polar_valid) {
      cuas::az_el_from_los(p, az, el);
      range = p.norm();
    }
  }
  const uint16_t rho = static_cast<uint16_t>(
      std::clamp(std::round(range / kRhoLsbM), 0.0, 65535.0));
  double az_wrapped = std::fmod(az, 2.0 * std::numbers::pi);
  if (az_wrapped < 0.0) {
    az_wrapped += 2.0 * std::numbers::pi;
  }
  const uint16_t theta = static_cast<uint16_t>(std::lround(az_wrapped / kThetaLsbRad) & 0xFFFF);
  wr_be16(rec, rho);
  wr_be16(rec, theta);

  // I048/130 SAM (amplitude) as SNR dB, signed.
  wr_u8(rec, 0x20);  // SAM present, FX=0
  const int sam = static_cast<int>(std::clamp(std::lround(plot.snr_db), -128L, 127L));
  wr_u8(rec, static_cast<uint8_t>(sam));

  wr_be16(rec, static_cast<uint16_t>(plot.track_id & 0x3FFFu));

  // I048/042 cartesian, LSB 1/128 NM, X=east Y=north
  const double cart_lsb = kNmToM / 128.0;
  wr_be16(rec, static_cast<uint16_t>(sat_i16(p.y() / cart_lsb)));
  wr_be16(rec, static_cast<uint16_t>(sat_i16(p.x() / cart_lsb)));

  // I048/200 polar velocity
  double gs = 0.0;
  double hdg = 0.0;
  if (plot.velocity_valid) {
    gs = std::hypot(plot.v_ned.x(), plot.v_ned.y());
    hdg = std::atan2(plot.v_ned.y(), plot.v_ned.x());
    if (hdg < 0.0) {
      hdg += 2.0 * std::numbers::pi;
    }
  }
  wr_be16(rec, static_cast<uint16_t>(std::clamp(std::round(gs / kGsLsbMps), 0.0, 65535.0)));
  wr_be16(rec, static_cast<uint16_t>(std::lround(hdg / kThetaLsbRad) & 0xFFFF));

  wr_u8(rec, 0x00);  // I048/170 CNF=confirmed, FX=0

  double height_m = 0.0;
  if (plot.cartesian_valid) {
    height_m = -plot.p_ned.z();
  } else {
    height_m = range * std::sin(el);
  }
  const int16_t h14 = sat_i16(height_m / kI048HLsbM);
  wr_be16(rec, static_cast<uint16_t>(h14 & 0x3FFF));

  wr_u8(rec, 0x80);  // CAL present, RDS off, FX=0
  const double rr_kt = plot.doppler_valid ? (plot.range_rate_mps / kKtToMps) : 0.0;
  int16_t cal = sat_i16(rr_kt);
  cal = static_cast<int16_t>(std::clamp(static_cast<int>(cal), -512, 511));
  wr_be16(rec, static_cast<uint16_t>(cal) & 0x03FFu);

  patch_len(rec);
  return rec;
}

std::vector<uint8_t> encode_cat062(const RadarPlot& plot) {
  std::vector<uint8_t> rec;
  rec.reserve(48);
  wr_u8(rec, kCat062);
  wr_be16(rec, 0);
  const int frns[] = {1, 3, 5, 6, 11, 12, 16, 17, 19};
  write_fspec(rec, frns, 9);

  wr_u8(rec, plot.sac);
  wr_u8(rec, plot.sic);
  wr_be24(rec, tod_counts(plot.t_valid_s));

  cuas::Vec3 p = plot.p_ned;
  if (!plot.cartesian_valid && plot.polar_valid) {
    p = cuas::los_from_az_el(plot.az_rad, plot.el_rad) * plot.range_m;
  }
  const int32_t x_east = sat_i24(p.y() / kI062PosLsbM);
  const int32_t y_north = sat_i24(p.x() / kI062PosLsbM);
  wr_be24(rec, static_cast<uint32_t>(x_east) & 0xFFFFFFu);
  wr_be24(rec, static_cast<uint32_t>(y_north) & 0xFFFFFFu);

  cuas::Vec3 v = plot.v_ned;
  const int16_t vx = sat_i16(v.y() / kI062VelLsb);
  const int16_t vy = sat_i16(v.x() / kI062VelLsb);
  wr_be16(rec, static_cast<uint16_t>(vx));
  wr_be16(rec, static_cast<uint16_t>(vy));

  wr_be16(rec, static_cast<uint16_t>(plot.track_id & 0xFFFFu));
  uint8_t status = 0x00;  // CNF=0 confirmed
  if (plot.quality == cuas::TrackQuality::Coasting ||
      plot.quality == cuas::TrackQuality::Lost) {
    status = 0x02;  // CNF=1 tentative
  }
  wr_u8(rec, status);

  // I062/136 measured FL (FRN 16) before geometric altitude (FRN 17).
  constexpr double kFlLsbM = 0.25 * 100.0 * kFtToM;
  const int16_t fl = sat_i16((-p.z()) / kFlLsbM);
  wr_be16(rec, static_cast<uint16_t>(fl));

  const int16_t alt = sat_i16((-p.z()) / kI062AltLsbM);
  wr_be16(rec, static_cast<uint16_t>(alt));

  const double climb_mps = -v.z();
  const int16_t rocd = sat_i16(climb_mps / kI062RocdLsbMps);
  wr_be16(rec, static_cast<uint16_t>(rocd));

  patch_len(rec);
  return rec;
}

namespace {

bool decode_cat048(const uint8_t* item, size_t n, const std::vector<int>& frns, RadarPlot* plot) {
  size_t i = 0;
  bool have_pos = false;
  for (int frn : frns) {
    auto need = [&](size_t k) {
      if (i + k > n) {
        return false;
      }
      return true;
    };
    switch (frn) {
      case 1:  // I048/010
        if (!need(2)) {
          return false;
        }
        plot->sac = item[i];
        plot->sic = item[i + 1];
        i += 2;
        break;
      case 2:  // I048/140
        if (!need(3)) {
          return false;
        }
        plot->t_valid_s = static_cast<double>(rd_be24(item + i)) * kTodLsbS;
        i += 3;
        break;
      case 3:  // I048/020
        if (!skip_fx(item, n, &i)) {
          return false;
        }
        break;
      case 4: {  // I048/040 polar
        if (!need(4)) {
          return false;
        }
        plot->range_m = static_cast<double>(rd_be16(item + i)) * kRhoLsbM;
        plot->az_rad = static_cast<double>(rd_be16(item + i + 2)) * kThetaLsbRad;
        plot->polar_valid = true;
        have_pos = true;
        i += 4;
        break;
      }
      case 5:  // I048/070
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 6:  // I048/090
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 7: {  // I048/130 plot characteristics (SAM → snr_db)
        size_t j = i;
        std::vector<int> subs;
        int base = 0;
        while (j < n) {
          const uint8_t b = item[j++];
          for (int bit = 7; bit >= 1; --bit) {
            if (b & (1u << bit)) {
              subs.push_back(base + (7 - bit));
            }
          }
          if ((b & 0x01) == 0) {
            break;
          }
          base += 7;
          if (base > 21) {
            return false;
          }
        }
        i = j;
        for (int idx : subs) {
          if (!need(1)) {
            return false;
          }
          if (idx == 2) {  // SAM
            plot->snr_db = static_cast<float>(static_cast<int8_t>(item[i]));
          }
          i += 1;
        }
        break;
      }
      case 8:
        if (!need(3)) {
          return false;
        }
        i += 3;
        break;
      case 9:
        if (!need(6)) {
          return false;
        }
        i += 6;
        break;
      case 10: {
        if (!need(1)) {
          return false;
        }
        const uint8_t rep = item[i++];
        if (!need(static_cast<size_t>(rep) * 8)) {
          return false;
        }
        i += static_cast<size_t>(rep) * 8;
        break;
      }
      case 11:  // I048/161
        if (!need(2)) {
          return false;
        }
        plot->track_id = rd_be16(item + i) & 0x3FFFu;
        i += 2;
        break;
      case 12: {  // I048/042 cartesian, LSB 1/128 NM, X=east Y=north
        if (!need(4)) {
          return false;
        }
        const double lsb = kNmToM / 128.0;
        const double east = static_cast<double>(rd_be16_signed(item + i)) * lsb;
        const double north = static_cast<double>(rd_be16_signed(item + i + 2)) * lsb;
        plot->p_ned.x() = north;
        plot->p_ned.y() = east;
        plot->cartesian_valid = true;
        have_pos = true;
        i += 4;
        break;
      }
      case 13: {  // I048/200 polar velocity
        if (!need(4)) {
          return false;
        }
        const double gs = static_cast<double>(rd_be16(item + i)) * kGsLsbMps;
        const double hdg = static_cast<double>(rd_be16(item + i + 2)) * kThetaLsbRad;
        plot->v_ned.x() = gs * std::cos(hdg);
        plot->v_ned.y() = gs * std::sin(hdg);
        plot->velocity_valid = true;
        i += 4;
        break;
      }
      case 14:
        if (!skip_fx(item, n, &i)) {
          return false;
        }
        break;
      case 15:
        if (!need(4)) {
          return false;
        }
        i += 4;
        break;
      case 16:
        if (!skip_fx(item, n, &i)) {
          return false;
        }
        break;
      case 17:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 18:
        if (!need(4)) {
          return false;
        }
        i += 4;
        break;
      case 19: {  // I048/110 3D height, 14-bit, 25 ft
        if (!need(2)) {
          return false;
        }
        const int32_t h = sign_extend(rd_be16(item + i), 14);
        const double height_m = static_cast<double>(h) * kI048HLsbM;
        if (plot->polar_valid) {
          const double r = std::max(plot->range_m, 1e-3);
          plot->el_rad = std::asin(std::clamp(height_m / r, -1.0, 1.0));
        }
        if (plot->cartesian_valid) {
          plot->p_ned.z() = -height_m;
        }
        i += 2;
        break;
      }
      case 20: {  // I048/120 Doppler
        if (!need(1)) {
          return false;
        }
        const uint8_t primary = item[i++];
        if (primary & 0x80) {
          if (!need(2)) {
            return false;
          }
          const int32_t cal = sign_extend(rd_be16(item + i), 10);
          plot->range_rate_mps = static_cast<double>(cal) * kKtToMps;
          plot->doppler_valid = true;
          i += 2;
        }
        if (primary & 0x40) {
          if (!need(1)) {
            return false;
          }
          const uint8_t rep = item[i++];
          if (!need(static_cast<size_t>(rep) * 2)) {
            return false;
          }
          i += static_cast<size_t>(rep) * 2;
        }
        break;
      }
      case 21:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 22:  // I048/260 ACAS RA
        if (!need(7)) {
          return false;
        }
        i += 7;
        break;
      case 23:
        if (!need(1)) {
          return false;
        }
        i += 1;
        break;
      case 24:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 25:
        if (!need(1)) {
          return false;
        }
        i += 1;
        break;
      case 26:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 27:
      case 28:
        if (!skip_explicit(item, n, &i)) {
          return false;
        }
        break;
      default:
        return false;
    }
  }
  plot->asterix_cat = kCat048;
  if (plot->polar_valid && !plot->cartesian_valid) {
    plot->p_ned = cuas::los_from_az_el(plot->az_rad, plot->el_rad) * plot->range_m;
    plot->cartesian_valid = true;
  }
  if (plot->doppler_valid && !plot->velocity_valid && plot->cartesian_valid) {
    const double n = plot->p_ned.norm();
    if (n > 1e-3) {
      plot->v_ned = (plot->p_ned / n) * plot->range_rate_mps;
      plot->velocity_valid = true;
    }
  }
  return have_pos;
}

bool decode_cat062(const uint8_t* item, size_t n, const std::vector<int>& frns, RadarPlot* plot) {
  size_t i = 0;
  bool have_pos = false;
  for (int frn : frns) {
    auto need = [&](size_t k) { return i + k <= n; };
    switch (frn) {
      case 1:
        if (!need(2)) {
          return false;
        }
        plot->sac = item[i];
        plot->sic = item[i + 1];
        i += 2;
        break;
      case 2:
        if (!need(1)) {
          return false;
        }
        i += 1;
        break;
      case 3:
        if (!need(3)) {
          return false;
        }
        plot->t_valid_s = static_cast<double>(rd_be24(item + i)) * kTodLsbS;
        i += 3;
        break;
      case 4: {  // I062/105 WGS-84, LSB 180/2^25 deg
        if (!need(8)) {
          return false;
        }
        constexpr double kDegLsb = 180.0 / 33554432.0;
        const double lat = static_cast<double>(rd_be32_signed(item + i)) * kDegLsb;
        const double lon = static_cast<double>(rd_be32_signed(item + i + 4)) * kDegLsb;
        if (!plot->cartesian_valid) {
          wgs84_to_ned(lat, lon, &plot->p_ned);
          plot->cartesian_valid = true;
          have_pos = true;
        }
        i += 8;
        break;
      }
      case 5: {
        if (!need(6)) {
          return false;
        }
        const double east = static_cast<double>(rd_be24_signed(item + i)) * kI062PosLsbM;
        const double north = static_cast<double>(rd_be24_signed(item + i + 3)) * kI062PosLsbM;
        plot->p_ned.x() = north;
        plot->p_ned.y() = east;
        plot->cartesian_valid = true;
        have_pos = true;
        i += 6;
        break;
      }
      case 6: {
        if (!need(4)) {
          return false;
        }
        plot->v_ned.y() = static_cast<double>(rd_be16_signed(item + i)) * kI062VelLsb;
        plot->v_ned.x() = static_cast<double>(rd_be16_signed(item + i + 2)) * kI062VelLsb;
        plot->velocity_valid = true;
        i += 4;
        break;
      }
      case 7:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 8:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 9:
        if (!need(7)) {
          return false;
        }
        i += 7;
        break;
      case 10: {  // I062/380 aircraft-derived / Mode S (compound)
        // Sizes: EUROCONTROL CAT 062 ed. 1.18 I062/380 subfields 1–25.
        static const int k380[] = {3,  6,  2, 2, 2, 2, 1, -1, 2, 2, 2, 2, 2,
                                   2,  1,  2, 2, 7, 2, 2, 1, 2, 2, 2, 2};
        if (!skip_compound_sizes(item, n, &i, k380, 25)) {
          return false;
        }
        break;
      }
      case 11:
        if (!need(2)) {
          return false;
        }
        plot->track_id = rd_be16(item + i);
        i += 2;
        break;
      case 12: {
        if (!need(1)) {
          return false;
        }
        const uint8_t st = item[i];
        if (!skip_fx(item, n, &i)) {
          return false;
        }
        plot->quality = (st & 0x02) ? cuas::TrackQuality::Coasting : cuas::TrackQuality::Confirmed;
        break;
      }
      case 13:  // I062/290 system track update ages
        if (!skip_compound_fixed(item, n, &i, 1)) {
          return false;
        }
        break;
      case 15:  // I062/295 track data ages
        if (!skip_compound_fixed(item, n, &i, 1)) {
          return false;
        }
        break;
      case 14:
        if (!need(1)) {
          return false;
        }
        i += 1;
        break;
      case 16:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 17: {
        if (!need(2)) {
          return false;
        }
        const double alt_m = static_cast<double>(rd_be16_signed(item + i)) * kI062AltLsbM;
        plot->p_ned.z() = -alt_m;
        i += 2;
        break;
      }
      case 18:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 19: {
        if (!need(2)) {
          return false;
        }
        const double climb = static_cast<double>(rd_be16_signed(item + i)) * kI062RocdLsbMps;
        plot->v_ned.z() = -climb;
        plot->velocity_valid = true;
        i += 2;
        break;
      }
      case 20: {  // I062/390 flight-plan related (compound)
        static const int k390[] = {2, 7, 4, 1, 4, 1, 4, 2, 2, 2, 2, 2, 1, 2, 2, 2, 4, 2};
        if (!skip_compound_sizes(item, n, &i, k390, 18)) {
          return false;
        }
        break;
      }
      case 21: {
        if (!need(1)) {
          return false;
        }
        if (!skip_fx(item, n, &i)) {
          return false;
        }
        break;
      }
      case 22:
        if (!need(1)) {
          return false;
        }
        i += 1;
        break;
      case 23:
        if (!need(2)) {
          return false;
        }
        i += 2;
        break;
      case 24: {  // I062/510 composed track number, 1+rep*3? primary 3 then FX
        if (!need(3)) {
          return false;
        }
        i += 3;
        while (i > 0 && (item[i - 1] & 0x01) != 0) {
          if (!need(3)) {
            return false;
          }
          i += 3;
        }
        break;
      }
      case 25:  // I062/500 estimated accuracies (compound, mixed)
        if (!skip_compound_fixed(item, n, &i, 2)) {
          return false;
        }
        break;
      case 26:  // I062/340 measured information (compound)
        if (!skip_compound_fixed(item, n, &i, 2)) {
          return false;
        }
        break;
      case 27:
        break;
      case 28:
      case 29:
        if (!skip_explicit(item, n, &i)) {
          return false;
        }
        break;
      default:
        return false;
    }
  }
  plot->asterix_cat = kCat062;
  if (plot->cartesian_valid) {
    cuas::az_el_from_los(plot->p_ned, plot->az_rad, plot->el_rad);
    plot->range_m = plot->p_ned.norm();
    plot->polar_valid = plot->range_m > 1e-6;
  }
  return have_pos;
}

}  // namespace

bool decode_asterix(const uint8_t* data, size_t n, std::vector<RadarPlot>* out,
                    AsterixDecodeStats* stats) {
  if (!data || !out) {
    return false;
  }
  AsterixDecodeStats local{};
  AsterixDecodeStats* st = stats ? stats : &local;
  size_t off = 0;
  while (off + 3 <= n) {
    const uint8_t cat = data[off];
    const uint16_t len = rd_be16(data + off + 1);
    if (len < 4 || off + len > n) {
      ++st->rejected;
      break;
    }
    ++st->records;
    const uint8_t* rec = data + off;
    std::vector<int> frns;
    size_t fspec_n = 0;
    if (!parse_fspec(rec + 3, static_cast<size_t>(len) - 3, &frns, &fspec_n)) {
      ++st->rejected;
      off += len;
      continue;
    }
    const uint8_t* items = rec + 3 + fspec_n;
    const size_t item_n = static_cast<size_t>(len) - 3 - fspec_n;
    RadarPlot plot;
    bool ok = false;
    if (cat == kCat048) {
      ok = decode_cat048(items, item_n, frns, &plot);
    } else if (cat == kCat062) {
      ok = decode_cat062(items, item_n, frns, &plot);
    } else {
      ++st->rejected;
      off += len;
      continue;
    }
    if (ok) {
      out->push_back(plot);
      ++st->plots;
    } else {
      ++st->rejected;
    }
    off += len;
  }
  return st->plots > 0;
}

}  // namespace cuas_ground
