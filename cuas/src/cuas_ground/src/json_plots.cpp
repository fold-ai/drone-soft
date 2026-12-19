#include "cuas_ground/json_plots.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace cuas_ground {
namespace {

void skip_ws(std::string_view& s) {
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) {
    s.remove_prefix(1);
  }
}

bool consume(std::string_view& s, char c) {
  skip_ws(s);
  if (s.empty() || s.front() != c) {
    return false;
  }
  s.remove_prefix(1);
  return true;
}

bool parse_string(std::string_view& s, std::string* out) {
  skip_ws(s);
  if (!consume(s, '"')) {
    return false;
  }
  out->clear();
  while (!s.empty()) {
    const char c = s.front();
    s.remove_prefix(1);
    if (c == '"') {
      return true;
    }
    if (c == '\\' && !s.empty()) {
      out->push_back(s.front());
      s.remove_prefix(1);
      continue;
    }
    out->push_back(c);
  }
  return false;
}

bool parse_number(std::string_view& s, double* out) {
  skip_ws(s);
  if (s.empty()) {
    return false;
  }
  char* end = nullptr;
  const double v = std::strtod(s.data(), &end);
  if (end == s.data()) {
    return false;
  }
  *out = v;
  s.remove_prefix(static_cast<size_t>(end - s.data()));
  return std::isfinite(v);
}

bool parse_bool(std::string_view& s, bool* out) {
  skip_ws(s);
  if (s.size() >= 4 && s.substr(0, 4) == "true") {
    *out = true;
    s.remove_prefix(4);
    return true;
  }
  if (s.size() >= 5 && s.substr(0, 5) == "false") {
    *out = false;
    s.remove_prefix(5);
    return true;
  }
  return false;
}

bool skip_value(std::string_view& s);

bool skip_object_or_array(std::string_view& s, char open, char close) {
  if (!consume(s, open)) {
    return false;
  }
  int depth = 1;
  bool in_str = false;
  bool esc = false;
  while (!s.empty() && depth > 0) {
    const char c = s.front();
    s.remove_prefix(1);
    if (in_str) {
      if (esc) {
        esc = false;
      } else if (c == '\\') {
        esc = true;
      } else if (c == '"') {
        in_str = false;
      }
      continue;
    }
    if (c == '"') {
      in_str = true;
    } else if (c == open) {
      ++depth;
    } else if (c == close) {
      --depth;
    }
  }
  return depth == 0;
}

bool skip_value(std::string_view& s) {
  skip_ws(s);
  if (s.empty()) {
    return false;
  }
  if (s.front() == '{') {
    return skip_object_or_array(s, '{', '}');
  }
  if (s.front() == '[') {
    return skip_object_or_array(s, '[', ']');
  }
  if (s.front() == '"') {
    std::string tmp;
    return parse_string(s, &tmp);
  }
  bool b = false;
  if (parse_bool(s, &b)) {
    return true;
  }
  skip_ws(s);
  if (s.size() >= 4 && s.substr(0, 4) == "null") {
    s.remove_prefix(4);
    return true;
  }
  double d = 0;
  return parse_number(s, &d);
}

cuas::Classification class_from_token(std::string tok) {
  for (char& c : tok) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (tok == "uas" || tok == "1" || tok == "drone") {
    return cuas::Classification::Uas;
  }
  if (tok == "bird" || tok == "2") {
    return cuas::Classification::Bird;
  }
  if (tok == "friendly" || tok == "3") {
    return cuas::Classification::Friendly;
  }
  if (tok == "person" || tok == "4") {
    return cuas::Classification::Person;
  }
  return cuas::Classification::Unknown;
}

bool parse_object(std::string_view& s, RadarPlot* plot) {
  if (!consume(s, '{')) {
    return false;
  }
  bool first = true;
  while (true) {
    skip_ws(s);
    if (consume(s, '}')) {
      return true;
    }
    if (!first && !consume(s, ',')) {
      return false;
    }
    first = false;
    skip_ws(s);
    if (!s.empty() && s.front() == '}') {
      s.remove_prefix(1);
      return true;
    }
    std::string key;
    if (!parse_string(s, &key)) {
      return false;
    }
    if (!consume(s, ':')) {
      return false;
    }
    skip_ws(s);
    auto set_class = [&](const std::string& tok) { plot->classification = class_from_token(tok); };
    if (s.empty()) {
      return false;
    }
    if (s.front() == '"') {
      std::string val;
      if (!parse_string(s, &val)) {
        return false;
      }
      if (key == "class" || key == "classification") {
        set_class(val);
      }
      continue;
    }
    if (s.front() == '{' || s.front() == '[') {
      if (!skip_value(s)) {
        return false;
      }
      continue;
    }
    bool b = false;
    if (parse_bool(s, &b)) {
      continue;
    }
    skip_ws(s);
    if (s.size() >= 4 && s.substr(0, 4) == "null") {
      s.remove_prefix(4);
      continue;
    }
    double num = 0;
    if (!parse_number(s, &num)) {
      return false;
    }
    if (key == "track_id" || key == "id") {
      plot->track_id = static_cast<uint64_t>(num);
    } else if (key == "seq" || key == "plot_seq") {
      plot->plot_seq = static_cast<uint32_t>(num);
    } else if (key == "t_valid_s" || key == "t_valid") {
      plot->t_valid_s = num;
    } else if (key == "n" || key == "north" || key == "x") {
      plot->p_ned.x() = num;
      plot->cartesian_valid = true;
    } else if (key == "e" || key == "east" || key == "y") {
      plot->p_ned.y() = num;
      plot->cartesian_valid = true;
    } else if (key == "d" || key == "down" || key == "z") {
      plot->p_ned.z() = num;
      plot->cartesian_valid = true;
    } else if (key == "vn") {
      plot->v_ned.x() = num;
      plot->velocity_valid = true;
    } else if (key == "ve") {
      plot->v_ned.y() = num;
      plot->velocity_valid = true;
    } else if (key == "vd") {
      plot->v_ned.z() = num;
      plot->velocity_valid = true;
    } else if (key == "range_m" || key == "range") {
      plot->range_m = num;
      plot->polar_valid = true;
    } else if (key == "az_rad" || key == "az") {
      plot->az_rad = num;
      plot->polar_valid = true;
    } else if (key == "el_rad" || key == "el") {
      plot->el_rad = num;
      plot->polar_valid = true;
    } else if (key == "range_rate_mps" || key == "doppler") {
      plot->range_rate_mps = num;
      plot->doppler_valid = true;
    } else if (key == "snr_db" || key == "snr") {
      plot->snr_db = static_cast<float>(num);
    } else if (key == "rcs_dbsm" || key == "rcs") {
      plot->rcs_dbsm = static_cast<float>(num);
    } else if (key == "sigma_m") {
      plot->sigma_m = num;
    } else if (key == "class" || key == "classification") {
      plot->classification = class_from_token(std::to_string(static_cast<int>(num)));
    } else if (key == "quality") {
      plot->quality = static_cast<cuas::TrackQuality>(static_cast<uint8_t>(num));
    }
  }
}

bool parse_array_of_plots(std::string_view& s, std::vector<RadarPlot>* out) {
  if (!consume(s, '[')) {
    return false;
  }
  bool first = true;
  while (true) {
    skip_ws(s);
    if (consume(s, ']')) {
      return true;
    }
    if (!first && !consume(s, ',')) {
      return false;
    }
    first = false;
    skip_ws(s);
    if (!s.empty() && s.front() == ']') {
      s.remove_prefix(1);
      return true;
    }
    RadarPlot p;
    if (!parse_object(s, &p)) {
      return false;
    }
    out->push_back(p);
  }
}

}  // namespace

bool parse_json_plots(std::string_view text, std::vector<RadarPlot>* out) {
  if (!out) {
    return false;
  }
  const size_t before = out->size();
  std::string_view s = text;
  skip_ws(s);
  if (s.empty()) {
    return false;
  }
  if (s.front() == '[') {
    if (!parse_array_of_plots(s, out)) {
      out->resize(before);
      return false;
    }
    return out->size() > before;
  }
  if (s.front() == '{') {
    // Wrapped {"plots":[...]} or a single plot object. Peek for "plots".
    std::string_view peek = s;
    peek.remove_prefix(1);
    skip_ws(peek);
    std::string key;
    if (!peek.empty() && peek.front() == '"' && parse_string(peek, &key) && consume(peek, ':') &&
        key == "plots") {
      skip_ws(peek);
      if (!peek.empty() && peek.front() == '[') {
        if (!parse_array_of_plots(peek, out)) {
          out->resize(before);
          return false;
        }
        return out->size() > before;
      }
    }
    RadarPlot p;
    if (!parse_object(s, &p)) {
      // NDJSON: try line by line
      out->resize(before);
      size_t start = 0;
      bool any = false;
      while (start < text.size()) {
        const size_t nl = text.find('\n', start);
        const size_t end = nl == std::string_view::npos ? text.size() : nl;
        std::string_view line = text.substr(start, end - start);
        skip_ws(line);
        start = end + 1;
        if (line.empty() || line.front() != '{') {
          continue;
        }
        RadarPlot lp;
        if (parse_object(line, &lp)) {
          out->push_back(lp);
          any = true;
        }
      }
      return any;
    }
    out->push_back(p);
    return true;
  }
  return false;
}

std::string encode_json_plot(const RadarPlot& plot) {
  const char* cls = "unknown";
  switch (plot.classification) {
    case cuas::Classification::Uas:
      cls = "uas";
      break;
    case cuas::Classification::Bird:
      cls = "bird";
      break;
    case cuas::Classification::Friendly:
      cls = "friendly";
      break;
    case cuas::Classification::Person:
      cls = "person";
      break;
    default:
      break;
  }
  std::ostringstream o;
  o.setf(std::ios::fixed);
  o.precision(6);
  o << "{\"track_id\":" << plot.track_id << ",\"seq\":" << plot.plot_seq
    << ",\"t_valid_s\":" << plot.t_valid_s << ",\"n\":" << plot.p_ned.x()
    << ",\"e\":" << plot.p_ned.y() << ",\"d\":" << plot.p_ned.z() << ",\"vn\":" << plot.v_ned.x()
    << ",\"ve\":" << plot.v_ned.y() << ",\"vd\":" << plot.v_ned.z() << ",\"snr_db\":" << plot.snr_db
    << ",\"sigma_m\":" << plot.sigma_m << ",\"class\":\"" << cls << "\"";
  if (plot.polar_valid) {
    o << ",\"range_m\":" << plot.range_m << ",\"az_rad\":" << plot.az_rad
      << ",\"el_rad\":" << plot.el_rad;
  }
  if (plot.doppler_valid) {
    o << ",\"range_rate_mps\":" << plot.range_rate_mps;
  }
  o << "}";
  return o.str();
}

}  // namespace cuas_ground
