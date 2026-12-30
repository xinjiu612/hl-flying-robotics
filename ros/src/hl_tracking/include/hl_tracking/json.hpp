#pragma once
#include <map>
#include <vector>
#include <sstream>
#include <iomanip>
#include <variant>
#include <fstream>
#include <cmath>
#include <Eigen/Core>

struct Json {
  using Obj = std::map<std::string, Json>;
  using Arr = std::vector<Json>;
  std::variant<std::nullptr_t, bool, double, std::string, Obj, Arr> data;
  Json() : data(nullptr) {}
  Json(bool b) : data(b) {}
  Json(double d) : data(d) {}
  Json(int d) : data(double(d)) {}
  Json(std::string s) : data(s) {}
  Json(const char *s) : data(std::string(s)) {}
  Json(Obj o) : data(std::move(o)) {}
  Json(Arr a) : data(std::move(a)) {}
  Json(Eigen::Vector3d v) : data(Arr{v.x(), v.y(), v.z()}) {}
  const Json &operator[](const std::string &k) const { return std::get<Obj>(data).at(k); }
  bool has(const std::string &k) const { return std::get<Obj>(data).count(k); }
  double num() const {
    return std::holds_alternative<bool>(data) ? std::get<bool>(data) : std::get<double>(data);
  }
  std::string str() const { return std::get<std::string>(data); }
  const Arr &arr() const { return std::get<Arr>(data); }
  Eigen::Vector3d vec() const { return {arr().at(0).num(), arr().at(1).num(), arr().at(2).num()}; }
  static void require(bool good) {
    if (!good)
      throw std::runtime_error("Malformed JSON");
  }
  static std::string string(std::istream &in) {
    require(in.get() == '"');
    std::string s;
    while (in.peek() != '"') {
      int c = in.get();
      require(c >= 32);
      if (c == '\\') {
        c = in.get();
        if (c == 'u') {
          unsigned u = 0;
          for (int k = 0; k < 4; k++) {
            int a = in.get();
            require(isxdigit(a));
            u = u * 16 + (isdigit(a) ? a - '0' : tolower(a) - 'a' + 10);
          }
          if (u < 128)
            s += char(u);
          else {
            if (u >= 2048) {
              s += char(224 | (u >> 12));
              s += char(128 | ((u >> 6) & 63));
            } else
              s += char(192 | (u >> 6));
            s += char(128 | (u & 63));
          }
          continue;
        }
        auto i = std::string("\"\\/bfnrt").find(c);
        require(i != std::string::npos);
        c = "\"\\/\b\f\n\r\t"[i];
      }
      s += char(c);
    }
    in.get();
    return s;
  }
  static Json parse(std::istream &in) {
    in >> std::ws;
    int c = in.peek();
    if (c == '"')
      return string(in);
    if (c == '{' || c == '[') {
      in.get();
      Obj o;
      Arr a;
      int end = c == '{' ? '}' : ']';
      in >> std::ws;
      if (in.peek() != end)
        while (true) {
          if (c == '{') {
            auto key = string(in);
            in >> std::ws;
            require(in.get() == ':');
            o[key] = parse(in);
          } else
            a.push_back(parse(in));
          in >> std::ws;
          if (in.peek() != ',')
            break;
          in.get();
          in >> std::ws;
        }
      require(in.get() == end);
      return c == '{' ? Json(std::move(o)) : Json(std::move(a));
    }
    if (c == 't' || c == 'f' || c == 'n') {
      for (char a : std::string(c == 't' ? "true" : c == 'f' ? "false" : "null"))
        require(in.get() == a);
      return c == 'n' ? Json() : Json(c == 't');
    }
    double d;
    require(bool(in >> d) && std::isfinite(d));
    return d;
  }
  static void quote(std::ostream &out, const std::string &v) {
    out << '"';
    for (unsigned char c : v) {
      if (c < 32)
        out << "\\u00" << "0123456789abcdef"[c / 16] << "0123456789abcdef"[c % 16];
      else {
        if (c == '"' || c == '\\')
          out << '\\';
        out << c;
      }
    }
    out << '"';
  }
  void write(std::ostream &out) const {
    bool first = true;
    auto comma = [&] {
      if (!first)
        out << ',';
      first = false;
    };
    if (data.index() == 0)
      out << "null";
    if (data.index() == 1)
      out << (num() ? "true" : "false");
    if (data.index() == 2) {
      if (!std::isfinite(num()))
        throw std::runtime_error("Nonfinite result");
      out << num();
    }
    if (data.index() == 3)
      quote(out, str());
    if (data.index() == 4) {
      out << '{';
      for (auto &[k, v] : std::get<Obj>(data)) {
        comma();
        quote(out, k);
        out << ':';
        v.write(out);
      }
      out << '}';
    }
    if (data.index() == 5) {
      out << '[';
      for (auto &v : arr()) {
        comma();
        v.write(out);
      }
      out << ']';
    }
  }
  void save(std::string path, int precision = 11) const {
    std::ofstream f;
    f.exceptions(std::ios::badbit | std::ios::failbit);
    f.open(path);
    f << std::setprecision(precision);
    write(f);
    f << '\n';
    f.close();
  }
};
