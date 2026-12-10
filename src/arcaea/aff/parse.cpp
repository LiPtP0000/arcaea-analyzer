#include "arcaea/aff/parse.hpp"
#include "arcaea/common/types.hpp"
#include "arcaea/demands/aggregate.hpp"
#include "arcaea/model/predictor.hpp"
#include "arcaea/aff/view.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <openssl/evp.h>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace arcaea {
static std::string trim(std::string x) {
  auto p = x.find_first_not_of(" \t\r\n");
  if (p == x.npos)
    return "";
  return x.substr(p, x.find_last_not_of(" \t\r\n") - p + 1);
}
static std::vector<std::string> split(const std::string &x, char sep = ',') {
  std::vector<std::string> a;
  std::size_t begin = 0;
  for (std::size_t i = 0; i <= x.size(); ++i)
    if (i == x.size() || x[i] == sep) {
      a.push_back(trim(x.substr(begin, i - begin)));
      begin = i + 1;
    }
  return a;
}
class Parser {
  std::string text;
  std::size_t pos = 0;
  int group_id = 0;
  json header = json::object(), events = json::array(), groups = json::array();
  std::map<std::string, int> warnings;
  [[noreturn]] void fail(const std::string &msg) const {
    throw std::invalid_argument(
        "第 " +
        std::to_string(1 +
                       std::count(text.begin(), text.begin() + std::min(pos, text.size()), '\n')) +
        " 行：" + msg);
  }
  double number(const std::string &x) const {
    try {
      std::size_t used;
      const auto v = std::stod(x, &used);
      if (used == x.size() && std::isfinite(v))
        return v;
    } catch (...) {
    }
    fail("存在非数字或非有限参数");
  }
  void space() {
    while (pos < text.size()) {
      if (std::isspace(static_cast<unsigned char>(text[pos]))) {
        ++pos;
        continue;
      }
      if (text.compare(pos, 2, "//") == 0) {
        auto e = text.find('\n', pos);
        pos = e == text.npos ? text.size() : e + 1;
        continue;
      }
      break;
    }
  }
  std::string enclosed(char open, char close) {
    space();
    if (pos >= text.size() || text[pos] != open)
      fail(std::string("应为 ") + open);
    auto begin = ++pos;
    int depth = 1;
    char quote = 0;
    while (pos < text.size()) {
      char c = text[pos++];
      if (quote) {
        if (c == '\\' && pos < text.size())
          ++pos;
        else if (c == quote)
          quote = 0;
        continue;
      }
      if (c == '\'' || c == '"') {
        quote = c;
        continue;
      }
      if (c == open)
        ++depth;
      if (c == close)
        --depth;
      if (c == close && depth == 0)
        return text.substr(begin, pos - begin - 1);
    }
    fail(std::string("缺少 ") + close);
  }
  void statements(const json &group, bool nested) {
    while (true) {
      space();
      if (pos >= text.size()) {
        if (nested)
          fail("timinggroup 缺少结束括号");
        return;
      }
      if (text[pos] == '}') {
        if (!nested)
          fail("多余的 }");
        ++pos;
        space();
        if (pos >= text.size() || text[pos++] != ';')
          fail("} 后缺少分号");
        return;
      }
      std::string name = "tap";
      if (text[pos] != '(') {
        auto begin = pos;
        while (pos < text.size() &&
               (std::isalnum(static_cast<unsigned char>(text[pos])) || text[pos] == '_'))
          ++pos;
        if (begin == pos)
          fail("无法识别的语句");
        name = text.substr(begin, pos - begin);
      }
      auto raw = enclosed('(', ')');
      if (name == "timinggroup") {
        space();
        if (pos >= text.size() || text[pos++] != '{')
          fail("timinggroup 后缺少 {");
        auto flags = raw;
        std::replace(flags.begin(), flags.end(), '_', ',');
        bool noinput = group.at("noinput");
        for (auto &f : split(flags))
          noinput = noinput || f == "noinput";
        json next = {{"id", ++group_id}, {"flags", raw}, {"noinput", noinput}};
        groups.push_back(next);
        statements(next, true);
        continue;
      }
      space();
      std::string children;
      if (pos < text.size() && text[pos] == '[')
        children = enclosed('[', ']');
      space();
      if (pos >= text.size() || text[pos++] != ';')
        fail("语句末尾缺少分号");
      auto a = split(raw);
      json e = {{"kind", name}, {"group", group.at("id")}, {"noinput", group.at("noinput")}};
      if (name == "scenecontrol" || name == "camera") {
        if (a.size() < 2)
          fail("显示事件参数不正确");
        e["time"] = number(a[0]);
        if (name == "camera")
          e["args"] = std::vector<std::string>(a.begin() + 1, a.end());
        else {
          e["command"] = a[1];
          e["args"] = std::vector<std::string>(a.begin() + 2, a.end());
          if (a[1] == "enwidencamera") {
            if (a.size() != 4 || number(a[2]) < 0)
              fail("enwidencamera 参数不正确");
            e["duration"] = number(a[2]);
            e["state"] = number(a[3]);
          }
        }
        events.push_back(e);
        continue;
      }
      const int count = name == "tap"      ? 2
                        : name == "hold"   ? 3
                        : name == "timing" ? 3
                        : name == "arc"    ? 10
                                           : 0;
      if (!count) {
        ++warnings["未建模事件 " + name];
        events.push_back({{"kind", "unmodeled"},
                          {"name", name},
                          {"raw", raw},
                          {"children", children},
                          {"group", group.at("id")},
                          {"noinput", group.at("noinput")}});
        continue;
      }
      if ((name == "arc" ? a.size() < 10 : a.size() != unsigned(count)))
        fail(name + " 参数数量不正确");
      e["time"] = number(a[0]);
      if (name == "tap" || name == "hold") {
        const double lane = number(a[name == "tap" ? 1 : 2]);
        if (lane != std::floor(lane) || lane < 0 || lane > 5)
          fail("轨道应为 0–5 的整数");
        e["lane"] = int(lane);
        e["end"] = name == "hold" ? number(a[1]) : number(a[0]);
        if (e["end"].get<double>() < e["time"].get<double>())
          fail("长条结束时间早于开始时间");
      } else if (name == "timing") {
        e["bpm"] = number(a[1]);
        e["beats"] = number(a[2]);
      } else {
        for (auto [key, index] : std::vector<std::pair<std::string, int>>{
                 {"end", 1}, {"x0", 2}, {"x1", 3}, {"y0", 5}, {"y1", 6}, {"color", 7}})
          e[key] = number(a[index]);
        const std::set<std::string> curves = {"s", "b", "si", "so", "sisi", "siso", "sosi", "soso"},
                                    types = {"true", "false", "designant"};
        if (!curves.count(a[4]))
          fail("未知的 arc 曲线 " + a[4]);
        if (!types.count(a[9]))
          fail("未知的 arc 类型 " + a[9]);
        e["curve"] = a[4];
        e["type"] = a[9];
        if (a[9] == "designant") e["designant"] = true;
        e["extension"] = std::vector<std::string>(a.begin() + 10, a.end());
        e["taps"] = json::array();
        if (a[9] == "false" && e["end"].get<double>() < e["time"].get<double>())
          fail("音弧结束时间早于开始时间");
        std::size_t at = 0;
        while (at < children.size()) {
          while (at < children.size() &&
                 (std::isspace(static_cast<unsigned char>(children[at])) || children[at] == ','))
            ++at;
          if (at == children.size())
            break;
          if (children.compare(at, 6, "arctap"))
            fail("无法识别的天键语法");
          at += 6;
          while (at < children.size() && std::isspace(static_cast<unsigned char>(children[at])))
            ++at;
          if (at == children.size() || children[at++] != '(')
            fail("无法识别的天键语法");
          auto end = children.find(')', at);
          if (end == children.npos)
            fail("无法识别的天键语法");
          auto t = number(trim(children.substr(at, end - at)));
          e["taps"].push_back(t);
          at = end + 1;
          if (t < std::min(e["time"].get<double>(), e["end"].get<double>()) ||
              t > std::max(e["time"].get<double>(), e["end"].get<double>()))
            ++warnings["存在超出承载曲线时间范围的天键；位置采用最近端点"];
        }
      }
      events.push_back(e);
    }
  }

public:
  explicit Parser(std::string source) : text(std::move(source)) {}
  json run() {
    if (text.compare(0, 3, "\xef\xbb\xbf") == 0)
      text.erase(0, 3);
    std::string normal;
    for (std::size_t i = 0; i < text.size(); ++i) {
      if (text[i] == '\r') {
        normal += '\n';
        if (i + 1 < text.size() && text[i + 1] == '\n')
          ++i;
      } else
        normal += text[i];
    }
    text = std::move(normal);
    std::size_t line = 0;
    bool found = false;
    while (line <= text.size()) {
      auto end = text.find('\n', line);
      if (end == text.npos)
        end = text.size();
      auto s = trim(text.substr(line, end - line));
      if (s == "-") {
        pos = end;
        found = true;
        break;
      }
      if (!s.empty()) {
        auto colon = s.find(':');
        if (colon == s.npos)
          fail("文件头应为 key:value。");
        header[trim(s.substr(0, colon))] = trim(s.substr(colon + 1));
      }
      if (end == text.size())
        break;
      line = end + 1;
    }
    if (!found)
      fail("缺少 AFF 文件头分隔符「-」。");
    if (!header.contains("AudioOffset"))
      fail("AudioOffset 必须是数字。");
    number(header["AudioOffset"]);
    json root = {{"id", 0}, {"flags", ""}, {"noinput", false}};
    groups.push_back(root);
    statements(root, false);
    if (std::none_of(events.begin(), events.end(),
                     [](const json &e) { return e["kind"] == "timing"; }))
      fail("缺少 timing 事件。");
    for (auto &g : groups)
      if (!g["noinput"].get<bool>() &&
          (g["flags"].get<std::string>().find("anglex") != std::string::npos ||
           g["flags"].get<std::string>().find("angley") != std::string::npos)) {
        ++warnings["存在旋转事件组；Arc 路径按原始坐标估计"];
        break;
      }
    json ws = json::array();
    for (auto &[message, count] : warnings)
      ws.push_back({{"message", message}, {"count", count}});
    const auto mode = header.value("DesignantMode", std::string("authored"));
    if (header.contains("DesignantMode") && mode != "normal" && mode != "anomaly")
      fail("DesignantMode 必须为 normal 或 anomaly。");
    const auto green_mode = header.value("GreenArcMode", std::string("authored"));
    if (header.contains("GreenArcMode") && green_mode != "normal" && green_mode != "anomaly")
      fail("GreenArcMode 必须为 normal 或 anomaly。");
    for (auto &e : events) {
      if (e.at("kind") != "arc") continue;
      if (header.contains("DesignantMode") && e.value("type", "") == "designant")
        e["noinput"] = mode == "normal";
      if (green_mode == "normal" && e.at("color") == 2 && e.at("type") == "false") {
        e["type"] = "true";
        e["noinput"] = true;
      }
    }
    return {{"header", header}, {"events", events}, {"groups", groups}, {"warnings", ws},
            {"designantMode", mode}, {"greenArcMode", green_mode}};
  }
};
json parse_aff(const std::string &source) {
  if (source.size() > 4 * 1024 * 1024)
    throw std::invalid_argument("AFF exceeds 4 MiB");
  return Parser(source).run();
}
std::array<double, 2> arc_position(const json &e, double time) {
  const double start = e.at("time"), end = e.at("end"),
               t = start == end ? 0 : std::clamp((time - start) / (end - start), 0., 1.);
  const auto curve = e.at("curve").get<std::string>();
  std::string x = "s", y = "s";
  if (curve == "b")
    x = y = "b";
  else if (curve == "si")
    x = "i";
  else if (curve == "so")
    x = "o";
  else if (curve.size() == 4) {
    x = curve.substr(1, 1);
    y = curve.substr(3, 1);
  }
  auto ease = [&](const std::string &k) {
    return k == "i"   ? compat::sin(t * compat::acos(-1.) / 2)
           : k == "o" ? 1 - compat::cos(t * compat::acos(-1.) / 2)
           : k == "b" ? t * t * (3 - 2 * t)
                      : t;
  };
  double x0 = e.at("x0"), x1 = e.at("x1"), y0 = e.at("y0"), y1 = e.at("y1");
  return {x0 + (x1 - x0) * ease(x), (1 + 4.5 * (y0 + (y1 - y0) * ease(y))) / 8.5};
}

} // namespace arcaea
