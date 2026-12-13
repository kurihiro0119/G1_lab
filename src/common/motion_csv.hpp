// モーション CSV (時刻 + 関節角度) の読み込みと検査。SDK に依存しない。
//
// CSV の形:
//   1 行目  ヘッダ  t,waist.yaw,left.shoulder_pitch,...   (列の対応は名前で決める。並び順は自由だが、
//                  機体にある腕・腰の関節は全部そろえる: 23 自由度機は 11 列、29 自由度機は 17 列)
//   2 行目〜 時刻 [s] (0 から 0.02 刻み) と各関節の目標角度 [rad]
//
// 関節表・上限は tools/check_motion_csv.py と同じ値にしておくこと。
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace g1lab {

constexpr double kMotionDt = 0.02;         // CSV の刻み = 指令周期 [s] (50Hz)
constexpr double kMotionDtTol = 1e-4;      // 刻みの許容誤差 [s]
constexpr double kLimitMargin = 0.05;      // 可動範囲の両端から狭める量 [rad]
constexpr double kMaxJointSpeed = 3.0;     // 関節の速さの上限 [rad/s]
constexpr double kSpeedTol = 1e-6;         // 上限ちょうどの値を丸め誤差で落とさないための余裕
constexpr double kRestPoseTol = 0.02;      // 最初と最後の行を「全列 0」とみなす幅 [rad]

struct MotionJoint {
  const char *name;  // CSV の列名
  int motor;         // motor_cmd[] の添字
  double lo, hi;     // 設計上の可動範囲 [rad] (G1 URDF)
  bool in_23dof;     // 23 自由度機 (腕 5 軸・腰 1 軸) にあるか
};

constexpr std::array<MotionJoint, 17> kMotionJoints = {{
    {"waist.yaw", 12, -2.618, 2.618, true},
    {"waist.roll", 13, -0.52, 0.52, false},
    {"waist.pitch", 14, -0.52, 0.52, false},
    {"left.shoulder_pitch", 15, -3.089, 2.670, true},
    {"left.shoulder_roll", 16, -1.588, 2.251, true},
    {"left.shoulder_yaw", 17, -2.618, 2.618, true},
    {"left.elbow", 18, -1.047, 2.094, true},
    {"left.wrist_roll", 19, -1.972, 1.972, true},
    {"left.wrist_pitch", 20, -1.614, 1.614, false},
    {"left.wrist_yaw", 21, -1.614, 1.614, false},
    {"right.shoulder_pitch", 22, -3.089, 2.670, true},
    {"right.shoulder_roll", 23, -2.251, 1.588, true},
    {"right.shoulder_yaw", 24, -2.618, 2.618, true},
    {"right.elbow", 25, -1.047, 2.094, true},
    {"right.wrist_roll", 26, -1.972, 1.972, true},
    {"right.wrist_pitch", 27, -1.614, 1.614, false},
    {"right.wrist_yaw", 28, -1.614, 1.614, false},
}};

struct JointStats {
  double q_min = 0, q_max = 0;
  double v_max = 0;    // 隣り合う行の差から求めた速さの最大 [rad/s]
  double t_v_max = 0;  // その時刻 [s]
};

struct Motion {
  std::vector<const MotionJoint *> joints;  // CSV の列順
  std::vector<std::vector<double>> rows;    // rows[行][列] = 角度 [rad]
  std::vector<JointStats> stats;            // joints と同じ並び
  std::vector<std::string> errors;          // 1 つでもあれば再生しない
  std::vector<std::string> warnings;

  bool ok() const { return errors.empty(); }
  double duration() const { return rows.empty() ? 0.0 : (rows.size() - 1) * kMotionDt; }

  // 時刻 t [s] の角度 (行の間は線形補間、範囲外は端の行)
  std::vector<double> Sample(double t) const {
    const double x = std::clamp(t / kMotionDt, 0.0, static_cast<double>(rows.size() - 1));
    const size_t i = std::min(static_cast<size_t>(x), rows.size() - 1);
    const size_t j = std::min(i + 1, rows.size() - 1);
    const double a = x - static_cast<double>(i);
    std::vector<double> q(joints.size());
    for (size_t c = 0; c < q.size(); ++c) q[c] = rows[i][c] * (1.0 - a) + rows[j][c] * a;
    return q;
  }
};

namespace motion_detail {

inline std::string Trim(std::string s) {
  const char *ws = " \t\r\n";
  s.erase(0, s.find_first_not_of(ws));
  s.erase(s.find_last_not_of(ws) + 1);
  return s;
}

inline std::vector<std::string> Split(const std::string &line) {
  std::vector<std::string> cells;
  std::string cell;
  std::istringstream is(line);
  while (std::getline(is, cell, ',')) cells.push_back(Trim(cell));
  if (!line.empty() && line.back() == ',') cells.emplace_back();
  return cells;
}

inline bool ParseDouble(const std::string &s, double &out) {
  if (s.empty()) return false;
  char *end = nullptr;
  out = std::strtod(s.c_str(), &end);
  return end == s.c_str() + s.size() && std::isfinite(out);
}

inline std::string Fmt(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
inline std::string Fmt(const char *fmt, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  return buf;
}

}  // namespace motion_detail

// CSV を読み、形式・角度の範囲・速さを検査する。問題は Motion::errors / warnings に入る。
// dof29 = false のときは 23 自由度機にない関節の列をエラーにする。
inline Motion LoadMotionCsv(const std::string &path, bool dof29) {
  using namespace motion_detail;
  constexpr size_t kMaxListed = 20;  // 同じ種類のエラーを並べすぎない
  Motion m;
  auto error = [&](const std::string &s) {
    if (m.errors.size() < kMaxListed) m.errors.push_back(s);
    else if (m.errors.size() == kMaxListed) m.errors.push_back("… (エラーが多いので以降は省略)");
  };

  std::ifstream in(path);
  if (!in) {
    error("ファイルを開けません: " + path);
    return m;
  }
  std::string line;
  if (!std::getline(in, line)) {
    error("空のファイルです");
    return m;
  }
  if (line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);  // BOM

  // --- ヘッダ ---
  const auto header = Split(Trim(line));
  if (header.empty() || header[0] != "t") error("1 列目は時刻の列 't' にしてください (今は '" + (header.empty() ? "" : header[0]) + "')");
  for (size_t c = 1; c < header.size(); ++c) {
    const auto it = std::find_if(kMotionJoints.begin(), kMotionJoints.end(),
                                 [&](const MotionJoint &j) { return header[c] == j.name; });
    if (it == kMotionJoints.end()) {
      error("知らない列名です: '" + header[c] + "'");
      continue;
    }
    if (std::find(m.joints.begin(), m.joints.end(), &*it) != m.joints.end()) {
      error("列名が重複しています: " + header[c]);
      continue;
    }
    if (!dof29 && !it->in_23dof) {
      error("23 自由度機にない関節です: " + header[c] + " (29 自由度機なら --dof29)");
      continue;
    }
    m.joints.push_back(&*it);
  }
  if (!m.ok()) return m;
  for (const auto &j : kMotionJoints)
    if ((dof29 || j.in_23dof) && std::find(m.joints.begin(), m.joints.end(), &j) == m.joints.end())
      error(std::string("列が足りません: ") + j.name);  // 列のない関節は重み 1 の間 kp=0 になり脱力するため
  if (!m.ok()) return m;

  // --- データ行 ---
  const size_t ncol = m.joints.size();
  int line_no = 1;
  while (std::getline(in, line)) {
    ++line_no;
    if (Trim(line).empty()) continue;
    const auto cells = Split(Trim(line));
    if (cells.size() != ncol + 1) {
      error(Fmt("%d 行目: 列の数が %zu 個です (ヘッダは %zu 個)", line_no, cells.size(), ncol + 1));
      continue;
    }
    double t = 0;
    std::vector<double> q(ncol);
    bool parsed = ParseDouble(cells[0], t);
    for (size_t c = 0; c < ncol && parsed; ++c) parsed = ParseDouble(cells[c + 1], q[c]);
    if (!parsed) {
      error(Fmt("%d 行目: 数値として読めない値があります", line_no));
      continue;
    }
    const double expected = m.rows.size() * kMotionDt;
    if (std::fabs(t - expected) > kMotionDtTol)
      error(Fmt("%d 行目: 時刻が %.4f です (0 から %.2f 秒刻みなら %.4f)", line_no, t, kMotionDt, expected));
    m.rows.push_back(std::move(q));
  }
  if (m.rows.size() < 2) error("データが 2 行以上必要です");
  if (!m.ok()) return m;

  // --- 角度の範囲と速さ ---
  m.stats.resize(ncol);
  for (size_t c = 0; c < ncol; ++c) {
    const MotionJoint &j = *m.joints[c];
    const double lo = j.lo + kLimitMargin, hi = j.hi - kLimitMargin;
    JointStats &s = m.stats[c];
    s.q_min = s.q_max = m.rows[0][c];
    int out_of_range = 0, too_fast = 0;
    for (size_t r = 0; r < m.rows.size(); ++r) {
      const double q = m.rows[r][c];
      s.q_min = std::min(s.q_min, q);
      s.q_max = std::max(s.q_max, q);
      if ((q < lo || q > hi) && out_of_range++ == 0)
        error(Fmt("%s: t=%.2f で %+.4f rad。範囲 %+.3f … %+.3f の外です", j.name, r * kMotionDt, q, lo, hi));
      if (r == 0) continue;
      const double v = std::fabs(q - m.rows[r - 1][c]) / kMotionDt;
      if (v > s.v_max) {
        s.v_max = v;
        s.t_v_max = r * kMotionDt;
      }
      if (v > kMaxJointSpeed + kSpeedTol && too_fast++ == 0)
        error(Fmt("%s: t=%.2f で %.2f rad/s。上限 %.1f rad/s を超えています", j.name, r * kMotionDt, v, kMaxJointSpeed));
    }
    if (out_of_range > 1) error(Fmt("%s: 範囲外の行が全部で %d 行あります", j.name, out_of_range));
    if (too_fast > 1) error(Fmt("%s: 速すぎる行が全部で %d 行あります", j.name, too_fast));
    if (std::fabs(m.rows.front()[c]) > kRestPoseTol)
      m.warnings.push_back(Fmt("%s: 最初の行が 0 ではありません (%+.4f)", j.name, m.rows.front()[c]));
    if (std::fabs(m.rows.back()[c]) > kRestPoseTol)
      m.warnings.push_back(Fmt("%s: 最後の行が 0 ではありません (%+.4f)", j.name, m.rows.back()[c]));
  }
  return m;
}

// 検査結果を表にして出す
inline void PrintMotionReport(const Motion &m, std::FILE *out = stdout) {
  if (!m.rows.empty())
    std::fprintf(out, "行数 %zu  長さ %.2f 秒  関節 %zu 個\n", m.rows.size(), m.duration(), m.joints.size());
  if (!m.stats.empty()) {
    std::fprintf(out, "  %-22s %5s %9s %9s %9s %8s\n", "関節", "番号", "最小", "最大", "最大速さ", "その時刻");
    for (size_t c = 0; c < m.joints.size(); ++c)
      std::fprintf(out, "  %-22s %5d %+9.3f %+9.3f %9.2f %8.2f\n", m.joints[c]->name, m.joints[c]->motor,
                   m.stats[c].q_min, m.stats[c].q_max, m.stats[c].v_max, m.stats[c].t_v_max);
  }
  for (const auto &w : m.warnings) std::fprintf(out, "WARN  %s\n", w.c_str());
  for (const auto &e : m.errors) std::fprintf(out, "FAIL  %s\n", e.c_str());
  std::fprintf(out, "RESULT: %s\n", !m.ok() ? "FAIL" : m.warnings.empty() ? "OK" : "WARN");
}

}  // namespace g1lab
