// モーション CSV (時刻 + 腕・腰の関節角度) を rt/arm_sdk で再生する。
// 脚は Unitree の歩行制御のまま、上半身だけを上書きする (中レベル制御)。
//
//   1. CSV を検査する (形式・角度の範囲・速さ)。1 つでも問題があれば動かさない
//   2. 歩行制御中 (fsm_id 500/501/801) かを確認する
//   3. 今の姿勢を保ったまま、重みを 0→1 に上げて制御を受け取る
//   4. 今の姿勢から CSV の 1 行目へゆっくり動く
//   5. CSV を 50Hz で再生する (--speed 0.5 なら行の間を補間して半分の速さ)
//   6. 最後の姿勢を保ったまま、重みを 1→0 に下げて制御を返す
// Ctrl+C・状態の途絶・追従のずれ過ぎ のときは、その場で 6 に進む。
// CSV の値には符号反転もオフセットも掛けない。
//
// usage: ./bin/g1_motion_player <iface> <motion.csv> [options]
//   --speed <0.1..1.0>  再生の速さの倍率 (既定 1.0)
//   --dof29             29 自由度機 (手首ピッチ・ヨー、腰ロール・ピッチの列も受け付ける)
//   --dry-run           CSV の検査だけ行い、ロボットには何も送らない
//   --yes               実行前の確認を省く
//   --dq-ff             目標の角速度も送る (追従の遅れが減る。既定は公式サンプルと同じ dq=0)
//   --skip-fsm-check    歩行制御中かの確認を省く

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

#include "common/g1_joints.hpp"
#include "common/motion_csv.hpp"

using namespace unitree::robot;
using unitree_hg::msg::dds_::LowCmd_;
using unitree_hg::msg::dds_::LowState_;
using Clock = std::chrono::steady_clock;

constexpr int kWeightIndex = 29;        // rt/arm_sdk では motor_cmd[29].q が重み (0〜1)
constexpr float kKp = 60.f;             // 公式サンプル g1_arm7_sdk_dds_example と同じ
constexpr float kKd = 1.5f;
constexpr double kTakeoverSec = 2.0;    // 重みを 0→1 に上げる時間
constexpr double kReleaseSec = 2.0;     // 重みを 1→0 に下げる時間
constexpr double kApproachSpeed = 0.5;  // 1 行目へ向かうときの平均の速さ [rad/s]
constexpr double kApproachMinSec = 1.0;
constexpr double kStateTimeoutSec = 0.2;  // rt/lowstate がこれだけ途絶えたら中断
constexpr double kMaxTrackErr = 0.6;      // 目標と実際の差がこれを超えたら中断 [rad]

static std::atomic<bool> g_stop{false};
static void OnSignal(int) { g_stop = true; }

// rt/lowstate の最新値
struct StateBuffer {
  std::mutex mutex;
  std::array<double, g1lab::kNumJoints> q{};
  Clock::time_point stamp{};
  bool received = false;

  void Set(const LowState_ &s) {
    std::lock_guard<std::mutex> lock(mutex);
    for (int i = 0; i < g1lab::kNumJoints; ++i) q[i] = s.motor_state()[i].q();
    stamp = Clock::now();
    received = true;
  }
  // 最新の関節角度を返す。戻り値は受信からの経過秒 (未受信なら大きな値)
  double Get(std::array<double, g1lab::kNumJoints> &out) {
    std::lock_guard<std::mutex> lock(mutex);
    out = q;
    return received ? std::chrono::duration<double>(Clock::now() - stamp).count() : 1e9;
  }
};

struct Options {
  std::string iface, csv;
  double speed = 1.0;
  bool dof29 = false, dry_run = false, yes = false, dq_ff = false, skip_fsm_check = false;
};

static int Usage(const char *prog) {
  std::cout << "Usage: " << prog << " <iface> <motion.csv> [--speed 0.1..1.0] [--dof29] [--dry-run] [--yes]"
            << " [--dq-ff] [--skip-fsm-check]" << std::endl;
  return 1;
}

static bool ParseArgs(int argc, char **argv, Options &o) {
  std::vector<std::string> positional;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--speed" && i + 1 < argc) {
      try {
        o.speed = std::stod(argv[++i]);
      } catch (...) {
        return false;
      }
    } else if (a == "--dof29") o.dof29 = true;
    else if (a == "--dry-run") o.dry_run = true;
    else if (a == "--yes") o.yes = true;
    else if (a == "--dq-ff") o.dq_ff = true;
    else if (a == "--skip-fsm-check") o.skip_fsm_check = true;
    else if (a.rfind("--", 0) == 0) return false;
    else positional.push_back(a);
  }
  if (positional.size() != 2) return false;
  o.iface = positional[0];
  o.csv = positional[1];
  if (!(o.speed >= 0.1 && o.speed <= 1.0)) {
    std::cerr << "--speed は 0.1 〜 1.0 で指定してください" << std::endl;
    return false;
  }
  return true;
}

// 指令の送信・記録・中断の判定をまとめたもの。Tick() を 20ms ごとに呼ぶ
class Player {
 public:
  Player(const g1lab::Motion &motion, const Options &opt, StateBuffer &state)
      : motion_(motion), opt_(opt), state_(state), publisher_("rt/arm_sdk") {
    publisher_.InitChannel();
    next_ = Clock::now();
  }

  // q_des (CSV の列順) と重みを送り、次の周期まで待つ。false を返したら中断して Release() へ
  bool Tick(const std::vector<double> &q_des, const std::vector<double> &dq_des, double weight, bool check_error,
            double t_log) {
    std::array<double, g1lab::kNumJoints> q_now{};
    const double age = state_.Get(q_now);

    LowCmd_ cmd;
    cmd.motor_cmd().at(kWeightIndex).q(static_cast<float>(weight));
    for (size_t c = 0; c < motion_.joints.size(); ++c) {
      auto &m = cmd.motor_cmd().at(motion_.joints[c]->motor);
      m.q(static_cast<float>(q_des[c]));
      m.dq(static_cast<float>(dq_des[c]));
      m.kp(kKp);
      m.kd(kKd);
      m.tau(0.f);
    }
    publisher_.Write(cmd);
    weight_ = weight;
    last_q_des_ = q_des;

    std::vector<double> row{t_log, weight};
    row.insert(row.end(), q_des.begin(), q_des.end());
    for (size_t c = 0; c < motion_.joints.size(); ++c) {
      const double q = q_now[motion_.joints[c]->motor];
      row.push_back(q);
      const double err = std::fabs(q_des[c] - q);
      if (check_error && err > max_err_[c]) max_err_[c] = err;
      if (check_error && err > kMaxTrackErr && reason_.empty())
        reason_ = std::string("目標と実際の角度の差が大きすぎます: ") + motion_.joints[c]->name;
    }
    log_.push_back(std::move(row));

    if (reason_.empty() && age > kStateTimeoutSec) reason_ = "rt/lowstate が途絶えました";
    if (reason_.empty() && g_stop) reason_ = "中断の合図 (Ctrl+C) を受けました";

    next_ += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(g1lab::kMotionDt));
    std::this_thread::sleep_until(next_);
    return reason_.empty();
  }

  // 最後に送った姿勢を保ったまま、重みを今の値から 0 まで下げる
  void Release() {
    const std::vector<double> zero(motion_.joints.size(), 0.0);
    const std::vector<double> hold = last_q_des_;
    const double w0 = weight_;
    const int steps = std::max(1, static_cast<int>(kReleaseSec * w0 / g1lab::kMotionDt));
    const std::string keep = reason_;  // 返している最中の Ctrl+C などで手順を変えない
    for (int k = 1; k <= steps; ++k) Tick(hold, zero, w0 * (1.0 - static_cast<double>(k) / steps), false, -1.0);
    for (int k = 0; k < 5; ++k) Tick(hold, zero, 0.0, false, -1.0);
    reason_ = keep;
  }

  const std::string &reason() const { return reason_; }
  void ResetErrorStats() { max_err_.assign(motion_.joints.size(), 0.0); }
  const std::vector<double> &max_err() const { return max_err_; }

  // 目標と実際の角度を CSV に保存する (t < 0 の行は再生の前後)
  void SaveLog(const std::string &path) const {
    std::ofstream out(path);
    if (!out) {
      std::cerr << "ログを保存できません: " << path << " (logs/ ディレクトリはありますか?)" << std::endl;
      return;
    }
    out << "t,weight";
    for (const char *prefix : {"des_", "act_"})
      for (const auto *j : motion_.joints) out << ',' << prefix << j->name;
    out << '\n';
    for (const auto &row : log_) {
      for (size_t i = 0; i < row.size(); ++i) out << (i ? "," : "") << row[i];
      out << '\n';
    }
    std::cout << "ログ: " << path << " (" << log_.size() << " 行)" << std::endl;
  }

 private:
  const g1lab::Motion &motion_;
  const Options &opt_;
  StateBuffer &state_;
  ChannelPublisher<LowCmd_> publisher_;
  Clock::time_point next_;
  double weight_ = 0.0;
  std::vector<double> last_q_des_;
  std::vector<double> max_err_;
  std::vector<std::vector<double>> log_;
  std::string reason_;
};

static std::string LogPath() {
  char buf[64];
  std::time_t now = std::time(nullptr);
  std::strftime(buf, sizeof(buf), "../logs/motion_%Y%m%d_%H%M%S.csv", std::localtime(&now));
  return buf;
}

int main(int argc, char **argv) {
  Options opt;
  if (!ParseArgs(argc, argv, opt)) return Usage(argv[0]);

  // 1. CSV の検査
  const g1lab::Motion motion = g1lab::LoadMotionCsv(opt.csv, opt.dof29);
  std::cout << "CSV: " << opt.csv << std::endl;
  g1lab::PrintMotionReport(motion);
  if (!motion.ok()) {
    std::cerr << "CSV に問題があるので再生しません。" << std::endl;
    return 1;
  }
  const double play_sec = motion.duration() / opt.speed;
  std::printf("再生: 速さ %.2f 倍 / %.1f 秒 / kp %.0f kd %.1f / dq %s\n", opt.speed, play_sec, kKp, kKd,
              opt.dq_ff ? "目標の角速度を送る" : "0");
  if (opt.dry_run) {
    std::cout << "--dry-run: ロボットには何も送っていません。" << std::endl;
    return 0;
  }

  // 2. 状態の受信と FSM の確認
  ChannelFactory::Instance()->Init(0, opt.iface);
  StateBuffer state;
  ChannelSubscriber<LowState_> subscriber("rt/lowstate");
  subscriber.InitChannel([&](const void *msg) { state.Set(*static_cast<const LowState_ *>(msg)); }, 1);

  std::array<double, g1lab::kNumJoints> q_now{};
  for (int i = 0; i < 30 && state.Get(q_now) > kStateTimeoutSec; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (state.Get(q_now) > kStateTimeoutSec) {
    std::cerr << "rt/lowstate を受信できません。ネットワーク IF (" << opt.iface << ") を確認してください。" << std::endl;
    return 2;
  }

  if (!opt.skip_fsm_check) {
    unitree::robot::g1::LocoClient loco;
    loco.Init();
    loco.SetTimeout(3.f);
    int fsm_id = -1;
    const int32_t ret = loco.GetFsmId(fsm_id);
    if (ret != 0) {
      std::cerr << "fsm_id を取得できません (code " << ret << ")。" << std::endl;
      return 2;
    }
    if (fsm_id != 500 && fsm_id != 501 && fsm_id != 801) {
      std::cerr << "fsm_id=" << fsm_id << " です。rt/arm_sdk は歩行制御中 (500/501/801) だけ効きます。"
                << "g1_loco_cli で start してください。" << std::endl;
      return 2;
    }
    std::cout << "fsm_id=" << fsm_id << " (歩行制御中)" << std::endl;
  }

  if (!opt.yes) {
    std::cout << "⚠️  腕と腰が動きます。周囲 2m に人・物が無いこと、リモコンで停止できることを確認してください。\n"
              << "   再生しますか? (yes/no): " << std::flush;
    std::string ans;
    std::getline(std::cin, ans);
    if (ans != "yes") {
      std::cout << "中止しました。" << std::endl;
      return 0;
    }
  }
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);
  std::signal(SIGHUP, OnSignal);  // SSH が切れたときも制御を返してから終わる

  // 今の姿勢 (CSV の列順)
  const size_t n = motion.joints.size();
  state.Get(q_now);
  std::vector<double> q_start(n), zero(n, 0.0);
  for (size_t c = 0; c < n; ++c) q_start[c] = q_now[motion.joints[c]->motor];

  Player player(motion, opt, state);
  player.ResetErrorStats();
  bool ok = true;

  // 3. 今の姿勢を保ったまま制御を受け取る
  std::cout << "制御を受け取ります (" << kTakeoverSec << " 秒)" << std::endl;
  const int takeover_steps = static_cast<int>(kTakeoverSec / g1lab::kMotionDt);
  for (int k = 1; ok && k <= takeover_steps; ++k)
    ok = player.Tick(q_start, zero, static_cast<double>(k) / takeover_steps, false, -1.0);

  // 4. CSV の 1 行目へ動く (始めと終わりをなめらかにする)
  const std::vector<double> &q_first = motion.rows.front();
  double max_diff = 0.0;
  for (size_t c = 0; c < n; ++c) max_diff = std::max(max_diff, std::fabs(q_first[c] - q_start[c]));
  const double approach_sec = std::max(kApproachMinSec, max_diff / kApproachSpeed);
  if (ok) std::printf("1 行目の姿勢へ動きます (%.1f 秒)\n", approach_sec);
  const int approach_steps = static_cast<int>(approach_sec / g1lab::kMotionDt);
  std::vector<double> q_des(n), dq_des(n, 0.0);
  for (int k = 1; ok && k <= approach_steps; ++k) {
    const double s = 0.5 - 0.5 * std::cos(M_PI * k / approach_steps);
    for (size_t c = 0; c < n; ++c) q_des[c] = q_start[c] + (q_first[c] - q_start[c]) * s;
    ok = player.Tick(q_des, zero, 1.0, true, -1.0);
  }

  // 5. 再生
  if (ok) {
    player.ResetErrorStats();
    std::cout << ">>> t=0 再生開始" << std::endl;
  }
  const int play_steps = static_cast<int>(std::ceil(play_sec / g1lab::kMotionDt - 1e-9));
  for (int k = 0; ok && k <= play_steps; ++k) {
    const double t = k * g1lab::kMotionDt * opt.speed;  // CSV 上の時刻
    q_des = motion.Sample(t);
    if (opt.dq_ff) {
      const std::vector<double> q_next = motion.Sample(t + g1lab::kMotionDt * opt.speed);
      for (size_t c = 0; c < n; ++c) dq_des[c] = (q_next[c] - q_des[c]) / g1lab::kMotionDt;
    }
    ok = player.Tick(q_des, dq_des, 1.0, true, t);
  }
  if (ok) std::cout << ">>> 再生終了" << std::endl;
  else std::cout << "中断: " << player.reason() << std::endl;

  // 6. 制御を返す
  std::cout << "制御を返します" << std::endl;
  player.Release();

  if (!player.max_err().empty()) {
    std::cout << "目標と実際の角度の差の最大 [rad]:" << std::endl;
    for (size_t c = 0; c < n; ++c) std::printf("  %-22s %.3f\n", motion.joints[c]->name, player.max_err()[c]);
  }
  player.SaveLog(LogPath());
  return ok ? 0 : 3;
}
