// Headless UTTG teleoperation demo (replication helper, not upstream code).
//
// A simulated teleoperator streams noisy 7-DoF joint targets for a Franka
// Research 3 at a low rate (30 Hz): a 0.5 Hz sine motion on all joints, a
// sudden 0.4 rad jump of joint 1 at t = 2.5 s, then a 4 s hold. The targets
// are fed to ArmServoModeInterface::servoToPoint (UTTG "Trajectory" method)
// and every command UTTG sends to the simulated robot (sendFunc, called at the
// desired 200 Hz rate) is recorded and checked:
//   * all commands inside the joint position limits,
//   * joint velocities (10 ms central differences) within 1.05 x the limits,
//   * the last command equals the final target (error < 1e-3 rad).
// Accelerations and tracking delay are reported for information. As a
// baseline, the raw input sent as-is at 200 Hz (zero-order hold, what a
// pass-through servo would command) is analysed the same way.
//
// Usage: uttg_teleop_demo <config_dir> [noise_std_rad=0.001]
//        (<config_dir> needs servo.yml, planner_franka_research_3.yml and
//        kinematics_franka_research_3.yml)
// Set UTTG_DEMO_OUT=<dir> to also write teleop_input.csv / uttg_commands.csv.

#include <imc/bot_servo/ArmServoModeInterface.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr int kDof = 7;
constexpr double kServoRate = 30.0;     // teleoperation input rate [Hz]
constexpr double kDesiredRate = 200.0;  // robot command rate [Hz]
constexpr double kMoveTime = 5.0;       // [s] of motion, followed by a hold
constexpr double kHoldTime = 4.0;
const double kPi = std::acos(-1.0);

// Franka Research 3 limits (same as kinematics_franka_research_3.yml)
const std::vector<double> kQMax = {2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159};
const std::vector<double> kQMin = {-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159};
const std::vector<double> kDqMax = {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
const std::vector<double> kDdqMax = {10, 10, 10, 10, 10, 10, 10};
const std::vector<double> kReady = {0.0, -kPi / 4, 0.0, -3 * kPi / 4, 0.0, kPi / 2, kPi / 4};

using Joint = std::vector<double>;

std::vector<Joint> makeTeleopStream(double noiseStd) {
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, noiseStd);
  std::vector<Joint> stream;
  const int moving = static_cast<int>(kMoveTime * kServoRate);
  const int hold = static_cast<int>(kHoldTime * kServoRate);
  Joint last;
  for (int k = 0; k < moving + hold; ++k) {
    if (k < moving) {
      const double t = k / kServoRate;
      Joint q(kDof);
      for (int j = 0; j < kDof; ++j) {
        q[j] = kReady[j] + 0.3 * std::sin(2 * kPi * 0.5 * t + 0.3 * j) - 0.3 * std::sin(0.3 * j) +
               noise(rng);
      }
      if (t >= 2.5) q[0] += 0.4;  // operator "jump": 0.4 rad in one 33 ms step
      last = q;
    }
    stream.push_back(last);
  }
  return stream;
}

struct Stats {
  size_t n = 0;
  double maxVelRatio = 0;  // max_j max_k |dq_j| / dq_max_j   (10 ms central differences)
  double accP99Ratio = 0;  // 99th percentile of |ddq_j| / ddq_max_j (40 ms windows)
  double accMaxRatio = 0;  // max of |ddq_j| / ddq_max_j (40 ms windows)
  double finalErr = 0;     // max abs error of the last command vs the final target
  bool inLimits = true;
};

Stats analyze(const std::vector<Joint>& cmds, double dt, const Joint& finalTarget) {
  Stats s;
  s.n = cmds.size();
  // The 200 Hz sender and the trajectory sampler inside UTTG are two
  // unsynchronized loops, so single-sample differences contain sampling
  // jitter; velocities use 10 ms and accelerations 40 ms windows.
  const size_t w = std::max<size_t>(1, static_cast<size_t>(std::lround(0.04 / dt)));
  std::vector<double> acc;
  for (size_t k = 0; k < cmds.size(); ++k) {
    for (int j = 0; j < kDof; ++j) {
      if (cmds[k][j] > kQMax[j] + 1e-6 || cmds[k][j] < kQMin[j] - 1e-6) s.inLimits = false;
      if (k >= 2) {
        const double v = (cmds[k][j] - cmds[k - 2][j]) / (2 * dt);
        s.maxVelRatio = std::max(s.maxVelRatio, std::fabs(v) / kDqMax[j]);
      }
      if (k >= 2 * w) {
        const double a = (cmds[k][j] - 2 * cmds[k - w][j] + cmds[k - 2 * w][j]) / (w * w * dt * dt);
        acc.push_back(std::fabs(a) / kDdqMax[j]);
      }
    }
  }
  if (!acc.empty()) {
    std::sort(acc.begin(), acc.end());
    s.accMaxRatio = acc.back();
    s.accP99Ratio = acc[static_cast<size_t>(0.99 * (acc.size() - 1))];
  }
  if (!cmds.empty()) {
    for (int j = 0; j < kDof; ++j)
      s.finalErr = std::max(s.finalErr, std::fabs(cmds.back()[j] - finalTarget[j]));
  }
  return s;
}

// Zero-order hold of the 30 Hz input at the 200 Hz command rate.
std::vector<Joint> zeroOrderHold(const std::vector<Joint>& stream) {
  std::vector<Joint> out;
  const size_t n = static_cast<size_t>(stream.size() * kDesiredRate / kServoRate);
  for (size_t k = 0; k < n; ++k)
    out.push_back(stream[std::min(stream.size() - 1, static_cast<size_t>(k * kServoRate / kDesiredRate))]);
  return out;
}

// Delay (s) that best aligns the command stream with the input on joints 2..7
// (no jump) inside [t0, t1], searched in 5 ms steps over [0, 2] s.
double estimateLag(const std::vector<Joint>& cmds, double dt, const std::vector<Joint>& input, double t0,
                   double t1) {
  double best = 0, bestErr = 1e9;
  for (double lag = 0; lag <= 2.0; lag += 0.005) {
    double err = 0;
    int n = 0;
    for (size_t k = 0; k < cmds.size(); ++k) {
      const double t = k * dt - lag;
      if (t < t0 || t > t1) continue;
      const size_t i = std::min(input.size() - 1, static_cast<size_t>(t * kServoRate));
      for (int j = 1; j < kDof; ++j) err += std::pow(cmds[k][j] - input[i][j], 2);
      ++n;
    }
    if (n > 0 && err / n < bestErr) {
      bestErr = err / n;
      best = lag;
    }
  }
  return best;
}

std::vector<Joint> runServo(const std::string& servoYaml, const std::vector<Joint>& stream, bool& ok) {
  std::vector<Joint> sent;
  std::mutex m;
  ok = true;
  {
    ArmServoModeInterface servo;
    auto ret = servo.init(
        servoYaml, []() { return kReady; },
        [&](const std::vector<double>& cmd) {
          std::lock_guard<std::mutex> lk(m);
          sent.push_back(cmd);
          return std::make_pair(0, std::string("ok"));
        });
    std::printf("[demo] init(%s) -> %d %s\n", servoYaml.c_str(), ret.first, ret.second.c_str());
    if (ret.first != 0) {
      ok = false;
      return sent;
    }
    ServoInterfaceParameters p;
    p.servo_rate = kServoRate;
    p.desired_rate = kDesiredRate;
    p.considerLimits = true;
    servo.setServoParams(p);

    auto next = std::chrono::steady_clock::now();
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / kServoRate));
    int rejected = 0;
    for (const auto& q : stream) {
      auto r = servo.servoToPoint(q);
      if (r.first != 0) ++rejected;
      next += period;
      std::this_thread::sleep_until(next);
    }
    // stop streaming: the UTTG watchdog ends servo mode after 3 missed periods
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    std::printf("[demo] servoToPoint calls=%zu rejected=%d\n", stream.size(), rejected);
  }
  std::lock_guard<std::mutex> lk(m);
  return sent;
}

void dumpCsv(const std::string& name, const std::vector<Joint>& cmds, double dt) {
  const char* out = std::getenv("UTTG_DEMO_OUT");
  if (out == nullptr || cmds.empty()) return;
  std::ofstream f(std::string(out) + "/" + name + ".csv");
  f << "t";
  for (int j = 0; j < kDof; ++j) f << ",q" << j + 1;
  f << "\n";
  for (size_t k = 0; k < cmds.size(); ++k) {
    f << k * dt;
    for (double v : cmds[k]) f << "," << v;
    f << "\n";
  }
}

void printStats(const char* name, const Stats& s) {
  std::printf("[demo] %-28s commands=%4zu max|dq|/dq_max=%6.3f |ddq|/ddq_max p99=%6.2f max=%6.2f "
              "final_err=%.1e rad in_limits=%s\n",
              name, s.n, s.maxVelRatio, s.accP99Ratio, s.accMaxRatio, s.finalErr, s.inLimits ? "yes" : "no");
}

}  // namespace

int main(int argc, char** argv) {
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  const std::string dir = argc > 1 ? argv[1] : ".";
  const double noiseStd = argc > 2 ? std::atof(argv[2]) : 0.001;
  const auto stream = makeTeleopStream(noiseStd);
  const Joint& finalTarget = stream.back();
  std::printf("[demo] teleop stream: %zu targets at %.0f Hz, FR3 7-DoF, noise %.1f mrad, "
              "0.4 rad jump of joint 1 at t=2.5 s, %.0f s hold\n",
              stream.size(), kServoRate, noiseStd * 1e3, kHoldTime);

  const auto raw = zeroOrderHold(stream);
  const Stats sr = analyze(raw, 1.0 / kDesiredRate, finalTarget);
  printStats("raw input @200Hz (pass-through)", sr);
  dumpCsv("teleop_input", stream, 1.0 / kServoRate);

  bool ok = false;
  const auto uttg = runServo(dir + "/servo.yml", stream, ok);
  const Stats su = analyze(uttg, 1.0 / kDesiredRate, finalTarget);
  printStats("UTTG output @200Hz", su);
  dumpCsv("uttg_commands", uttg, 1.0 / kDesiredRate);
  std::printf("[demo] UTTG tracking delay (joints 2-7): %.3f s before the jump (t=0.5-2.4 s), "
              "%.3f s after it (t=3.8-5.0 s)\n",
              estimateLag(uttg, 1.0 / kDesiredRate, stream, 0.5, 2.4),
              estimateLag(uttg, 1.0 / kDesiredRate, stream, 3.8, 5.0));

  const bool nOk = su.n > static_cast<size_t>(kMoveTime * kDesiredRate);
  const bool velOk = su.maxVelRatio <= 1.05;
  const bool errOk = su.finalErr < 1e-3;
  const bool pass = ok && nOk && su.inLimits && velOk && errOk;
  std::printf("[demo] checks: init=%s commands>%d=%s in_limits=%s vel<=1.05*limit=%s final_err<1e-3=%s "
              "(raw input exceeds vel limit by %.1fx)\n",
              ok ? "ok" : "FAIL", static_cast<int>(kMoveTime * kDesiredRate), nOk ? "ok" : "FAIL",
              su.inLimits ? "ok" : "FAIL", velOk ? "ok" : "FAIL", errOk ? "ok" : "FAIL", sr.maxVelRatio);
  std::printf("[demo] RESULT: %s\n", pass ? "PASS" : "FAIL");
  return pass ? 0 : 1;
}
