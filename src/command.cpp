#include "huayan_ros2_control/command.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>
#include <cmath>
#include <vector>
#include "HR_Pro.h"

namespace huayan_ros2_control
{
namespace
{
std::atomic_flag in_use[2] = {ATOMIC_FLAG_INIT, ATOMIC_FLAG_INIT};

JointsData emptySample()
{
  JointsData data{};
  std::fill_n(data.dJoint, MaxJointNums, NAN);
  return data;
}
}  // namespace

HY7FeedbackSession::~HY7FeedbackSession()
{
  disconnect();
}

bool HY7FeedbackSession::check(const char * operation, int code)
{
  operation_ = operation;
  error_ = code;
  return code == 0;
}

bool HY7FeedbackSession::init(const std::string & host)
{
  if (in_use[box_].test_and_set()) {return check("BoxID already in use", -1);}
  connected_ = check("Connect", HRIF_Connect(box_, host.c_str(), 10003));
  if (!connected_) {in_use[box_].clear();}
  return connected_;
}

bool HY7FeedbackSession::disconnect()
{
  if (!connected_) {return true;}
  if (!check("DisConnect", HRIF_DisConnect(box_))) {return false;}
  connected_ = false;
  in_use[box_].clear();
  return true;
}

bool HY7FeedbackSession::checkModel(unsigned id)
{
  std::string name;
  return check("ReadRobotModelRbt", HRIF_ReadRobotModelRbt(box_, id, name)) &&
         (name == (id ? "HY7_R" : "HY7_L") || check("unexpected HY7 model", -1));
}

bool HY7CommanderRos2::checkLimits(
  unsigned id, const JointArray & lower,
  const JointArray & upper, const MotionLimits & limits)
{
  std::vector<double> hi, lo, tcp_hi, tcp_lo;
  auto v = emptySample(), a = emptySample(), j = emptySample();
  auto hard_v = emptySample(), hard_a = emptySample(), hard_j = emptySample();
  if (!check("ReadMaxRange", HRIF_ReadMaxRange_nJ(0, id, hi, lo, tcp_hi, tcp_lo)) ||
    !check("ReadJointVelLimit", HRIF_ReadJointVelLimit_nJ(0, id, hard_v, hard_a, hard_j)) ||
    !check("ReadJointMaxVel", HRIF_ReadJointMaxVel_nJ(0, id, v)) ||
    !check("ReadJointMaxAcc", HRIF_ReadJointMaxAcc_nJ(0, id, a)) ||
    !check("ReadJointMaxJerk", HRIF_ReadJointMaxJerk_nJ(0, id, j))) {return false;}
  if (lo.size() != 7 || hi.size() != 7) {return check("range axis count", -1);}
  for (size_t k = 0; k < 7; ++k) {
    auto fits = [k](double request, const JointsData & actual, const JointsData & hard) {
        return std::isfinite(actual.dJoint[k]) && std::isfinite(hard.dJoint[k]) &&
               request <= rad * std::min(actual.dJoint[k], hard.dJoint[k]) + 1e-12;
      };
    if (!std::isfinite(lo[k]) || !std::isfinite(hi[k]) ||
      lower[k] < lo[k] * rad - 1e-10 || upper[k] > hi[k] * rad + 1e-10 ||
      !fits(limits.velocity, v, hard_v) || !fits(limits.acceleration, a, hard_a) ||
      !fits(limits.jerk, j, hard_j)) {return check("controller limits exceeded at axis", k + 1);}
  }
  return true;
}

bool HY7FeedbackSession::readStatus(unsigned id, ArmFeedback & feedback)
{
  int a[13], e = -1, s = -1, g = -1, h = -1;
  std::fill_n(a, 13, -1);
  feedback.fsm = -1;
  if (!check("ReadRobotState", HRIF_ReadRobotState(box_, id, a[0], a[1], a[2], a[3], a[4], a[5],
                a[6], a[7], a[8], a[9], a[10], a[11], a[12])) ||
    !check("ReadCurFSMFromCPS", HRIF_ReadCurFSMFromCPS(box_, id, feedback.fsm)) ||
    !check("ReadEmergencyInfo", HRIF_ReadEmergencyInfo(box_, id, e, s, g, h))) {return false;}
  feedback.moving = a[0] != 0;
  feedback.safe = !e && !s && !g && !h && !a[2] && !a[3] && !a[6] &&
    !a[7] && !a[8] && a[9] == 1;
  feedback.ready = feedback.safe && a[1] == 1;
  feedback.disabled = a[1] == 0;
  return true;
}

bool HY7FeedbackSession::getCurrentJointStatus(unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  return readStatus(id, feedback) && readJoints(id, feedback, read_velocity);
}

bool HY7FeedbackSession::readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  auto q = emptySample(), v = emptySample();
  if (!check("ReadActJointPos", HRIF_ReadActJointPos_nJ(box_, id, q)) ||
    (read_velocity && !check("ReadActJointVel", HRIF_ReadActJointVel_nJ(box_, id, v)))) {return false;}
  for (size_t k = 0; k < 7; ++k) {
    feedback.position[k] = q.dJoint[k] * rad;
    feedback.velocity[k] = read_velocity ? v.dJoint[k] * rad : NAN;
    if (!std::isfinite(feedback.position[k]) || (read_velocity && !std::isfinite(feedback.velocity[k]))) {
      return check("invalid feedback at axis", k + 1);
    }
  }
  return true;
}

// The controller FSM is shared. Both arms must agree on enable and motion flags.
int HY7CommanderRos2::waitForState(Phase phase)
{
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  const bool enabling = phase == Phase::Enabling;
  const int target = phase == Phase::Disabling ? 24 : 33;
  while (std::chrono::steady_clock::now() < deadline) {
    ArmFeedback left{}, right{};
    if (!readStatus(0, left) || !readStatus(1, right)) {return 0;}
    if (!left.safe || !right.safe) {return check("unsafe controller state", -1);}
    if (enabling && (left.moving || right.moving)) {return check("not stationary", -1);}
    const bool disabled = left.disabled && right.disabled;
    const bool ready = left.ready && right.ready;
    if (left.fsm == right.fsm && !left.moving && !right.moving &&
      ((left.fsm == target && (target == 24 ? disabled : ready)) ||
      (phase == Phase::Stopping && left.fsm == 24 && disabled)))
    {
      return left.fsm;
    }
    for (int state : {left.fsm, right.fsm}) {
      // The vendor state example lists faults but does not enumerate all transitions.
      switch (state) {
        case 2: case 5: case 7: case 10: case 12: case 14: case 16: case 17:
        case 20: case 21: case 22: case 26: case 31: case 32: case 34: case 36:
        case 39: case 40: case 43: case 52:
          return check("unsafe or incompatible controller FSM", state);
        default:
          if (state < 0 || (enabling && state == 25)) {
            return check("unexpected controller FSM", state);
          }
      }
    }
    std::this_thread::sleep_for(50ms);
  }
  return check("controller state timeout", target);
}

bool HY7CommanderRos2::preflightEnable(std::array<ArmFeedback, 2> & feedback)
{
  if (!isConnected() || enable_attempted_) {return check("enable not permitted", -1);}
  enable_attempted_ = true;
  for (unsigned id : {0u, 1u}) {
    auto & fb = feedback[id];
    if (!getCurrentJointStatus(id, fb)) {return false;}
    const bool disabled = fb.fsm == 24 && fb.disabled;
    const bool enabled = fb.fsm == 33 && fb.ready;
    if (!fb.safe || fb.moving || !(disabled || enabled)) {
      return check("expected safe stationary arms in FSM 24 or 33", fb.fsm);
    }
  }
  if (feedback[0].fsm != feedback[1].fsm) {
    return check("inconsistent arm states at startup", feedback[1].fsm);
  }
  prepared_ = feedback[0].fsm == 33 ? EnableAction::Adopt : EnableAction::Enable;
  return true;
}

bool HY7CommanderRos2::enableOnce()
{
  if (!isConnected() || prepared_ == EnableAction::None) {
    return check("missing enable preflight", -1);
  }
  const auto action = prepared_;
  prepared_ = EnableAction::None;
  // Both paths own shutdown. A lost enable reply may conceal an accepted request.
  disable_pending_ = true;
  if (action == EnableAction::Adopt) {return true;}
  return check("GrpEnable", HRIF_GrpEnable(0, 0)) && waitForState(Phase::Enabling) == 33;
}

bool HY7CommanderRos2::finishEnable()
{
  if (!disable_pending_) {return true;}
  const int state = waitForState(Phase::Stopping);
  if (state != 33) {disable_pending_ = false; return state == 24;}
  const bool accepted = check("GrpDisable", HRIF_GrpDisable(0, 0));
  const int disable_error = error();
  const bool off = waitForState(Phase::Disabling) == 24;
  if (!accepted) {check("GrpDisable", disable_error);}
  disable_pending_ = false;
  return accepted && off;
}

bool HY7CommanderRos2::startServo(unsigned id, double cycle_s)
{
  return check("StartServo", HRIF_StartServo(0, id, cycle_s, 0.05));
}

bool HY7CommanderRos2::servoJ(unsigned id, const JointArray & target)
{
  JointsData data{};
  for (size_t k = 0; k < 7; ++k) {
    data.dJoint[k] = target[k] / rad;
  }
  return check("PushServoJ", HRIF_PushServoJ_nJ(0, id, data));
}

int HY7CommanderRos2::stop(unsigned id)
{
  return HRIF_GrpStop(0, id);
}
}  // namespace huayan_ros2_control
