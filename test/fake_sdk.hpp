#pragma once
#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>
#include <functional>
#include "HR_Pro.h"
namespace
{
struct Fake
{
  int connects = 0, closes = 0, fsm = 33, fail_push = -1, fail_read = -1;
  int fail_connect = -1, bad_model_box = -1;
  unsigned opened[2]{}, closed[2]{}, pos_box[2]{}, push_box[2]{};
  double cycle_s[2]{}, lookahead_s[2]{};
  int push_delay_ms[2]{};
  int velocity_reads[2]{};
  int right_fsm_override = 0;
  int servo_fsm = 0, transition_fsm = 0, transition_reads = 0;
  int model_reads[2]{}, status_reads[2]{};
  double pose_offset_deg = 0;
  double enable_delta_deg = 0, servo_delta_deg = 0;
  bool moving_before_enable = false, moving_after_enable = false;
  bool servo_fault = false;
  int enables = 0, disables = 0, finishing = 0, premature = 0;
  bool delayed_start = false, stale_after_start = false, reject_disable = false;
  int pushes[2]{}, starts[2]{}, stops[2]{};
  int stop_rc[2]{};
  int disabled_reads[2]{};
  bool fail_off_read = false;
  bool low_limit = false, missing_limit = false, wrong = false, estop = false;
  bool omit_j7 = false, slow_read = false;
  double sent[2][7]{};
  std::function<int(unsigned)> on_guard;
  std::function<void(unsigned)> on_position, on_push, on_stop;
} sdk;
}
int HRIF_Connect(unsigned box, const char *, unsigned short) {
  ++sdk.connects;
  if (int(box) == sdk.fail_connect) {return 123;}
  ++sdk.opened[box];
  return 0;
}
int HRIF_DisConnect(unsigned box) {++sdk.closed[box]; ++sdk.closes; return 0;}
int HRIF_ReadRobotModelRbt(unsigned box, unsigned id, std::string & name)
{
  ++sdk.model_reads[id];
  name = sdk.wrong || int(box) == sdk.bad_model_box ? "unknown" : (id ? "HY7_R" : "HY7_L"); return 0;
}
int HRIF_ReadCurFSMFromCPS(unsigned, unsigned id, int & f) {
  ++sdk.status_reads[id];
  if (sdk.enables && sdk.transition_reads > 0) {
    --sdk.transition_reads;
    f = sdk.transition_fsm;
    return 0;
  }
  if (sdk.disables && sdk.fsm == 24) {
    ++sdk.disabled_reads[id];
    if (sdk.fail_off_read && id == 1) {return 123;}
  }
  if (sdk.finishing && !--sdk.finishing) {sdk.fsm = 33;}
  f = (id == 1 && sdk.right_fsm_override) ? sdk.right_fsm_override : sdk.fsm; return 0;
}
int HRIF_ReadRobotState(
  unsigned box, unsigned id, int & m, int & en, int & err, int & code, int & axis, int & b,
  int & p, int & e, int & g, int & power, int & c, int & d, int & i)
{
  if (box == 1 && sdk.on_guard) {
    int rc = sdk.on_guard(id);
    if (rc) {return rc;}
  }
  m = err = code = axis = b = p = e = g = c = d = i = 0; en = sdk.fsm == 33 || sdk.fsm == 25;
  if (id == 1 && sdk.right_fsm_override) {en = sdk.right_fsm_override == 33;}
  if (!sdk.enables && sdk.moving_before_enable) {m = 1;}
  if (sdk.enables && sdk.moving_after_enable) {
    m = 1;
    sdk.moving_after_enable = false;
  }
  if ((sdk.starts[0] || sdk.starts[1]) && sdk.servo_fsm) {
    m = 1; err = sdk.servo_fault;
  } power = 1; return 0;
}
int HRIF_ReadEmergencyInfo(unsigned, unsigned, int & a, int & b, int & c, int & d)
{
  a = c = d = 0; b = sdk.estop; return 0;
}
int HRIF_ReadActJointPos_nJ(unsigned box, unsigned id, JointsData & j)
{
  sdk.pos_box[id] = box;
  if (sdk.on_position) {sdk.on_position(id);}
  if (id == 1 && sdk.slow_read) {std::this_thread::sleep_for(std::chrono::milliseconds(22));}
  if (sdk.stale_after_start && sdk.starts[id]) {return 123;}
  const int count = id == 1 && sdk.omit_j7 ? 6 : 7;
  for (int k = 0; k < count; ++k) {
    j.dJoint[k] = k + id * 10 + sdk.pose_offset_deg + (sdk.enables ? sdk.enable_delta_deg : 0.) +
      (sdk.starts[id] ? sdk.servo_delta_deg : 0.);
  }
  return sdk.fail_read == int(id) ? 123 : 0;
}
int HRIF_ReadActJointVel_nJ(unsigned, unsigned id, JointsData & j)
{
  ++sdk.velocity_reads[id];
  std::fill_n(j.dJoint, 7, -2.); return 0;
}
int HRIF_GrpEnable(unsigned, unsigned) {
  ++sdk.enables;
  if (sdk.fsm != 24) {return 20018;}
  sdk.fsm = 33; return 0;
}
int HRIF_GrpDisable(unsigned, unsigned) {
  ++sdk.disables;
  if (sdk.fsm != 33) {++sdk.premature; return 20018;}
  if (sdk.reject_disable) {return 20018;}
  sdk.fsm = 24; return 0;
}
int HRIF_GrpStop(unsigned, unsigned id) {
  ++sdk.stops[id];
  if (sdk.on_stop) {sdk.on_stop(id);}
  if (sdk.stop_rc[id]) {return sdk.stop_rc[id];}
  if (sdk.enables) {sdk.fsm = 27; sdk.finishing = 3;}
  return 0;
}
int HRIF_StartServo(unsigned, unsigned id, double cycle_s, double ahead)
{
  if (sdk.delayed_start) {std::this_thread::sleep_for(std::chrono::milliseconds(30));}
  if (sdk.servo_fsm) {sdk.fsm = sdk.servo_fsm;}
  ++sdk.starts[id];
  sdk.cycle_s[id] = cycle_s;
  sdk.lookahead_s[id] = ahead;
  return cycle_s > 0 && ahead == 0.05 ? 0 : 1;
}
int HRIF_PushServoJ_nJ(unsigned box, unsigned id, JointsData & j)
{
  sdk.push_box[id] = box;
  if (sdk.on_push) {sdk.on_push(id);}
  if (sdk.push_delay_ms[id]) {
    std::this_thread::sleep_for(std::chrono::milliseconds(sdk.push_delay_ms[id]));
  }
  ++sdk.pushes[id]; std::copy_n(j.dJoint, 7, sdk.sent[id]);
  return sdk.fail_push == int(id) ? 321 : 0;
}

int HRIF_ReadMaxRange_nJ(
  unsigned, unsigned, std::vector<double> & hi, std::vector<double> & lo,
  std::vector<double> &, std::vector<double> &)
{
  hi = {180, 90, 180, 110, 180, 90, 90}; lo = {-180, -90, -180, -45, -180, -90, -90};return 0;
}
int HRIF_ReadJointMaxVel_nJ(unsigned, unsigned, JointsData & v)
{
  std::fill_n(v.dJoint, 7, 180.);if(sdk.low_limit) {v.dJoint[6] = 1.;} if(sdk.missing_limit) {
    v.dJoint[6] = NAN;
  }
  return 0;
}
int HRIF_ReadJointMaxAcc_nJ(unsigned, unsigned, JointsData & a)
{
  std::fill_n(a.dJoint, 7, 200.);return 0;
}
int HRIF_ReadJointMaxJerk_nJ(unsigned, unsigned, JointsData & j)
{
  std::fill_n(j.dJoint, 7, 1000.);return 0;
}
int HRIF_ReadJointVelLimit_nJ(
  unsigned box, unsigned id, JointsData & v, JointsData & a,
  JointsData & j)
{
  HRIF_ReadJointMaxVel_nJ(box, id, v);
  HRIF_ReadJointMaxAcc_nJ(box, id, a);
  return HRIF_ReadJointMaxJerk_nJ(box, id, j);
}
