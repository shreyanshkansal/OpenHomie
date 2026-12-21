#include <yaml-cpp/yaml.h>

#include <cmath>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <lcm/lcm-cpp.hpp>
#include <thread>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <unistd.h>

// DDS
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

// IDL
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

// LCM
#include "pd_tau_targets_lcmt.hpp"
#include "state_estimator_lcmt.hpp"
#include "body_control_data_lcmt.hpp"
#include "rc_command_lcmt.hpp"
#include "arm_action_lcmt.hpp"
// gamepad
#include "unitree/common/thread/thread.hpp"
#include "unitree/idl/go2/WirelessController_.hpp"
#include "example/wireless_controller/advanced_gamepad.hpp"

#define TOPIC_JOYSTICK "rt/wirelesscontroller"

static const std::string HG_CMD_TOPIC = "rt/lowcmd";
static const std::string HG_STATE_TOPIC = "rt/lowstate";

using namespace unitree::common;
using namespace unitree::robot;
using namespace unitree_hg::msg::dds_;

const int G1_NUM_MOTOR = 29; // not included 7*2 of two hands

template <typename T>
class DataBuffer {
 public:
  void SetData(const T &newData) {
    std::unique_lock<std::shared_mutex> lock(mutex);
    data = std::make_shared<T>(newData);
  }

  std::shared_ptr<const T> GetData() {
    std::shared_lock<std::shared_mutex> lock(mutex);
    return data ? data : nullptr;
  }

  void Clear() {
    std::unique_lock<std::shared_mutex> lock(mutex);
    data = nullptr;
  }

 private:
  std::shared_ptr<T> data;
  std::shared_mutex mutex;
};

struct ImuState {
  std::array<float, 3> rpy = {};
  std::array<float, 3> omega = {};
  std::array<float, 4> quat = {};
  std::array<float, 3> abody = {};
};

struct MotorCommand {
  std::array<float, G1_NUM_MOTOR> q_target = {};
  std::array<float, G1_NUM_MOTOR> dq_target = {};
  std::array<float, G1_NUM_MOTOR> kp = {};
  std::array<float, G1_NUM_MOTOR> kd = {};
  std::array<float, G1_NUM_MOTOR> tau_ff = {};
};

struct MotorState {
  std::array<float, G1_NUM_MOTOR> q = {};
  std::array<float, G1_NUM_MOTOR> dq = {};
};


// Stiffness for all G1 Joints
std::array<float, G1_NUM_MOTOR> Kp{
    150, 150, 150, 300, 40, 40,      // legs
    150, 150, 150, 300, 40, 40,      // legs
    300, 300, 300,                   // waist
    150, 150, 150, 100,  10, 10, 5,  // arms
    150, 150, 150, 100,  10, 10, 5,  // arms
};

// Damping for all G1 Joints
std::array<float, G1_NUM_MOTOR> Kd{
    2, 2, 2, 4, 2, 2,     // legs
    2, 2, 2, 4, 2, 2,     // legs
    5, 5, 5,              // waist
    4, 4, 4, 1, 0.5, 0.5, 0.5,  // arms
    4, 4, 4, 1, 0.5, 0.5, 0.5   // arms
};

// ---------------------------------------------------------------------------
// E-STOP. Latched: once tripped, every motor gets kp = 0, kd = kEstopKd (damping,
// the robot goes limp) until g1_control is restarted. Triggers:
//   - L2+B or Select on the remote
//   - Ctrl-C, SIGTERM or SIGHUP (e.g. the SSH session drops)
//   - pelvis roll or pitch past kEstopTiltRad
//   - no "pd_plustau_targets" for kCommandTimeoutSec once deploy_policy.py has started
//     sending (it crashed, hung, or was stopped)
// ---------------------------------------------------------------------------
constexpr float kEstopKd = 8.0f;             // damping Unitree's own G1 examples use
constexpr double kEstopTiltRad = 1.0;        // ~57 deg
constexpr double kCommandTimeoutSec = 0.3;   // policy sends at 50 Hz, so ~15 missed messages
constexpr uint16_t kKeySelect = 1u << 3;     // remote key bits (same order as advanced_gamepad.hpp)
constexpr uint16_t kKeyL2 = 1u << 5;
constexpr uint16_t kKeyB = 1u << 9;

static std::atomic<bool> g_shutdown_requested{false};
static void HandleShutdownSignal(int) { g_shutdown_requested = true; }

static int64_t NowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch()).count();
}

static bool IsEstopCombo(uint16_t keys) {
  return ((keys & kKeyL2) && (keys & kKeyB)) || (keys & kKeySelect);
}


enum PRorAB { PR = 0, AB = 1 };

enum G1JointIndex {
  LeftHipPitch = 0,
  LeftHipRoll = 1,
  LeftHipYaw = 2,
  LeftKnee = 3,
  LeftAnklePitch = 4,
  LeftAnkleB = 4,
  LeftAnkleRoll = 5,
  LeftAnkleA = 5,
  RightHipPitch = 6,
  RightHipRoll = 7,
  RightHipYaw = 8,
  RightKnee = 9,
  RightAnklePitch = 10,
  RightAnkleB = 10,
  RightAnkleRoll = 11,
  RightAnkleA = 11,
  WaistYaw = 12,
  WaistRoll = 13,        // NOTE INVALID for g1 23dof/29dof with waist locked
  WaistA = 13,           // NOTE INVALID for g1 23dof/29dof with waist locked
  WaistPitch = 14,       // NOTE INVALID for g1 23dof/29dof with waist locked
  WaistB = 14,           // NOTE INVALID for g1 23dof/29dof with waist locked
  LeftShoulderPitch = 15,
  LeftShoulderRoll = 16,
  LeftShoulderYaw = 17,
  LeftElbow = 18,
  LeftWristRoll = 19,
  LeftWristPitch = 20,   // NOTE INVALID for g1 23dof
  LeftWristYaw = 21,     // NOTE INVALID for g1 23dof
  RightShoulderPitch = 22,
  RightShoulderRoll = 23,
  RightShoulderYaw = 24,
  RightElbow = 25,
  RightWristRoll = 26,
  RightWristPitch = 27,  // NOTE INVALID for g1 23dof
  RightWristYaw = 28     // NOTE INVALID for g1 23dof
};

inline uint32_t Crc32Core(uint32_t *ptr, uint32_t len) {
  uint32_t xbit = 0;
  uint32_t data = 0;
  uint32_t CRC32 = 0xFFFFFFFF;
  const uint32_t dwPolynomial = 0x04c11db7;
  for (uint32_t i = 0; i < len; i++) {
    xbit = 1 << 31;
    data = ptr[i];
    for (uint32_t bits = 0; bits < 32; bits++) {
      if (CRC32 & 0x80000000) {
        CRC32 <<= 1;
        CRC32 ^= dwPolynomial;
      } else
        CRC32 <<= 1;
      if (data & xbit) CRC32 ^= dwPolynomial;

      xbit >>= 1;
    }
  }
  return CRC32;
};

class G1Control {
 private:
  double time_;
  double control_dt_;  // [2ms] thus 500hz
  double duration_;    // [3 s]
  PRorAB mode_;
  uint8_t mode_machine_;
  std::vector<std::vector<double>> frames_data_;

  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
  DataBuffer<ImuState> imu_state_buffer_;

  ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  ThreadPtr command_writer_ptr_, control_thread_ptr_, joystick_thread_ptr_;
  
  lcm::LCM _simpleLCM;
  std::thread _simple_LCM_thread;
  bool _firstRun;
  std::atomic<bool> _firstCommandReceived{false};
  state_estimator_lcmt body_state_simple = {0};
  body_control_data_lcmt joint_state_simple = {0};
  pd_tau_targets_lcmt joint_command_simple = {0};
  arm_action_lcmt arm_action_simple = {0};
  rc_command_lcmt rc_command = {0};
  Gamepad gamepad;
  unitree_go::msg::dds_::WirelessController_ joystick_msg;
  ChannelSubscriberPtr<unitree_go::msg::dds_::WirelessController_> joystick_subscriber;
  std::mutex joystick_mutex;

  // e-stop / remote state
  bool dry_run_;
  std::atomic<bool> estop_{false};
  std::atomic<int64_t> last_command_ns_{0};
  std::atomic<int64_t> last_wc_msg_ns_{0};
  std::array<uint8_t, 40> remote_raw_{};  // LowState.wireless_remote, guarded by joystick_mutex

 public:
  void TriggerEstop(const char *reason) {
    if (!estop_.exchange(true)) {
      std::cout << "\n*** E-STOP: " << reason
                << " -> all motors in damping (kp=0). Restart g1_control to recover. ***\n"
                << std::endl;
    }
  }

  G1Control(std::string networkInterface, bool dry_run)
      : time_(0.0),
        control_dt_(0.005),
        duration_(3.0),
        mode_(PR),
        mode_machine_(0),
        dry_run_(dry_run) {
    (void)networkInterface;  // ChannelFactory is initialised in main(), before the mode check
    if (dry_run_)
      std::cout << "DRY RUN: reading the robot and running all checks, but sending NO motor commands." << std::endl;

    // create publisher
    lowcmd_publisher_.reset(
        new ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(HG_CMD_TOPIC));
    lowcmd_publisher_->InitChannel();

    // create subscriber
    lowstate_subscriber_.reset(
        new ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(
            HG_STATE_TOPIC));
    lowstate_subscriber_->InitChannel(
        std::bind(&G1Control::LowStateHandler, this, std::placeholders::_1), 1);

    // create gamepad
    joystick_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::WirelessController_>(TOPIC_JOYSTICK));
    joystick_subscriber->InitChannel(std::bind(&G1Control::JoystickHandler, this, std::placeholders::_1), 1);


    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 5000,
                                &G1Control::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 5000, &G1Control::Control, this);
    joystick_thread_ptr_ = CreateRecurrentThreadEx(
        "nn_ctrl", UT_CPU_ID_NONE, 4000, &G1Control::JoystickStep, this);

    // add lcm subscriber
    _simpleLCM.subscribe("pd_plustau_targets", &G1Control::handleActionLCM, this);
    _simpleLCM.subscribe("arm_action", &G1Control::handleArmLCM, this);
    _simple_LCM_thread = std::thread(&G1Control::_simpleLCMThread, this);

    // todo: set nominal pose
  }

  void JoystickHandler(const void *message)
    {
        std::lock_guard<std::mutex> lock(joystick_mutex);
        joystick_msg = *(unitree_go::msg::dds_::WirelessController_ *)message;
        last_wc_msg_ns_ = NowNs();
    }

  // LowState.wireless_remote layout (as in Unitree's unitree_rl_gym G1 deploy):
  // bytes 2-3 keys, 4-7 lx, 8-11 rx, 12-15 ry, 20-23 ly.
  static unitree_go::msg::dds_::WirelessController_ DecodeLowStateRemote(const std::array<uint8_t, 40> &d) {
    unitree_go::msg::dds_::WirelessController_ m;
    uint16_t keys;
    float lx, rx, ry, ly;
    std::memcpy(&keys, &d[2], sizeof(keys));
    std::memcpy(&lx, &d[4], sizeof(lx));
    std::memcpy(&rx, &d[8], sizeof(rx));
    std::memcpy(&ry, &d[12], sizeof(ry));
    std::memcpy(&ly, &d[20], sizeof(ly));
    m.keys(keys); m.lx(lx); m.ly(ly); m.rx(rx); m.ry(ry);
    return m;
  }

  void _simpleLCMThread(){
    while(true){
        _simpleLCM.handle();
    }
    }

  void handleActionLCM(const lcm::ReceiveBuffer *rbuf, const std::string & chan, const pd_tau_targets_lcmt * msg){
    (void) rbuf;
    (void) chan;
    joint_command_simple = *msg;
    last_command_ns_ = NowNs();  // must be set before _firstCommandReceived (watchdog reads both)

    if (_firstCommandReceived == false){
      _firstCommandReceived = true;
      std::cout << "First command received" << std::endl;
    }
    
  }

  void handleArmLCM(const lcm::ReceiveBuffer *rbuf, const std::string & chan, const arm_action_lcmt * msg){
    (void) rbuf;
    (void) chan;
    // std::cout << "waiting" << std::endl;

    arm_action_simple = *msg;
    // std::cout << arm_action_simple.act[0] << std::endl;

  }



  // set data, todo: send by lcm
  void LowStateHandler(const void *message) {
    unitree_hg::msg::dds_::LowState_ low_state =
        *(const unitree_hg::msg::dds_::LowState_ *)message;

    if (low_state.crc() !=
        Crc32Core((uint32_t *)&low_state,
                  (sizeof(unitree_hg::msg::dds_::LowState_) >> 2) - 1)) {
      std::cout << "low_state CRC Error" << std::endl;
      return;
    }

    // get motor state
    MotorState ms_tmp;
    for (int i = 0; i < G1_NUM_MOTOR; ++i) {
      ms_tmp.q.at(i) = low_state.motor_state()[i].q();
      ms_tmp.dq.at(i) = low_state.motor_state()[i].dq();
    }
    motor_state_buffer_.SetData(ms_tmp);

    // remote state (the only remote source in debug mode; rt/wirelesscontroller is silent there)
    {
      std::lock_guard<std::mutex> lock(joystick_mutex);
      std::memcpy(remote_raw_.data(), low_state.wireless_remote().data(), remote_raw_.size());
    }

    // get imu state
    ImuState imu_tmp;
    imu_tmp.omega = low_state.imu_state().gyroscope();
    imu_tmp.rpy = low_state.imu_state().rpy();
    imu_tmp.quat = low_state.imu_state().quaternion();
    imu_tmp.abody = low_state.imu_state().accelerometer();
    imu_state_buffer_.SetData(imu_tmp);
    // update mode machine
    if (mode_machine_ != low_state.mode_machine()) {
      if (mode_machine_ == 0)
        std::cout << "G1 type: " << unsigned(low_state.mode_machine())
                  << std::endl;
      mode_machine_ = low_state.mode_machine();
    }
  }

  void LowCommandWriter() {
    if (dry_run_) return;
    unitree_hg::msg::dds_::LowCmd_ dds_low_command;
    dds_low_command.mode_pr() = mode_;
    dds_low_command.mode_machine() = mode_machine_;

    const std::shared_ptr<const MotorCommand> mc =
        motor_command_buffer_.GetData();
    if (mc) {
      for (size_t i = 0; i < G1_NUM_MOTOR; i++) {
        dds_low_command.motor_cmd().at(i).mode() = 1;  // 1:Enable, 0:Disable
        dds_low_command.motor_cmd().at(i).tau() = mc->tau_ff.at(i);
        dds_low_command.motor_cmd().at(i).q() = mc->q_target.at(i);
        dds_low_command.motor_cmd().at(i).dq() = mc->dq_target.at(i);
        dds_low_command.motor_cmd().at(i).kp() = mc->kp.at(i);
        dds_low_command.motor_cmd().at(i).kd() = mc->kd.at(i);
      }

      dds_low_command.crc() = Crc32Core((uint32_t *)&dds_low_command,
                                        (sizeof(dds_low_command) >> 2) - 1);
      lowcmd_publisher_->Write(dds_low_command);
    }
  }

  void JoystickStep() {
    {
      std::lock_guard<std::mutex> lock(joystick_mutex);
      unitree_go::msg::dds_::WirelessController_ ls_remote = DecodeLowStateRemote(remote_raw_);
      bool wc_fresh = NowNs() - last_wc_msg_ns_ < 500000000LL;

      // E-stop combo from either remote source.
      if (IsEstopCombo(ls_remote.keys()) || (wc_fresh && IsEstopCombo(joystick_msg.keys())))
        TriggerEstop("L2+B or Select pressed on the remote");

      // Sticks/R2: rt/wirelesscontroller if it is being published, otherwise LowState's copy.
      if (wc_fresh)
        gamepad.Update(joystick_msg);
      else
        gamepad.Update(ls_remote);
    }

    rc_command.left_stick[0] = gamepad.lx;
    rc_command.left_stick[1] = gamepad.ly; // +up is 1, +right is 0
    rc_command.right_stick[0] = gamepad.rx;
    rc_command.right_stick[1] = gamepad.ry;
    rc_command.right_lower_right_switch = gamepad.R2.pressed;

    _simpleLCM.publish("rc_command", &rc_command);
  }

  void Control() {
    // set rpy of observation; for projected gravity later

    MotorCommand motor_command_tmp;
    const std::shared_ptr<const MotorState> ms = motor_state_buffer_.GetData();

    for (int i = 0; i < G1_NUM_MOTOR; ++i) {
      motor_command_tmp.tau_ff.at(i) = 0.0;
      motor_command_tmp.q_target.at(i) = 0.0;
      motor_command_tmp.dq_target.at(i) = 0.0;
      motor_command_tmp.kp.at(i) = 0.0;
      motor_command_tmp.kd.at(i) = 0.0;
    }

    if (ms) {
      time_ += control_dt_;
      if (time_ < duration_) {
        // [Stage 1]: set robot to zero posture
        for (int i = 0; i < G1_NUM_MOTOR; ++i) {
          double ratio = std::clamp(time_ / duration_, 0.0, 1.0);

          double q_des = 0;
          motor_command_tmp.tau_ff.at(i) = 0.0;
          motor_command_tmp.q_target.at(i) =
              (q_des - ms->q.at(i)) * ratio + ms->q.at(i);
          motor_command_tmp.dq_target.at(i) = 0.0;
          motor_command_tmp.kp.at(i) = Kp[i];
          motor_command_tmp.kd.at(i) = Kd[i];
        }
      } else {
          const std::shared_ptr<const ImuState> imu_tmp_ptr = imu_state_buffer_.GetData();
          if (imu_tmp_ptr) {
            for (int i = 0; i < 3; i++){
              body_state_simple.rpy[i] = imu_tmp_ptr->rpy.at(i);
              body_state_simple.omegaBody[i] = imu_tmp_ptr->omega.at(i);
              body_state_simple.aBody[i] = imu_tmp_ptr->abody.at(i);
            }
          }
          
          const std::shared_ptr<const MotorState> ms = motor_state_buffer_.GetData();
          if (ms){
            for (int i = 0; i < G1_NUM_MOTOR; ++i){
              joint_state_simple.q[i] = ms->q.at(i);
              joint_state_simple.qd[i] = ms->dq.at(i);
            }
          }
          _simpleLCM.publish("state_estimator_data", &body_state_simple);
          _simpleLCM.publish("body_control_data", &joint_state_simple);



          for (int i = 0; i < 15; ++i){
            motor_command_tmp.q_target.at(i) = joint_command_simple.q_des[i];
            motor_command_tmp.dq_target.at(i) = 0.0;
            motor_command_tmp.kp.at(i) = Kp[i];
            motor_command_tmp.kd.at(i) = Kd[i];
            
          }
          for (int i = 0; i < 14; ++i){
            motor_command_tmp.q_target.at(i+15) = arm_action_simple.act[i];
            motor_command_tmp.dq_target.at(i+15) = 0.0;
            motor_command_tmp.kp.at(i+15) = Kp[i+15];
            motor_command_tmp.kd.at(i+15) = Kd[i+15];
          }

          // std::cout << arm_action_simple.act[6] << std::endl;
      }

      // ---- E-STOP checks (see top of file) ----
      if (g_shutdown_requested)
        TriggerEstop("Ctrl-C / SIGTERM / SIGHUP");
      if (_firstCommandReceived &&
          NowNs() - last_command_ns_ > static_cast<int64_t>(kCommandTimeoutSec * 1e9))
        TriggerEstop("no policy command for 0.3 s (deploy_policy.py stopped, crashed or hung)");
      const std::shared_ptr<const ImuState> imu_chk = imu_state_buffer_.GetData();
      if (imu_chk && (std::fabs(imu_chk->rpy.at(0)) > kEstopTiltRad ||
                      std::fabs(imu_chk->rpy.at(1)) > kEstopTiltRad))
        TriggerEstop("pelvis tilt past 1.0 rad");

      if (estop_) {
        for (int i = 0; i < G1_NUM_MOTOR; ++i) {
          motor_command_tmp.q_target.at(i) = 0.0;
          motor_command_tmp.dq_target.at(i) = 0.0;
          motor_command_tmp.kp.at(i) = 0.0;
          motor_command_tmp.kd.at(i) = kEstopKd;
          motor_command_tmp.tau_ff.at(i) = 0.0;
        }
      }

      motor_command_buffer_.SetData(motor_command_tmp);
    }
  }
};

// ---------------------------------------------------------------------------
// Unitree's built-in motion controller (mode "ai" etc.) must be off before we send
// low-level commands, or both controllers drive the motors and the robot shakes.
// This is what the remote's debug-mode sequence (L2+R2) does; here it is done in
// software, the same way Unitree's own G1 low-level examples do it.
// Releasing makes a robot that relies on the built-in controller go limp, so we ask first.
// Returns true when it is safe to continue.
// ---------------------------------------------------------------------------
static bool EnsureBuiltInControllerReleased(bool dry_run) {
  unitree::robot::b2::MotionSwitcherClient msc;
  msc.SetTimeout(5.0f);
  msc.Init();

  std::string form, name;
  int32_t ret = msc.CheckMode(form, name);
  if (ret != 0) {
    std::cout << "Could not ask the robot which motion mode is active (CheckMode returned " << ret << ").\n"
              << "Not starting, to avoid fighting Unitree's built-in controller.\n"
              << "If you have confirmed debug mode another way, rerun with --skip-mode-check." << std::endl;
    return dry_run;  // a dry run sends nothing, so it may continue
  }
  if (name.empty()) {
    std::cout << "Built-in controller is off (debug mode). OK." << std::endl;
    return true;
  }

  std::cout << "Unitree's built-in controller is ACTIVE (mode \"" << name << "\")." << std::endl;
  if (dry_run) {
    std::cout << "DRY RUN: leaving it on. A real run would ask to switch it off first." << std::endl;
    return true;
  }

  std::cout << "It must be switched off before g1_control can drive the motors.\n"
            << "The robot will go LIMP when it is switched off. It must be hanging on the gantry.\n"
            << "Type y and press Enter to switch it off, anything else to quit: " << std::flush;
  std::string answer;
  if (!std::getline(std::cin, answer) || (answer != "y" && answer != "Y")) {
    std::cout << "Not switching it off. Exiting without sending any motor commands." << std::endl;
    return false;
  }

  for (int attempt = 1; attempt <= 5; ++attempt) {
    ret = msc.ReleaseMode();
    if (ret != 0) std::cout << "  attempt " << attempt << ": ReleaseMode returned " << ret << std::endl;
    sleep(3);
    if (msc.CheckMode(form, name) == 0 && name.empty()) {
      std::cout << "Built-in controller switched off (debug mode). OK." << std::endl;
      return true;
    }
    std::cout << "  attempt " << attempt << ": still active (\"" << name << "\")" << std::endl;
  }
  std::cout << "FAILED to switch off the built-in controller. Exiting without sending any motor commands.\n"
            << "Try the remote's debug-mode sequence (L2+R2), or reboot the robot." << std::endl;
  return false;
}

int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: ./g1_control <network_interface> [--dry-run] [--skip-mode-check]" << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  bool dry_run = false, skip_mode_check = false;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--dry-run") dry_run = true;
    else if (a == "--skip-mode-check") skip_mode_check = true;
    else {
      std::cout << "Unknown option: " << a << "\nUsage: ./g1_control <network_interface> [--dry-run] [--skip-mode-check]" << std::endl;
      exit(1);
    }
  }

  ChannelFactory::Instance()->Init(0, networkInterface);

  // Before installing our signal handlers, so Ctrl-C at the prompt simply quits.
  // Nothing has been sent to the motors at this point.
  if (!skip_mode_check && !EnsureBuiltInControllerReleased(dry_run))
    return 1;

  std::signal(SIGINT, HandleShutdownSignal);
  std::signal(SIGTERM, HandleShutdownSignal);
  std::signal(SIGHUP, HandleShutdownSignal);

  G1Control custom(networkInterface, dry_run);
  std::cout << "E-stop armed: L2+B or Select, Ctrl-C, tilt > 1.0 rad, or 0.3 s without policy commands." << std::endl;
  while (!g_shutdown_requested) usleep(20000);

  // Make sure damping goes out before exiting (the control loop sees the flag too).
  custom.TriggerEstop("Ctrl-C / SIGTERM / SIGHUP");
  usleep(500000);
  std::cout << (dry_run ? "g1_control exiting (dry run: no motor commands were sent)."
                        : "g1_control exiting; last command sent to the motors was damping.")
            << std::endl;
  std::_Exit(0);  // skip destructors: the LCM thread is never joined
}