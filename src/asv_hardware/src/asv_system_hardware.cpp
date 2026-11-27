#include "asv_system_hardware.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unordered_map>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace
{
std::string ParamStr(
  const std::unordered_map<std::string, std::string> & p,
  const std::string & key, const std::string & fallback)
{
  auto it = p.find(key);
  return (it == p.end()) ? fallback : it->second;
}

bool ParamBool(
  const std::unordered_map<std::string, std::string> & p,
  const std::string & key, bool fallback)
{
  auto it = p.find(key);
  if (it == p.end()) { return fallback; }
  std::string v = it->second;
  std::transform(v.begin(), v.end(), v.begin(), ::tolower);
  return (v == "true" || v == "1" || v == "yes");
}

/// Konversi baud rate integer ke konstanta termios. 0 = tidak dikenal,
/// supaya pemanggil bisa menolak daripada diam-diam salah.
speed_t BaudToSpeed(int baud)
{
  switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default:     return 0;
  }
}

/// Geser 'current' menuju 'target' dengan laju perubahan maksimum
/// max_rate per detik. Inilah pembatas percepatannya.
double RateLimit(double current, double target, double max_rate, double dt)
{
  if (max_rate <= 0.0 || dt <= 0.0) { return target; }
  const double max_step = max_rate * dt;
  const double delta = target - current;
  if (delta > max_step)  { return current + max_step; }
  if (delta < -max_step) { return current - max_step; }
  return target;
}
}  // namespace

namespace asv_hardware
{

// =============================================================================
//  on_init
// =============================================================================

hardware_interface::CallbackReturn AsvSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != N_SIDES) {
    RCLCPP_FATAL(
      logger_,
      "Butuh tepat %zu joint di tag <ros2_control> (kiri lalu kanan), dapat %zu.",
      static_cast<std::size_t>(N_SIDES), info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        logger_, "Joint '%s' harus punya tepat satu command interface '%s'.",
        joint.name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2) {
      RCLCPP_FATAL(
        logger_, "Joint '%s' harus punya dua state interface: '%s' dan '%s'.",
        joint.name.c_str(), hardware_interface::HW_IF_POSITION,
        hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  if (!ReadParams()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_commands_.fill(0.0);
  hw_velocities_.fill(0.0);
  hw_positions_.fill(0.0);

  RCLCPP_INFO(
    logger_,
    "AsvSystemHardware siap. backend=%s cmd_vel=%s max_speed=%.3f m/s "
    "beam=%.3f m thrust=[%.1f, %.1f] N deadband=%.3f reversed=[%d, %d]",
    backend_.c_str(), cmd_vel_topic_.c_str(), max_speed_, beam_,
    min_thrust_, max_thrust_, effort_deadband_,
    static_cast<int>(left_reversed_), static_cast<int>(right_reversed_));
  RCLCPP_INFO(
    logger_,
    "Batas: vx [%.2f, %.2f] m/s, wz +-%.2f rad/s, "
    "accel vx %.2f m/s^2, accel wz %.2f rad/s^2, timeout %.2f s",
    min_linear_vel_, max_linear_vel_, max_angular_vel_,
    max_linear_accel_, max_angular_accel_, cmd_timeout_);
  RCLCPP_INFO(
    logger_,
    "PWM kiri  %.0f/%.0f/%.0f us (min/neutral/max), span maju %.0f us",
    pwm_cal_[LEFT].min, pwm_cal_[LEFT].neutral, pwm_cal_[LEFT].max,
    pwm_cal_[LEFT].max - pwm_cal_[LEFT].neutral);
  RCLCPP_INFO(
    logger_,
    "PWM kanan %.0f/%.0f/%.0f us (min/neutral/max), span maju %.0f us",
    pwm_cal_[RIGHT].min, pwm_cal_[RIGHT].neutral, pwm_cal_[RIGHT].max,
    pwm_cal_[RIGHT].max - pwm_cal_[RIGHT].neutral);
  RCLCPP_INFO(
    logger_, "Kurva PWM->thrust: pangkat %.2f (2.0 = kuadratik propeler)",
    thrust_exponent_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

bool AsvSystemHardware::ReadParams()
{
  const auto & p = info_.hardware_parameters;

  backend_ = ParamStr(p, "backend", "gz_topic");
  if (backend_ != "gz_topic" && backend_ != "serial") {
    RCLCPP_FATAL(
      logger_, "backend '%s' tidak dikenal. Pakai 'gz_topic' atau 'serial'.",
      backend_.c_str());
    return false;
  }

  try {
    max_speed_         = std::stod(ParamStr(p, "max_speed", "2.72"));
    max_yaw_rate_      = std::stod(ParamStr(p, "max_yaw_rate", "1.285"));
    beam_              = std::stod(ParamStr(p, "beam", "0.35"));
    max_linear_vel_    = std::stod(ParamStr(p, "max_linear_vel", "0.6"));
    min_linear_vel_    = std::stod(ParamStr(p, "min_linear_vel", "-0.3"));
    max_angular_vel_   = std::stod(ParamStr(p, "max_angular_vel", "0.8"));
    max_linear_accel_  = std::stod(ParamStr(p, "max_linear_accel", "0.5"));
    max_angular_accel_ = std::stod(ParamStr(p, "max_angular_accel", "1.0"));
    cmd_timeout_       = std::stod(ParamStr(p, "cmd_timeout", "0.5"));
    max_thrust_        = std::stod(ParamStr(p, "max_thrust", "25.0"));
    min_thrust_        = std::stod(ParamStr(p, "min_thrust", "-18.0"));
    effort_deadband_   = std::stod(ParamStr(p, "effort_deadband", "0.0"));
    thrust_exponent_   = std::stod(ParamStr(p, "thrust_exponent", "2.0"));
    serial_baud_       = std::stoi(ParamStr(p, "serial_baud", "115200"));

    pwm_cal_[LEFT].min      = std::stod(ParamStr(p, "left_pwm_min",      "1000.0"));
    pwm_cal_[LEFT].neutral  = std::stod(ParamStr(p, "left_pwm_neutral",  "1500.0"));
    pwm_cal_[LEFT].max      = std::stod(ParamStr(p, "left_pwm_max",      "2000.0"));
    pwm_cal_[RIGHT].min     = std::stod(ParamStr(p, "right_pwm_min",     "1000.0"));
    pwm_cal_[RIGHT].neutral = std::stod(ParamStr(p, "right_pwm_neutral", "1500.0"));
    pwm_cal_[RIGHT].max     = std::stod(ParamStr(p, "right_pwm_max",     "2000.0"));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Parameter numerik tidak bisa diurai: %s", e.what());
    return false;
  }

  left_reversed_  = ParamBool(p, "left_reversed", false);
  right_reversed_ = ParamBool(p, "right_reversed", false);
  publish_pwm_    = ParamBool(p, "publish_pwm", true);
  left_pwm_topic_  = ParamStr(p, "left_pwm_topic",  "/asv/thrusters/left/pwm");
  right_pwm_topic_ = ParamStr(p, "right_pwm_topic", "/asv/thrusters/right/pwm");
  serial_device_  = ParamStr(p, "serial_device", "/dev/ttyUSB0");
  cmd_vel_topic_  = ParamStr(p, "cmd_vel_topic", "/cmd_vel");
  left_topic_     = ParamStr(p, "left_thrust_topic",  "/wamv/thrusters/left/thrust");
  right_topic_    = ParamStr(p, "right_thrust_topic", "/wamv/thrusters/right/thrust");

  // max_speed adalah pembagi. Nol atau negatif bikin pembagian nol, dan
  // inf/nan akan mengalir sampai ke thruster -- tolak di sini.
  if (max_speed_ <= 1e-6) {
    RCLCPP_FATAL(
      logger_,
      "max_speed=%.6f tidak sah. Nilai ini pembagi normalisasi "
      "(effort = v_sisi / max_speed) dan harus > 0.", max_speed_);
    return false;
  }
  
  if (max_yaw_rate_ <= 1e-6) {
    RCLCPP_FATAL(
      logger_,
      "max_yaw_rate=%.6f tidak sah. Nilai ini pembagi normalisasi yaw "
      "(e_yaw = wz / max_yaw_rate) dan harus > 0.", max_yaw_rate_);
    return false;
  }

  if (beam_ <= 1e-6) {
    RCLCPP_FATAL(logger_, "beam=%.6f tidak sah, harus > 0.", beam_);
    return false;
  }

  if (min_thrust_ >= 0.0 || max_thrust_ <= 0.0) {
    RCLCPP_FATAL(
      logger_,
      "Batas thrust tidak masuk akal: max=%.2f harus > 0 dan min=%.2f "
      "harus < 0.", max_thrust_, min_thrust_);
    return false;
  }

  if (thrust_exponent_ <= 0.0) {
    RCLCPP_FATAL(
      logger_, "thrust_exponent=%.3f tidak sah, harus > 0.", thrust_exponent_);
    return false;
  }

  // Span nol BUKAN error: itu keadaan nyata konfig ESC yang ada sekarang
  // (left_pwm_max == left_pwm_neutral == 1500). Tapi dia harus TERLIHAT,
  // bukan jadi kejutan "kapal kok berputar terus padahal diminta maju".
  const char * names[N_SIDES] = {"kiri", "kanan"};
  for (std::size_t i = 0; i < N_SIDES; ++i) {
    const double fwd = pwm_cal_[i].max - pwm_cal_[i].neutral;
    const double rev = pwm_cal_[i].neutral - pwm_cal_[i].min;
    if (fwd <= 0.0) {
      RCLCPP_WARN(
        logger_,
        "Sisi %s: span maju NOL (max=%.0f sama dengan neutral=%.0f). "
        "Thruster %s TIDAK AKAN BISA MAJU. Ini meniru esc_config.txt apa "
        "adanya; kalau tidak disengaja, perbaiki kalibrasi ESC-nya.",
        names[i], pwm_cal_[i].max, pwm_cal_[i].neutral, names[i]);
    }
    if (rev <= 0.0) {
      RCLCPP_WARN(
        logger_,
        "Sisi %s: span mundur NOL (neutral=%.0f sama dengan min=%.0f). "
        "Thruster %s tidak akan bisa mundur.",
        names[i], pwm_cal_[i].neutral, pwm_cal_[i].min, names[i]);
    }
  }

  if (cmd_timeout_ <= 0.0) {
    RCLCPP_FATAL(
      logger_,
      "cmd_timeout=%.3f tidak sah. Untuk kapal, watchdog ini bukan opsional: "
      "tanpa itu kapal terus meluncur dengan perintah terakhir.", cmd_timeout_);
    return false;
  }

  return true;
}

// =============================================================================
//  activate / deactivate
// =============================================================================

hardware_interface::CallbackReturn AsvSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  hw_commands_.fill(0.0);
  hw_velocities_.fill(0.0);
  applied_vx_ = 0.0;
  applied_wz_ = 0.0;
  have_cmd_ = false;
  warned_stale_ = false;
  {
    std::lock_guard<std::mutex> lk(cmd_mutex_);
    cmd_vx_ = 0.0;
    cmd_wz_ = 0.0;
  }

  // Node dulu: dia yang memegang subscription /cmd_vel di KEDUA backend,
  // dan juga publisher thrust di backend gz_topic.
  if (SetupNode() != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto ret = (backend_ == "serial") ? SetupSerial() : SetupGzTopic();
  if (ret != hardware_interface::CallbackReturn::SUCCESS) {
    return ret;
  }

  SendNeutral();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AsvSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Hentikan executor lebih dulu supaya tidak ada perintah baru masuk
  // sementara kita sedang menetralkan.
  if (executor_) {
    executor_->cancel();
  }
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }

  // Netralkan dulu, baru tutup. Urutannya penting: kalau port ditutup
  // lebih dulu, perintah terakhir tetap berlaku di ESC dan kapal terus
  // meluncur. Ini skenario nyata untuk kapal, beda dari robot darat.
  SendNeutral();

  if (serial_fd_ >= 0) {
    ::close(serial_fd_);
    serial_fd_ = -1;
  }
  pub_left_.reset();
  pub_right_.reset();
  pub_pwm_left_.reset();
  pub_pwm_right_.reset();
  sub_cmd_vel_.reset();
  executor_.reset();
  node_.reset();

  return hardware_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
//  Node internal + subscription /cmd_vel
// =============================================================================

hardware_interface::CallbackReturn AsvSystemHardware::SetupNode()
{
  if (!rclcpp::ok()) {
    RCLCPP_FATAL(logger_, "rclcpp belum diinisialisasi; tidak bisa bikin node.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  node_ = rclcpp::Node::make_shared("asv_hardware_cmd_bridge");

  // QoS sama dengan yang dipakai diff_drive_controller (SystemDefaults:
  // reliable, depth 10), supaya perilakunya cocok dengan publisher yang
  // sudah terbukti bekerja -- Nav2 dan 'ros2 topic pub'.
  sub_cmd_vel_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    cmd_vel_topic_, rclcpp::SystemDefaultsQoS(),
    std::bind(&AsvSystemHardware::OnCmdVel, this, std::placeholders::_1));

  // Subscription WAJIB di-spin. Executor ditaruh di thread sendiri supaya
  // tidak mengganggu loop real-time controller_manager.
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  executor_thread_ = std::thread([this]() { executor_->spin(); });

  if (publish_pwm_) {
    rclcpp::QoS qos(1);
    qos.reliable();
    pub_pwm_left_  = node_->create_publisher<std_msgs::msg::Float64>(
      left_pwm_topic_, qos);
    pub_pwm_right_ = node_->create_publisher<std_msgs::msg::Float64>(
      right_pwm_topic_, qos);
    RCLCPP_INFO(
      logger_, "Menerbitkan lebar pulsa ke %s dan %s (us)%s",
      left_pwm_topic_.c_str(), right_pwm_topic_.c_str(),
      (backend_ == "serial") ? " [PREDIKSI, bukan hasil ukur Raspi]" : "");
  }

  RCLCPP_INFO(logger_, "Berlangganan %s", cmd_vel_topic_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

void AsvSystemHardware::OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  // Dipanggil dari thread executor. Jangan lakukan apa pun yang berat,
  // dan jangan menyentuh jam -- pewaktuan dikerjakan di write() dengan
  // jam controller_manager.
  if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
    RCLCPP_WARN_THROTTLE(
      logger_, clock_, 2000,
      "cmd_vel memuat nilai non-finite, diabaikan.");
    return;
  }

  if (std::fabs(msg->linear.y) > 1e-6 && !warned_vy_) {
    RCLCPP_WARN(
      logger_,
      "cmd_vel memuat linear.y=%.3f dan diabaikan. ASV dua thruster tidak "
      "bisa bergerak menyamping. Pastikan controller Nav2 dikonfigurasi "
      "sebagai differential, bukan omni.", msg->linear.y);
    warned_vy_ = true;
  }

  {
    std::lock_guard<std::mutex> lk(cmd_mutex_);
    cmd_vx_ = msg->linear.x;
    cmd_wz_ = msg->angular.z;
  }
  cmd_seq_.fetch_add(1, std::memory_order_release);
}

// =============================================================================
//  export interfaces
// =============================================================================

std::vector<hardware_interface::StateInterface>
AsvSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t i = 0; i < N_SIDES; ++i) {
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface>
AsvSystemHardware::export_command_interfaces()
{
  // Diekspor supaya hardware ini sah di mata controller_manager, tapi
  // tidak diklaim controller mana pun: sumber perintahnya /cmd_vel.
  std::vector<hardware_interface::CommandInterface> out;
  for (std::size_t i = 0; i < N_SIDES; ++i) {
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return out;
}

// =============================================================================
//  read
// =============================================================================

hardware_interface::return_type AsvSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // Tidak ada encoder di thruster, dan topic thrust VRX bersifat tulis-saja.
  // Jadi tidak ada umpan balik: state adalah kecepatan per sisi yang
  // DITERAPKAN setelah pembatasan, bukan yang diminta. Itu angka paling
  // informatif yang tersedia, dan membuat joint_state_broadcaster berguna.
  const double dt = period.seconds();
  const double v_left  = applied_vx_ - applied_wz_ * beam_ / 2.0;
  const double v_right = applied_vx_ + applied_wz_ * beam_ / 2.0;

  hw_velocities_[LEFT]  = v_left;
  hw_velocities_[RIGHT] = v_right;

  if (dt > 0.0 && dt < 1.0) {
    hw_positions_[LEFT]  += v_left * dt;
    hw_positions_[RIGHT] += v_right * dt;
  }
  return hardware_interface::return_type::OK;
}

// =============================================================================
//  write -- jalur perintah lengkap
// =============================================================================

hardware_interface::return_type AsvSystemHardware::write(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // --- 1. ambil perintah terakhir dan tentukan apakah masih segar ---
  const uint64_t seq = cmd_seq_.load(std::memory_order_acquire);
  if (seq != last_seen_seq_) {
    last_seen_seq_ = seq;
    last_cmd_time_ = time;      // jam controller_manager, bukan jam dinding
    have_cmd_ = true;
    warned_stale_ = false;
  }

  double target_vx = 0.0;
  double target_wz = 0.0;

  bool stale = true;
  if (have_cmd_) {
    const double age = (time - last_cmd_time_).seconds();
    stale = (age > cmd_timeout_);
    if (!stale) {
      std::lock_guard<std::mutex> lk(cmd_mutex_);
      target_vx = cmd_vx_;
      target_wz = cmd_wz_;
    } else if (!warned_stale_) {
      RCLCPP_WARN(
        logger_,
        "Tidak ada cmd_vel selama %.2f s (> timeout %.2f s). Thrust dinolkan.",
        age, cmd_timeout_);
      warned_stale_ = true;
    }
  }

  // --- 2. batas kecepatan lalu batas percepatan ---
  ApplyLimits(target_vx, target_wz, period.seconds());

  // --- 3. mixing DI RUANG EFFORT, dua normalisasi terpisah.
  //         Lapisan IDENTIK di sim dan hardware; inilah yang transfer. ---
  std::array<double, N_SIDES> effort = MixToEffort(applied_vx_, applied_wz_);

  if (left_reversed_)  { effort[LEFT]  = -effort[LEFT]; }
  if (right_reversed_) { effort[RIGHT] = -effort[RIGHT]; }

  // --- 4. effort -> PWM. Rumusnya salinan firmware Raspi. ---
  std::array<double, N_SIDES> pwm{};
  pwm[LEFT]  = EffortToPwm(effort[LEFT],  LEFT);
  pwm[RIGHT] = EffortToPwm(effort[RIGHT], RIGHT);

  if (publish_pwm_) { PublishPwm(pwm); }

  // --- 5. backend: SATU-SATUNYA tempat sim dan hardware berbeda ---
  if (backend_ == "serial") {
    // Yang menyeberangi serial adalah EFFORT, bukan PWM: kalibrasi ESC
    // hidup di Raspi, dan itu keputusan yang diambil 10 Oktober. PWM di
    // atas cuma prediksi untuk dibandingkan dengan log Raspi.
    WriteSerial(effort);
  } else {
    // Di simulasi, PWM -> newton dikerjakan di sini, menggantikan peran
    // ESC, motor, propeler, dan air pada kapal sungguhan.
    PublishGzTopic(pwm);
  }

  return hardware_interface::return_type::OK;
}

// =============================================================================
//  Pembatas -- pengganti blok linear/angular diff_drive_controller
// =============================================================================

void AsvSystemHardware::ApplyLimits(double target_vx, double target_wz, double dt)
{
  // Batas kecepatan. min_linear_vel negatif, jadi maju dan mundur punya
  // batas yang berbeda -- sesuai propeler yang tidak simetris.
  target_vx = std::max(min_linear_vel_, std::min(max_linear_vel_, target_vx));
  target_wz = std::max(-max_angular_vel_, std::min(max_angular_vel_, target_wz));

  // Batas percepatan. Tanpa ini, perintah yang melompat dari 0 ke 0,6 m/s
  // membuat thrust melonjak penuh dalam satu siklus, dan di kapal nyata
  // itu lonjakan arus ke ESC.
  applied_vx_ = RateLimit(applied_vx_, target_vx, max_linear_accel_, dt);
  applied_wz_ = RateLimit(applied_wz_, target_wz, max_angular_accel_, dt);
}

// =============================================================================
//  Pemetaan
// =============================================================================

std::array<double, N_SIDES> AsvSystemHardware::MixToEffort(
  double vx, double wz) const
{
  const double e_surge = std::isfinite(vx) ? (vx / max_speed_)    : 0.0;
  const double e_yaw   = std::isfinite(wz) ? (wz / max_yaw_rate_) : 0.0;

  std::array<double, N_SIDES> out{};
  out[LEFT]  = e_surge - e_yaw;
  out[RIGHT] = e_surge + e_yaw;

  for (auto & e : out) {
    // Clamp per sisi. Kalau |e_surge| + |e_yaw| > 1, pemotongan ini
    // mengubah rasio belok: kapal kurang berbelok saat maju kencang
    // sambil menikung. Dibiarkan sederhana karena alokasi cmd_vel ke
    // thruster di luar lingkup tesis; kalau jadi masalah, skalakan kedua
    // sisi bersama alih-alih memotong.
    e = std::max(-1.0, std::min(1.0, e));
    if (std::fabs(e) < effort_deadband_) { e = 0.0; }
  }
  return out;
}

double AsvSystemHardware::EffortToPwm(double effort, std::size_t side) const
{
  // Salinan persis speed_to_pulse_width() di program Raspi:
  //   maju   : neutral + effort * (max - neutral)
  //   mundur : neutral + effort * (neutral - min)
  //   netral : neutral
  // Linear, tanpa deadband, asimetris per sisi. Tidak dibulatkan ke
  // bilangan bulat mikrodetik, karena firmware juga tidak membulatkan.
  const PwmCal & cal = pwm_cal_[side];
  if (!std::isfinite(effort)) { return cal.neutral; }

  const double e = std::max(-1.0, std::min(1.0, effort));
  if (e > 0.0) {
    return cal.neutral + e * (cal.max - cal.neutral);
  }
  if (e < 0.0) {
    return cal.neutral + e * (cal.neutral - cal.min);
  }
  return cal.neutral;
}

double AsvSystemHardware::PwmToThrust(double pwm, std::size_t side) const
{
  // HANYA untuk simulasi. Di kapal sungguhan, tahap ini dikerjakan ESC,
  // motor, propeler, dan air -- dan kurvanya hasil ukur, bukan rumus.
  //
  // Bentuk kuadratik berasal dari dua hal: putaran ESC open-loop kira-kira
  // sebanding duty cycle, dan thrust propeler T = k*rho*D^4*w^2. Jadi
  // thrust sebanding kuadrat throttle. Eksponennya bisa diubah lewat
  // thrust_exponent; 1.0 mengembalikan perilaku linear versi sebelumnya.
  //
  // Yang BELUM punya dasar ukur adalah SKALA-nya (max_thrust 25 N dari
  // teori actuator disk pada efisiensi 50%), bukan bentuknya.
  const PwmCal & cal = pwm_cal_[side];
  if (!std::isfinite(pwm)) { return 0.0; }

  if (pwm > cal.neutral) {
    const double span = cal.max - cal.neutral;
    if (span <= 0.0) { return 0.0; }   // span nol -> thruster mati, apa adanya
    const double x = std::min(1.0, (pwm - cal.neutral) / span);
    return max_thrust_ * std::pow(x, thrust_exponent_);
  }
  if (pwm < cal.neutral) {
    const double span = cal.neutral - cal.min;
    if (span <= 0.0) { return 0.0; }
    const double x = std::min(1.0, (cal.neutral - pwm) / span);
    return -std::fabs(min_thrust_) * std::pow(x, thrust_exponent_);
  }
  return 0.0;
}

// =============================================================================
//  Backend: gz_topic (SIMULASI)
// =============================================================================

hardware_interface::CallbackReturn AsvSystemHardware::SetupGzTopic()
{
  if (!node_) {
    RCLCPP_FATAL(logger_, "node_ belum ada; SetupNode() harus dipanggil dulu.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Reliable depth 1: yang penting nilai TERBARU sampai; nilai lama tidak
  // berguna untuk perintah aktuator.
  rclcpp::QoS qos(1);
  qos.reliable();

  pub_left_  = node_->create_publisher<std_msgs::msg::Float64>(left_topic_, qos);
  pub_right_ = node_->create_publisher<std_msgs::msg::Float64>(right_topic_, qos);

  RCLCPP_INFO(
    logger_, "backend gz_topic aktif: %s dan %s (newton)",
    left_topic_.c_str(), right_topic_.c_str());

  return hardware_interface::CallbackReturn::SUCCESS;
}

void AsvSystemHardware::PublishGzTopic(const std::array<double, N_SIDES> & pwm)
{
  if (!pub_left_ || !pub_right_) { return; }

  std_msgs::msg::Float64 l, r;
  l.data = PwmToThrust(pwm[LEFT],  LEFT);
  r.data = PwmToThrust(pwm[RIGHT], RIGHT);
  pub_left_->publish(l);
  pub_right_->publish(r);
}

void AsvSystemHardware::PublishPwm(const std::array<double, N_SIDES> & pwm)
{
  if (!pub_pwm_left_ || !pub_pwm_right_) { return; }

  std_msgs::msg::Float64 l, r;
  l.data = pwm[LEFT];
  r.data = pwm[RIGHT];
  pub_pwm_left_->publish(l);
  pub_pwm_right_->publish(r);
}

// =============================================================================
//  Backend: serial (HARDWARE)
// =============================================================================

hardware_interface::CallbackReturn AsvSystemHardware::SetupSerial()
{
  const speed_t speed = BaudToSpeed(serial_baud_);
  if (speed == 0) {
    RCLCPP_FATAL(logger_, "serial_baud %d tidak didukung.", serial_baud_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // O_NONBLOCK penting. write() dipanggil di loop real-time
  // controller_manager; kalau buffer serial penuh dan write-nya blocking,
  // seluruh loop kontrol telat dan controller_manager bisa drop cycle.
  serial_fd_ = ::open(serial_device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (serial_fd_ < 0) {
    RCLCPP_FATAL(
      logger_, "Gagal membuka %s: %s",
      serial_device_.c_str(), std::strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  struct termios tty{};
  if (::tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_FATAL(logger_, "tcgetattr gagal: %s", std::strerror(errno));
    ::close(serial_fd_);
    serial_fd_ = -1;
    return hardware_interface::CallbackReturn::ERROR;
  }

  ::cfmakeraw(&tty);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSTOPB;      // 1 stop bit
  tty.c_cflag &= ~PARENB;      // tanpa paritas  -> 8-N-1
  tty.c_cflag &= ~CRTSCTS;     // tanpa flow control hardware
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_FATAL(logger_, "tcsetattr gagal: %s", std::strerror(errno));
    ::close(serial_fd_);
    serial_fd_ = -1;
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    logger_, "backend serial aktif: %s @ %d 8-N-1, format \"L%%+.3fR%%+.3f\\n\"",
    serial_device_.c_str(), serial_baud_);
  RCLCPP_WARN(
    logger_,
    "Watchdog di sisi ini (%.2f s) TIDAK menggantikan watchdog firmware. "
    "Skenario bahayanya adalah proses ini berhenti bicara, dan saat itu "
    "hanya firmware yang bisa menetralkan thruster.", cmd_timeout_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

void AsvSystemHardware::WriteSerial(const std::array<double, N_SIDES> & effort)
{
  if (serial_fd_ < 0) { return; }

  char buf[48];
  const int n = std::snprintf(
    buf, sizeof(buf), "L%+.3fR%+.3f\n", effort[LEFT], effort[RIGHT]);
  if (n <= 0) { return; }

  const ssize_t written = ::write(serial_fd_, buf, static_cast<std::size_t>(n));
  if (written < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      // Buffer penuh. Frame ini dibuang dengan sengaja: perintah berikutnya
      // datang 20 ms lagi dan lebih baru. Menunggu di sini justru
      // menghambat loop kontrol.
      RCLCPP_WARN_THROTTLE(
        logger_, clock_, 2000,
        "Buffer serial penuh, frame dibuang. Cek baud rate dan kecepatan "
        "parsing firmware.");
    } else {
      RCLCPP_ERROR_THROTTLE(
        logger_, clock_, 2000,
        "Gagal menulis ke serial: %s", std::strerror(errno));
    }
  }
}

void AsvSystemHardware::SendNeutral()
{
  const std::array<double, N_SIDES> zero_effort{0.0, 0.0};
  const std::array<double, N_SIDES> neutral_pwm{
    pwm_cal_[LEFT].neutral, pwm_cal_[RIGHT].neutral};

  applied_vx_ = 0.0;
  applied_wz_ = 0.0;

  // Kirim beberapa kali: satu frame bisa hilang, dan konsekuensi
  // kehilangan frame netral jauh lebih besar daripada frame biasa.
  for (int i = 0; i < 5; ++i) {
    if (publish_pwm_) { PublishPwm(neutral_pwm); }
    if (backend_ == "serial") {
      WriteSerial(zero_effort);
    } else {
      PublishGzTopic(neutral_pwm);
    }
  }
}

}  // namespace asv_hardware

PLUGINLIB_EXPORT_CLASS(
  asv_hardware::AsvSystemHardware, hardware_interface::SystemInterface)