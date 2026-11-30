// =============================================================================
//  asv_system_hardware.hpp
//
//  ros2_control SystemInterface untuk ASV katamaran dua thruster.
//
//  KELAS INI BERLANGGANAN /cmd_vel SENDIRI.
//  Jadi tidak ada diff_drive_controller, dan tidak ada relay topic.
//  Konsekuensinya: mixing diferensial, pembatas kecepatan, pembatas
//  percepatan, dan watchdog SEMUANYA dikerjakan di file ini, karena
//  dulu empat hal itu disediakan diff_drive_controller secara gratis.
//
//  Kenapa begitu: nama topic perintah diff_drive_controller hardcoded
//  sebagai nama relatif privat ('~/cmd_vel_unstamped'), dan '~' selalu
//  resolve ke nama node controller. Di Humble tidak ada mekanisme remap
//  untuk controller (spawner tidak punya --controller-ros-args), jadi
//  topic itu tidak bisa dibuat jadi /cmd_vel. Daripada menyisipkan node
//  relay di jalur perintah kapal, perintahnya diterima langsung di sini.
//
//  HARGA YANG DIBAYAR, supaya tercatat jujur: controller_manager sekarang
//  praktis cuma menyediakan loop 50 Hz dan siklus hidup hardware. Interface
//  command tetap diekspor tapi tidak diklaim siapa pun. Kalau nanti kamu
//  ingin arsitektur ros2_control yang utuh, jalurnya adalah menulis
//  ControllerInterface sendiri, bukan mengembalikan diff_drive_controller.
//
//  ---------------------------------------------------------------------------
//  SATU KELAS, DUA BACKEND, dipilih lewat <param name="backend">:
//
//    backend = "gz_topic"  -> SIMULASI (VRX / Gazebo Garden)
//        write() memetakan effort [-1,1] ke gaya dorong (newton) lalu
//        menerbitkannya ke /wamv/thrusters/{left,right}/thrust.
//        Pemetaan effort->newton di sini adalah ANALOG dari pemetaan
//        effort->PWM yang di hardware hidup di firmware Raspi.
//
//    backend = "serial"    -> HARDWARE (Jetson -> Raspi/Pico)
//        write() mengirim effort ternormalisasi sebagai teks
//        "L<+0.000>R<+0.000>\n" lewat serial. Raspi yang mengubah ke PWM,
//        karena skrip kalibrasi ESC sudah ada di sana.
//
//  PERAN KELAS INI (berubah Nov 2026): MENSIMULASIKAN AKTUATOR.
//  Kelas ini tidak berlangganan /cmd_vel dan tidak tahu apa pun soal
//  hidrodinamika kapal. Tahap 1 sampai 3 -- dinamika balik, alokasi, dan
//  inversi propeler -- semuanya ada di asv_control/thrust_allocator.py,
//  yang menerbitkan EFFORT ternormalisasi per sisi. Kelas ini mulai dari
//  situ:
//
//      /asv/thrusters/{left,right}/effort   [-1, 1]
//        -> klem dan deadband
//        -> [opsional] pembatas laju effort
//        -> PWM (us)       (EffortToPwm, tahap 4)
//        -> backend
//
//  Batasnya EFFORT karena itu antarmuka fisik yang sungguhan menyeberang
//  ke Raspi. Di kapal asli peran kelas ini dimainkan ESC, motor, propeler,
//  dan air; di simulasi kelas inilah penggantinya.
//
//  KONSEKUENSI YANG DISENGAJA: kurva aktuator ada di dua tempat -- di sini
//  untuk simulasinya, di allocator untuk inversinya. Menyetelnya BERBEDA
//  dengan sengaja memungkinkan mengukur dampak kesalahan model aktuator
//  terhadap lintasan. Menyetelnya berbeda TANPA sengaja adalah bug.
//
//  KONSEKUENSI KESELAMATAN: watchdog di sini sekarang mengawasi topik
//  gaya, bukan /cmd_vel. Kalau node allocator mati, topik itu berhenti dan
//  thrust jatuh ke netral. Itu bukan pengganti watchdog di firmware Raspi,
//  yang tetap wajib karena skenario bahayanya adalah proses INI yang mati.
//
//  TAHAP PWM DIEKSTRAK DARI FIRMWARE RASPI YANG ASLI.
//  Fungsi speed_to_pulse_width() di program Raspi memetakan effort ke lebar
//  pulsa secara LINEAR, tanpa deadband, dan ASIMETRIS per sisi:
//
//      maju   : pulse = neutral + effort * (max - neutral)
//      mundur : pulse = neutral + effort * (neutral - min)
//      netral : pulse = neutral
//
//  Nilai kalibrasinya terpisah kiri dan kanan (esc_config.txt), jadi di
//  sini juga per sisi. Firmware tidak membulatkan pulse ke bilangan bulat
//  mikrodetik, dan di sini juga tidak, supaya setia.
//
//  KENAPA TAHAP INI PENTING, bukan kosmetik. Karena effort ke PWM linear,
//  sementara thrust propeler sebanding kuadrat putaran (T = k*rho*D^4*w^2)
//  dan putaran ESC open-loop kira-kira sebanding duty, maka effort ke
//  thrust itu KUADRATIK. Versi sebelumnya memetakannya linear, dan itu
//  membuat kapal jauh terlalu cepat di effort menengah: pada effort 0,5
//  kapal mencapai 68% kecepatan puncak, padahal seharusnya sekitar 46%.
//  Eksponennya bisa diubah lewat thrust_exponent (1.0 = perilaku lama).
//
//  YANG MASIH PLACEHOLDER: SKALA-nya, bukan bentuknya. max_thrust 25 N
//  berasal dari teori actuator disk pada efisiensi 50%; kotak unit
//  thruster tidak menyebut gaya dorong sama sekali.
//
//  KENAPA BUKAN gz_ros2_control UNTUK SIMULASI.
//  Sudah diverifikasi di sumber gz-sim (systems/thruster/Thruster.cc):
//  gaya dorong dihasilkan plugin lewat
//      link.AddWorldWrench(_ecm, unitVector * desiredThrust, ...)
//  yaitu wrench yang ditempelkan ke LINK, bukan akibat sendi propeler
//  berputar. Link prop_* di model ini cuma cakram dummy tanpa model
//  hidrodinamika. Jadi kalau gz_ros2_control mengklaim prop_joint_* dan
//  plugin Thruster VRX dilepas, propelernya berputar dan kapal TIDAK
//  bergerak sama sekali.
//
//  WAKTU. Semua pewaktuan (watchdog dan pembatas percepatan) memakai
//  argumen 'time' dan 'period' yang dilempar controller_manager ke
//  read()/write(), bukan jam node internal. Dua argumen itu sudah
//  menghormati use_sim_time, jadi tidak ada jam dinding yang bocor.
//
//  BELUM DIKOMPILASI terhadap ROS 2 Humble. Container tempat file ini
//  ditulis tidak punya ROS 2. API yang dipakai adalah API ros2_control
//  2.x (Humble).
// =============================================================================

#ifndef ASV_HARDWARE__ASV_SYSTEM_HARDWARE_HPP_
#define ASV_HARDWARE__ASV_SYSTEM_HARDWARE_HPP_

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/float64.hpp"

namespace asv_hardware
{

/// Indeks sisi. Urutannya mengikuti urutan <joint> di tag <ros2_control>.
enum Side : std::size_t { LEFT = 0, RIGHT = 1, N_SIDES = 2 };

class AsvSystemHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // ---- parameter ----
  bool ReadParams();

  // ---- sisi masukan ----
  hardware_interface::CallbackReturn SetupNode();
  /// Satu callback untuk kedua sisi; 'side' mengikat ke LEFT atau RIGHT
  /// lewat lambda saat subscription dibuat.
  void OnEffortCmd(const std_msgs::msg::Float64::SharedPtr msg, std::size_t side);

  // ---- pengolahan perintah ----
  /// effort [-1,1] -> lebar pulsa (us). Salinan persis rumus
  /// speed_to_pulse_width() di firmware Raspi, per sisi.
  double EffortToPwm(double effort, std::size_t side) const;
  /// lebar pulsa (us) -> newton. Hanya dipakai backend gz_topic: inilah
  /// yang di hardware dikerjakan ESC, motor, propeler, dan air.
  double PwmToThrust(double pwm, std::size_t side) const;

  // ---- backend ----
  hardware_interface::CallbackReturn SetupGzTopic();
  hardware_interface::CallbackReturn SetupSerial();
  void PublishGzTopic(const std::array<double, N_SIDES> & pwm);
  void PublishPwm(const std::array<double, N_SIDES> & pwm);
  void WriteSerial(const std::array<double, N_SIDES> & effort);
  void SendNeutral();

  // ---- state & command ros2_control ----
  // Command interface tetap diekspor supaya hardware ini sah di mata
  // controller_manager, tapi tidak ada controller yang mengklaimnya.
  // Sumber perintah yang sebenarnya adalah subscription /cmd_vel.
  std::array<double, N_SIDES> hw_commands_{};
  std::array<double, N_SIDES> hw_velocities_{};   // = v_sisi yang diterapkan
  std::array<double, N_SIDES> hw_positions_{};    // integrasi dari v_sisi

  // ---- perintah effort terakhir, per sisi, [-1, 1] ----
  std::mutex cmd_mutex_;
  std::array<double, N_SIDES> effort_cmd_{};
  /// Dinaikkan tiap pesan masuk. write() memakainya untuk tahu ada pesan
  /// baru tanpa perlu jam dari thread callback.
  std::atomic<uint64_t> cmd_seq_{0};
  uint64_t last_seen_seq_{0};
  /// RCL_ROS_TIME wajib: itu tipe jam yang dipakai controller_manager untuk
  /// argumen 'time' di read()/write(), baik use_sim_time true maupun false.
  /// Membandingkan dua rclcpp::Time dengan tipe jam berbeda melempar
  /// exception, jadi tipe di sini harus cocok.
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  bool have_cmd_{false};
  bool warned_stale_{false};
  bool warned_vy_{false};

  /// Effort yang benar-benar diterapkan setelah klem dan pembatas laju.
  /// Juga yang dilaporkan read().
  std::array<double, N_SIDES> applied_effort_{};

  // ---- parameter ----
  std::string backend_{"gz_topic"};

  /// Topik effort per sisi dari asv_control/thrust_allocator.
  std::string left_effort_cmd_topic_{"/asv/thrusters/left/effort"};
  std::string right_effort_cmd_topic_{"/asv/thrusters/right/effort"};

  // CATATAN: beam, koefisien redaman, batas kecepatan dan batas percepatan
  // TIDAK ADA LAGI di sini. Semuanya milik kapal, bukan milik aktuator, dan
  // sekarang tinggal di asv_control/thrust_allocator.py beserta
  // config/asv_control.yaml. Jangan dikembalikan ke sini: dua salinan akan
  // menyimpang diam-diam, persis seperti max_thrust dengan max_thrust_cmd.

  /// Pembatas laju perubahan effort (1/s), melindungi ESC dari lonjakan
  /// arus saat perintah melompat. Ini batas AKTUATOR, berbeda maksud dari
  /// batas percepatan kapal yang ada di allocator.
  /// 0.0 = mati (default), supaya perilakunya tidak berubah tanpa diminta.
  double max_effort_rate_{0.0};

  /// Detik tanpa perintah effort baru -> thrust dinolkan. Untuk kapal ini
  /// bukan fitur opsional: kapal yang kehilangan perintah terus meluncur.
  /// Sekarang ini juga yang menangkap matinya node allocator.
  double cmd_timeout_{0.5};

  /// Batas gaya dorong plugin VRX. HARUS sama dengan max_thrust_cmd dan
  /// min_thrust_cmd di asv.urdf.xacro, kalau tidak Gazebo memotong diam-diam.
  double max_thrust_{25.0};
  double min_thrust_{-18.0};

  /// Effort di bawah ini dianggap nol. DEFAULT 0.0, karena firmware Raspi
  /// TIDAK punya deadband sama sekali -- nilai bukan-nol di sini membuat
  /// simulasi berbeda dari hardware pada effort kecil. Naikkan hanya kalau
  /// kamu sengaja ingin menekan derai perintah halus, dan catat di naskah.
  double effort_deadband_{0.0};

  /// Kalibrasi PWM per sisi, dari esc_config.txt di Raspi.
  /// CATATAN: konfig yang ada sekarang memakai left_pwm_max = 1500 yang
  /// SAMA DENGAN neutral, sehingga span maju sisi kiri nol dan thruster
  /// kiri tidak bisa maju sama sekali. Default di sini memakai 2000 (nilai
  /// yang benar); isi 1500 lewat parameter kalau mau membuktikan efeknya.
  struct PwmCal { double min; double neutral; double max; };
  std::array<PwmCal, N_SIDES> pwm_cal_{{{1000.0, 1500.0, 2000.0},
                                        {1000.0, 1500.0, 2000.0}}};

  /// Pangkat kurva PWM ke thrust. 2.0 = kuadratik (fisika propeler),
  /// 1.0 = linear (perilaku versi sebelumnya, untuk pembanding).
  double thrust_exponent_{2.0};

  /// Terbitkan lebar pulsa yang dihitung. Di backend serial ini PREDIKSI
  /// atas apa yang mestinya dikeluarkan Raspi dengan kalibrasi yang sama,
  /// bukan hasil ukur -- berguna untuk dibandingkan dengan log Raspi.
  bool publish_pwm_{true};
  std::string left_pwm_topic_{"/asv/thrusters/left/pwm"};
  std::string right_pwm_topic_{"/asv/thrusters/right/pwm"};

  /// Satu thruster sering terpasang cermin dari yang lain.
  bool left_reversed_{false};
  bool right_reversed_{false};

  // ---- khusus serial ----
  std::string serial_device_{"/dev/ttyUSB0"};
  int serial_baud_{115200};
  int serial_fd_{-1};

  // ---- khusus gz_topic ----
  std::string left_topic_{"/wamv/thrusters/left/thrust"};
  std::string right_topic_{"/wamv/thrusters/right/thrust"};
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_left_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_right_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_pwm_left_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_pwm_right_;

  // ---- node internal ----
  // Dipakai untuk subscription /cmd_vel di kedua backend, dan untuk
  // publisher thrust di backend gz_topic. Subscription WAJIB di-spin,
  // jadi ada executor di thread sendiri -- berbeda dari versi sebelumnya
  // yang hanya menerbitkan dan karena itu tidak perlu spin.
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_effort_left_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_effort_right_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;

  rclcpp::Logger logger_{rclcpp::get_logger("AsvSystemHardware")};
  /// Clock terpisah untuk makro *_THROTTLE, bebas dari node_.
  rclcpp::Clock clock_{RCL_STEADY_TIME};
};

}  // namespace asv_hardware

#endif  // ASV_HARDWARE__ASV_SYSTEM_HARDWARE_HPP_