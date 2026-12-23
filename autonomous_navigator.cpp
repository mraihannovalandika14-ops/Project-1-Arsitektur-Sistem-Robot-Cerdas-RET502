// autonomous_navigator.cpp  (versi final 5)
// Node otonom UTS Arsitektur Robot - simulasi KKI darat Lintasan A (ROS 2 Jazzy + Gazebo Harmonic)
//
// Arena 4 x 4 m, robot spawn di E1 menghadap UTARA. Rute berlawanan arah jarum jam:
//   Klaster 1 (kolom E, 3 gerbang, naik) -> Klaster 2 (baris 5 C5-D5, 4 gerbang, ke barat)
//   -> Klaster 3 (kolom A-B, 3 gerbang, turun) -> jalur bawah melewati SELA antara Balok Biru (utara jalur) dan
//   Balok Teal (selatan jalur) dengan 2 titik foto -> LURUS ke Bola Biru docking di E1 -> PARKIR_SELESAI
//
// State machine:
//   PREPARATION -> FOLLOW <-> PASS_THROUGH            (marker following merah/hijau, 10 gerbang)
//   -> RETURN_WAYPOINTS (titik antara berbasis pose; titik foto: PHOTO_ALIGN -> PHOTO_SNAP) -> DOCK_APPROACH -> PARKIR_SELESAI
//
// Misi foto : di titik foto robot BERHENTI, berputar MENGHADAP balok (bearing pose + centering HSV), menunggu
//             konfirmasi HSV (balok terlihat jelas), lalu cv::imwrite() ke ~/uts_robot_photos dan diverifikasi
//             (file ada & ukuran > 0). Rute baru dilanjutkan setelah foto benar-benar tersimpan.
// Parkir    : begitu bola biru cukup dekat (lebar blob ATAU jarak pose) -> cmd_vel = 0 dan state PARKIR_SELESAI
//             (terkunci, tidak ada gerakan lagi).
// Kemudi    : gerbang berselang-seling seperti peta KKI + pass-through melengkung -> lintasan S yang luwes
// Keselamatan: corridor check kamera + penjaga dinding + peta statis (jarak aman dari bola/balok).
// Pose      : /odom adalah pose asli simulator (tanpa drift). Frame map->odom dipublikasikan node ini.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "opencv2/opencv.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------------------------
// Geometri arena (HARUS identik dengan worlds/kki_field.sdf)
// ---------------------------------------------------------------------------------------------
struct GateDef { double x; double y; double heading_deg; };
constexpr GateDef kGates[10] = {
  {1.55, -0.55, 84.0},  {1.42, 0.05, 88.0},   {1.55, 0.65, 84.0},                           // klaster 1: kolom E, berselang-seling
  {1.05, 1.40, 180.0},  {0.50, 1.40, 180.0},  {-0.05, 1.40, 180.0}, {-0.60, 1.40, 180.0},   // klaster 2: baris 5 (C5-D5)
  {-1.15, 0.70, -98.0}, {-1.35, 0.10, -94.0}, {-1.40, -0.50, -88.0}};                       // klaster 3: miring turun ke kiri
constexpr int kNumGates = 10;
constexpr double kGateHalfWidth = 0.28;
constexpr double kBallRadius = 0.05;
constexpr double kBlueBlock[2] = {-0.95, -0.85};    // utara jalur bawah
constexpr double kTealBlock[2] = {-0.55, -1.75};    // selatan jalur bawah
constexpr double kDockBall[2] = {1.85, -1.30};      // segaris dengan jalur bawah (y = -1.30)
constexpr double kDockBallRadius = 0.08;
constexpr double kApproachDist = 0.45;   // titik pendekatan di belakang gerbang yang tikungannya tajam
constexpr double kArenaHalf = 2.0;
constexpr double kRobotHalfWidth = 0.09;
// Titik antara jalur bawah. photo: 0 = tidak ada, 1 = foto balok biru, 2 = foto balok teal
struct MissionWp { double x; double y; int photo; };
constexpr MissionWp kMission[5] = {
  {-1.45, -0.95, 1},   // 0.51 m dari balok biru -> berhenti, hadap balok biru, foto 1
  {-1.25, -1.30, 0},   // gerbang masuk sela antara dua balok (garis y = -1.30)
  {-1.00, -1.40, 2},   // 0.57 m dari balok teal -> berhenti, hadap balok teal, foto 2
  {-0.15, -1.30, 0},   // tepat di tengah sela balok biru - balok teal
  {1.00, -1.30, 0}};   // lurus menuju bola docking
constexpr int kNumMission = 5;

// ---------------------------------------------------------------------------------------------
// Ambang warna HSV (OpenCV: H 0..180, S/V 0..255)
// ---------------------------------------------------------------------------------------------
struct HueRange { int lo; int hi; };
constexpr int kSatMin = 100;
constexpr int kValMin = 40;
constexpr HueRange kHueRed1{0, 8};
constexpr HueRange kHueRed2{172, 180};
constexpr HueRange kHueGreen{35, 72};
constexpr HueRange kHueTeal{78, 94};
constexpr HueRange kHueBall{96, 111};
constexpr HueRange kHueBlock{112, 130};

constexpr double kGateBallRatio = kGateHalfWidth / (2.0 * kBallRadius);  // setengah lebar gerbang / diameter bola (px)

struct Blob
{
  bool valid{false};
  double cx{0.0}, cy{0.0}, w{0.0}, h{0.0}, area{0.0};
  cv::Rect box;
};

struct Detections
{
  Blob red, green, teal, block, ball;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
};

enum class State
{
  PREPARATION, FOLLOW, PASS_THROUGH, RETURN_WAYPOINTS, PHOTO_ALIGN, PHOTO_SNAP,
  DOCK_APPROACH, PARKIR_SELESAI
};

const char * stateName(State s)
{
  switch (s) {
    case State::PREPARATION: return "PREPARATION";
    case State::FOLLOW: return "FOLLOW";
    case State::PASS_THROUGH: return "PASS_THROUGH";
    case State::PHOTO_ALIGN: return "PHOTO_ALIGN";
    case State::PHOTO_SNAP: return "PHOTO_SNAP";
    case State::RETURN_WAYPOINTS: return "RETURN_WAYPOINTS";
    case State::DOCK_APPROACH: return "DOCK_APPROACH";
    case State::PARKIR_SELESAI: return "PARKIR_SELESAI";
  }
  return "?";
}

Blob largestBlob(const cv::Mat & mask, double min_area)
{
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  Blob best;
  for (const auto & c : contours) {
    const double a = cv::contourArea(c);
    if (a < min_area || a <= best.area) {continue;}
    const cv::Rect r = cv::boundingRect(c);
    best.valid = true;
    best.area = a;
    best.box = r;
    best.cx = r.x + r.width * 0.5;
    best.cy = r.y + r.height * 0.5;
    best.w = r.width;
    best.h = r.height;
  }
  return best;
}

std::string expandHome(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * home = std::getenv("HOME");
    if (home) {return std::string(home) + p.substr(1);}
  }
  return p;
}

double wrapAngle(double a)
{
  while (a > kPi) {a -= 2.0 * kPi;}
  while (a < -kPi) {a += 2.0 * kPi;}
  return a;
}

double withMin(double w, double min_abs)
{
  return (std::fabs(w) < min_abs) ? std::copysign(min_abs, w) : w;
}

}  // namespace

class AutonomousNavigator : public rclcpp::Node
{
public:
  using Twist = geometry_msgs::msg::Twist;

  AutonomousNavigator()
  : Node("autonomous_navigator")
  {
    max_linear_ = declare_parameter<double>("max_linear", 0.18);
    max_angular_ = declare_parameter<double>("max_angular", 1.2);
    kp_steer_ = declare_parameter<double>("kp_steer", 1.4);
    search_ang_ = declare_parameter<double>("search_angular", 0.7);
    search_dir_ = declare_parameter<double>("search_direction", 1.0);    // +1 = putar KIRI (rute CCW)
    pass_distance_ = declare_parameter<double>("pass_distance", 0.55);
    pass_sep_ratio_ = declare_parameter<double>("pass_sep_ratio", 0.65);
    red_on_right_ = declare_parameter<bool>("red_on_right", false);      // false: merah = sisi dalam = KIRI (CCW)
    photo_confirm_h_ = declare_parameter<double>("photo_confirm_height", 90.0);   // tinggi blob HSV (px) = balok terlihat jelas
    map_clear_ = declare_parameter<double>("map_clearance", 0.10);
    photo_pause_ = declare_parameter<double>("photo_pause", 1.5);
    dock_speed_ = declare_parameter<double>("dock_speed", 0.09);
    dock_stop_w_ = declare_parameter<double>("dock_stop_width", 170.0);  // lebar bola (px) -> sekitar 0.3 m dari kamera
    dock_park_dist_ = declare_parameter<double>("dock_park_distance", 0.38);  // jarak pusat robot - pusat bola (m)
    dock_x_ = declare_parameter<double>("dock_x", kDockBall[0]);
    dock_y_ = declare_parameter<double>("dock_y", kDockBall[1]);
    wp_tol_ = declare_parameter<double>("waypoint_tolerance", 0.18);
    start_delay_ = declare_parameter<double>("start_delay", 3.0);
    lost_hold_ = declare_parameter<double>("lost_hold", 0.4);
    min_blob_area_ = declare_parameter<double>("min_blob_area", 30.0);
    hfov_ = declare_parameter<double>("camera_hfov", 1.6);
    safe_look_ = declare_parameter<double>("safe_look", 0.55);
    safe_stop_ = declare_parameter<double>("safe_stop", 0.18);
    safe_clear_ = declare_parameter<double>("safe_clearance", 0.07);
    k_avoid_ = declare_parameter<double>("k_avoid", 0.9);
    wall_look_ = declare_parameter<double>("wall_look", 0.35);
    wall_stop_ = declare_parameter<double>("wall_stop", 0.12);
    spawn_x_ = declare_parameter<double>("spawn_x", 1.50);
    spawn_y_ = declare_parameter<double>("spawn_y", -1.60);
    spawn_yaw_ = declare_parameter<double>("spawn_yaw", kPi / 2.0);
    photo_dir_ = expandHome(declare_parameter<std::string>("photo_dir", "~/uts_robot_photos"));

    std::error_code ec;
    std::filesystem::create_directories(photo_dir_, ec);

    cmd_pub_ = create_publisher<Twist>("/cmd_vel", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/trajectory", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/mission_status", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>("/debug/image", 5);
    hud_pub_ = create_publisher<sensor_msgs::msg::Image>("/hud/image", 5);
    arena_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/arena_markers", rclcpp::QoS(1).transient_local().reliable());
    static_tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&AutonomousNavigator::imageCb, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 20, std::bind(&AutonomousNavigator::odomCb, this, std::placeholders::_1));

    path_.header.frame_id = "map";
    // peta statis rintangan untuk jaga jarak: bola gerbang (r=0.05) dan balok (r konservatif 0.12)
    for (const auto & g : kGates) {
      const double t = g.heading_deg * kPi / 180.0;
      const double rx = std::sin(t), ry = -std::cos(t);
      obstacles_.push_back({g.x + kGateHalfWidth * rx, g.y + kGateHalfWidth * ry, kBallRadius});
      obstacles_.push_back({g.x - kGateHalfWidth * rx, g.y - kGateHalfWidth * ry, kBallRadius});
    }
    obstacles_.push_back({kBlueBlock[0], kBlueBlock[1], 0.12});
    obstacles_.push_back({kTealBlock[0], kTealBlock[1], 0.12});
    publishArena();

    control_timer_ = create_wall_timer(50ms, std::bind(&AutonomousNavigator::controlLoop, this));
    hud_timer_ = create_wall_timer(200ms, std::bind(&AutonomousNavigator::publishHud, this));

    RCLCPP_INFO(get_logger(), "autonomous_navigator siap. Foto disimpan di: %s", photo_dir_.c_str());
  }

private:
  // =============================== CALLBACKS ===============================
  void publishMapToOdom(double x, double y, double yaw)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = "map";
    t.child_frame_id = "odom";
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.z = std::sin(yaw / 2.0);
    t.transform.rotation.w = std::cos(yaw / 2.0);
    static_tf_->sendTransform(t);
  }

  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const double ox = msg->pose.pose.position.x;
    const double oy = msg->pose.pose.position.y;
    const auto & q = msg->pose.pose.orientation;
    const double oyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    // Deteksi otomatis frame /odom pada pesan pertama (robot masih diam di titik spawn):
    //  - dekat pose spawn  -> /odom = frame world Gazebo  -> map->odom = identitas
    //  - dekat (0,0)       -> /odom relatif terhadap awal -> map->odom = pose spawn
    if (!offset_ready_) {
      if (std::hypot(ox - spawn_x_, oy - spawn_y_) < 0.35) {
        off_x_ = 0.0; off_y_ = 0.0; off_yaw_ = 0.0;
        RCLCPP_INFO(get_logger(), "Frame /odom = world Gazebo (pose asli). map->odom = identitas.");
      } else if (std::hypot(ox, oy) < 0.35) {
        off_x_ = spawn_x_; off_y_ = spawn_y_; off_yaw_ = spawn_yaw_;
        RCLCPP_INFO(get_logger(), "Frame /odom relatif awal. map->odom = pose spawn (%.2f, %.2f).", spawn_x_, spawn_y_);
      } else {
        off_x_ = 0.0; off_y_ = 0.0; off_yaw_ = 0.0;
        RCLCPP_WARN(get_logger(), "Pose /odom awal (%.2f, %.2f) tidak cocok dengan spawn; map->odom = identitas.", ox, oy);
      }
      publishMapToOdom(off_x_, off_y_, off_yaw_);
      offset_ready_ = true;
    }

    const double c = std::cos(off_yaw_), s = std::sin(off_yaw_);
    map_x_ = off_x_ + c * ox - s * oy;
    map_y_ = off_y_ + s * ox + c * oy;
    map_yaw_ = wrapAngle(off_yaw_ + oyaw);
    sog_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    double cog = std::fmod(90.0 - map_yaw_ * 180.0 / kPi, 360.0);
    if (cog < 0.0) {cog += 360.0;}
    cog_deg_ = cog;  // 0 = Utara (+Y), 90 = Timur (+X)
    odom_ok_ = true;

    if (!have_path_pt_ || std::hypot(map_x_ - last_px_, map_y_ - last_py_) > 0.04) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "map";
      ps.header.stamp = now();
      ps.pose.position.x = map_x_;
      ps.pose.position.y = map_y_;
      ps.pose.orientation.z = std::sin(map_yaw_ / 2.0);
      ps.pose.orientation.w = std::cos(map_yaw_ / 2.0);
      path_.poses.push_back(ps);
      path_.header.stamp = ps.header.stamp;
      path_pub_->publish(path_);
      last_px_ = map_x_;
      last_py_ = map_y_;
      have_path_pt_ = true;
    }
  }

  void imageCb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge: %s", e.what());
      return;
    }
    latest_bgr_ = cv_ptr->image;
    img_w_ = latest_bgr_.cols;
    img_h_ = latest_bgr_.rows;

    cv::Mat blur, hsv;
    cv::GaussianBlur(latest_bgr_, blur, cv::Size(3, 3), 0);
    cv::cvtColor(blur, hsv, cv::COLOR_BGR2HSV);

    static const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    auto hueMask = [&](const HueRange & hr, cv::Mat & out) {
        cv::inRange(hsv, cv::Scalar(hr.lo, kSatMin, kValMin), cv::Scalar(hr.hi, 255, 255), out);
        cv::morphologyEx(out, out, cv::MORPH_OPEN, kernel);
      };

    cv::Mat red1, red2, red, green, teal, block, ball;
    hueMask(kHueRed1, red1);
    hueMask(kHueRed2, red2);
    cv::bitwise_or(red1, red2, red);
    hueMask(kHueGreen, green);
    hueMask(kHueTeal, teal);
    hueMask(kHueBlock, block);
    hueMask(kHueBall, ball);

    det_.red = largestBlob(red, min_blob_area_);
    det_.green = largestBlob(green, min_blob_area_);
    det_.teal = largestBlob(teal, min_blob_area_ * 2.0);
    det_.block = largestBlob(block, min_blob_area_ * 2.0);
    det_.ball = largestBlob(ball, min_blob_area_);
    det_.stamp = now();
    image_ok_ = true;

    // ---- gambar debug ----
    cv::Mat overlay = latest_bgr_.clone();
    auto draw = [&](const Blob & b, const cv::Scalar & col, const std::string & label) {
        if (!b.valid) {return;}
        cv::rectangle(overlay, b.box, col, 2);
        cv::putText(overlay, label, cv::Point(b.box.x, std::max(12, b.box.y - 4)),
          cv::FONT_HERSHEY_SIMPLEX, 0.45, col, 1);
      };
    draw(det_.red, cv::Scalar(0, 0, 255), "R");
    draw(det_.green, cv::Scalar(0, 255, 0), "G");
    draw(det_.teal, cv::Scalar(255, 255, 0), "TEAL");
    draw(det_.block, cv::Scalar(255, 0, 0), "BLOK BIRU");
    draw(det_.ball, cv::Scalar(0, 165, 255), "BOLA DOCK");
    cv::line(overlay, cv::Point(img_w_ / 2, 0), cv::Point(img_w_ / 2, img_h_), cv::Scalar(200, 200, 200), 1);
    if (target_x_valid_) {
      cv::line(overlay, cv::Point(static_cast<int>(target_x_), 0),
        cv::Point(static_cast<int>(target_x_), img_h_), cv::Scalar(0, 255, 255), 2);
    }
    cv::putText(overlay, std::string("STATE: ") + stateName(state_), cv::Point(8, 18),
      cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 1);
    cv::putText(overlay, "Gerbang: " + std::to_string(gates_passed_) + "/10", cv::Point(8, 38),
      cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 1);
    latest_overlay_ = overlay;
    debug_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", overlay).toImageMsg());
  }

  // =============================== UTILITAS LOGIKA ===============================
  bool detFresh(const rclcpp::Time & t) const
  {
    return image_ok_ && (t - det_.stamp).seconds() < 0.6;
  }

  bool photosComplete() const {return photo_blue_done_ && photo_teal_done_;}

  void setState(State s)
  {
    if (s == state_) {return;}
    RCLCPP_INFO(get_logger(), "[STATE] %s -> %s", stateName(state_), stateName(s));
    state_ = s;
    state_since_ = now();
  }

  Twist makeCmd(double v, double w) const
  {
    Twist t;
    t.linear.x = v;
    t.angular.z = w;
    return t;
  }

  bool blobInView(const Blob & b) const
  {
    return b.valid && b.cx > 0.03 * img_w_ && b.cx < 0.97 * img_w_;
  }

  const Blob & pendingBlob() const {return pending_photo_ == 1 ? det_.block : det_.teal;}

  void startMissionPhoto(int kind)
  {
    pending_photo_ = kind;
    photo_saved_ = false;
    align_ok_ = 0;
    save_fail_ = 0;
    RCLCPP_INFO(get_logger(), "[POSITION-LOG] Titik foto: balok %s -> berhenti & menghadap balok",
      kind == 1 ? "BIRU (Surface Imaging)" : "TEAL (Underwater)");
    setState(State::PHOTO_ALIGN);
  }

  // Simpan foto + verifikasi file benar-benar ada. true bila sukses.
  bool savePhoto()
  {
    const std::string stem = (pending_photo_ == 1) ? "photo1_surface_blue_block" : "photo2_underwater_teal_block";
    std::error_code ec;
    std::filesystem::create_directories(photo_dir_, ec);
    const std::string path = photo_dir_ + "/" + stem + ".png";
    if (latest_bgr_.empty()) {
      RCLCPP_ERROR(get_logger(), "Belum ada frame kamera untuk difoto");
      return false;
    }
    bool ok = false;
    try {
      ok = cv::imwrite(path, latest_bgr_);
    } catch (const cv::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv::imwrite exception: %s", e.what());
    }
    const bool exists = std::filesystem::exists(path, ec);
    const unsigned long long sz = exists ? static_cast<unsigned long long>(std::filesystem::file_size(path, ec)) : 0ULL;
    if (ok && exists && sz > 0) {
      if (!latest_overlay_.empty()) {cv::imwrite(photo_dir_ + "/" + stem + "_deteksi.png", latest_overlay_);}
      RCLCPP_INFO(get_logger(), "[POSITION-LOG] Foto tersimpan: %s (%llu byte)", path.c_str(), sz);
      if (pending_photo_ == 1) {photo_blue_done_ = true;} else {photo_teal_done_ = true;}
      return true;
    }
    RCLCPP_ERROR(get_logger(), "Gagal menyimpan foto ke %s (imwrite=%d, ada=%d)", path.c_str(), ok, exists);
    return false;
  }

  // err > 0: target di kanan citra. Merah/hijau: sisi ditentukan red_on_right_
  bool computeSteering(double & err, double & sep_ratio, bool & both)
  {
    const Blob & r = det_.red;
    const Blob & g = det_.green;
    const double W = img_w_;
    const double s = red_on_right_ ? 1.0 : -1.0;   // +1: merah di kanan hijau, -1: merah di kiri hijau
    double target = 0.0;
    both = false;
    sep_ratio = 0.0;
    if (r.valid && g.valid) {
      const double ratio = std::max(r.w, g.w) / std::max(1.0, std::min(r.w, g.w));
      if (ratio <= 3.0) {
        target = 0.5 * (r.cx + g.cx);
        sep_ratio = s * (r.cx - g.cx) / W;   // positif bila urutan merah/hijau benar
        both = true;
      } else if (r.w > g.w) {
        target = r.cx - s * kGateBallRatio * r.w;
      } else {
        target = g.cx + s * kGateBallRatio * g.w;
      }
    } else if (r.valid) {
      target = r.cx - s * kGateBallRatio * r.w;   // arahkan ke sisi celah gerbang
    } else if (g.valid) {
      target = g.cx + s * kGateBallRatio * g.w;
    } else {
      target_x_valid_ = false;
      return false;
    }
    target_x_ = target;
    target_x_valid_ = true;
    err = std::clamp((target - W / 2.0) / (W / 2.0), -1.5, 1.5);
    return true;
  }

  // Lapisan keselamatan: kamera (corridor check, opsional) + penjaga dinding (pose).
  void applySafety(Twist & cmd, bool fresh, bool use_camera)
  {
    double v_scale = 1.0, w_add = 0.0;
    bool blocked = false;

    if (use_camera && fresh) {
      const double f = (img_w_ / 2.0) / std::tan(hfov_ / 2.0);
      struct Obs {const Blob * b; double size; double radius; bool use_h;};
      const Obs obs[4] = {
        {&det_.red, 2.0 * kBallRadius, kBallRadius, false},
        {&det_.green, 2.0 * kBallRadius, kBallRadius, false},
        {&det_.teal, 0.20, 0.10, true},
        {&det_.block, 0.20, 0.10, true}};
      double best_d = 1e9, best_lat = 0.0;
      for (const auto & o : obs) {
        if (!o.b->valid) {continue;}
        const double px = o.use_h ? o.b->h : o.b->w;
        if (px < 4.0) {continue;}
        const double depth = f * o.size / px;
        const double lat = (o.b->cx - img_w_ / 2.0) * depth / f;   // + = kanan robot
        const double corridor = kRobotHalfWidth + safe_clear_ + o.radius;
        if (depth < safe_look_ && std::fabs(lat) < corridor && depth < best_d) {
          best_d = depth;
          best_lat = lat;
        }
      }
      if (best_d < 1e8) {
        const double c = std::clamp((safe_look_ - best_d) / (safe_look_ - safe_stop_), 0.0, 1.0);
        v_scale = std::min(v_scale, 1.0 - c);
        w_add += (best_lat >= 0.0 ? 1.0 : -1.0) * k_avoid_ * c;
        if (best_d <= safe_stop_) {blocked = true;}
      }
    }

    {   // penjaga dinding: ray dari pose ke batas arena
      const double dx = std::cos(map_yaw_), dy = std::sin(map_yaw_);
      double tmin = 1e9;
      if (dx > 1e-6) {tmin = std::min(tmin, (kArenaHalf - map_x_) / dx);}
      if (dx < -1e-6) {tmin = std::min(tmin, (-kArenaHalf - map_x_) / dx);}
      if (dy > 1e-6) {tmin = std::min(tmin, (kArenaHalf - map_y_) / dy);}
      if (dy < -1e-6) {tmin = std::min(tmin, (-kArenaHalf - map_y_) / dy);}
      const double front = tmin - kRobotHalfWidth;
      if (odom_ok_ && front < wall_look_) {
        const double c = std::clamp((wall_look_ - front) / (wall_look_ - wall_stop_), 0.0, 1.0);
        v_scale = std::min(v_scale, 1.0 - c);
        const double cross = dy * map_x_ - dx * map_y_;   // pusat arena di kiri -> belok kiri
        w_add += (cross >= 0.0 ? 1.0 : -1.0) * k_avoid_ * c;
        if (front <= wall_stop_) {blocked = true;}
      }
    }

    {   // peta statis: jaga celah bebas dari bola gerbang & balok yang posisinya diketahui (termasuk yang tidak terlihat kamera)
      double best_c = 1e9, best_sin = 0.0;
      for (const auto & o : obstacles_) {
        const double dx = o[0] - map_x_, dy = o[1] - map_y_;
        const double c = std::hypot(dx, dy) - o[2] - kRobotHalfWidth;   // celah bebas sasis - rintangan
        const double ang = wrapAngle(std::atan2(dy, dx) - map_yaw_);    // + = rintangan di kiri
        if (c < map_clear_ && c < best_c && std::fabs(ang) < 2.1) {
          best_c = c;
          best_sin = std::sin(ang);
        }
      }
      if (best_c < 1e8) {
        const double sdist = std::clamp((map_clear_ - best_c) / map_clear_, 0.0, 1.0);
        v_scale = std::min(v_scale, 1.0 - 0.6 * sdist);
        w_add += (best_sin > 0.05 ? -1.0 : 1.0) * k_avoid_ * sdist;   // rintangan kiri -> belok kanan, selain itu kiri
      }
    }

    cmd.linear.x *= v_scale;
    cmd.angular.z = std::clamp(cmd.angular.z + w_add, -max_angular_, max_angular_);
    if (blocked) {
      cmd.linear.x = 0.0;
      if (std::fabs(cmd.angular.z) < 0.4) {cmd.angular.z = (w_add >= 0.0 ? 0.4 : -0.4);}
    }
    cmd.angular.z = 0.5 * prev_w_ + 0.5 * cmd.angular.z;   // pelunakan kemudi
    prev_w_ = cmd.angular.z;
    if (v_scale < 0.999 || std::fabs(w_add) > 1e-6) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "[SAFETY] v x%.2f, w_add %.2f%s", v_scale, w_add, blocked ? " (BLOCKED -> putar menjauh)" : "");
    }
  }

  void parkNow(const char * reason)
  {
    dock_done_ = true;
    RCLCPP_INFO(get_logger(), "[POSITION-LOG] 6. Docking tercapai (%s). 7. Finish: PARKIR_SELESAI. cmd_vel = 0", reason);
    setState(State::PARKIR_SELESAI);
  }

  // =============================== STATE MACHINE ===============================
  void controlLoop()
  {
    const rclcpp::Time t = now();
    const bool fresh = detFresh(t);
    Twist cmd;   // default: berhenti total (linear.x = 0, angular.z = 0)

    switch (state_) {
      case State::PREPARATION: {
          if (!prep_anchor_ && odom_ok_ && image_ok_ && offset_ready_) {
            prep_anchor_ = true;
            prep_start_ = t;
            start_time_ = t;
            RCLCPP_INFO(get_logger(), "[POSITION-LOG] 1. Preparation: odom, TF & kamera OK");
          }
          if (prep_anchor_ && (t - prep_start_).seconds() >= start_delay_) {
            start_done_ = true;
            last_seen_ = t;
            RCLCPP_INFO(get_logger(), "[POSITION-LOG] 2. START (menghadap UTARA, naik kolom E)");
            setState(State::FOLLOW);
          }
          break;
        }

      case State::FOLLOW: {
          // Tikungan tajam: menuju titik pendekatan dulu (lewat odom), baru ikuti marker
          if (!approach_done_ && gates_passed_ > 0 && gates_passed_ < kNumGates) {
            const int g = gates_passed_;
            const double th_g = kGates[g].heading_deg * kPi / 180.0;
            const double th_prev = kGates[g - 1].heading_deg * kPi / 180.0;
            if (std::fabs(wrapAngle(th_g - th_prev)) > 0.8) {
              const double ax = kGates[g].x - kApproachDist * std::cos(th_g);
              const double ay = kGates[g].y - kApproachDist * std::sin(th_g);
              if (std::hypot(ax - map_x_, ay - map_y_) > 0.20) {
                const double e = wrapAngle(std::atan2(ay - map_y_, ax - map_x_) - map_yaw_);
                cmd = makeCmd(0.8 * max_linear_ * std::clamp(1.0 - 0.6 * std::fabs(e), 0.4, 1.0),
                  std::clamp(2.2 * e, -0.9, 0.9));
                applySafety(cmd, fresh, false);
                last_seen_ = t;      // cegah mode cari-marker aktif selama menuju titik pendekatan
                last_cmd_ = cmd;
                break;
              }
              // tiba di titik pendekatan: langsung putar KIRI mencari marker gerbang (bukan lurus terus)
              last_seen_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
              RCLCPP_INFO(get_logger(),
                "[POSITION-LOG] Titik pendekatan gerbang %d tercapai pose=(%.2f, %.2f) yaw=%.0f deg",
                g + 1, map_x_, map_y_, map_yaw_ * 180.0 / kPi);
            }
            approach_done_ = true;
          }
          double err = 0.0, sep = 0.0;
          bool both = false;
          if (fresh && computeSteering(err, sep, both)) {
            last_seen_ = t;
            if (both && sep > pass_sep_ratio_) {
              pass_x0_ = map_x_;
              pass_y0_ = map_y_;
                RCLCPP_INFO(get_logger(),
                "[POSITION-LOG] Gerbang %d: melewati (lurus %.2f m) pose=(%.2f, %.2f) yaw=%.0f deg",
                gates_passed_ + 1, pass_distance_, map_x_, map_y_, map_yaw_ * 180.0 / kPi);
              setState(State::PASS_THROUGH);
              break;
            }
            const double w = std::clamp(-kp_steer_ * err, -max_angular_, max_angular_);
            const double v = max_linear_ * std::clamp(1.0 - 0.8 * std::fabs(err), 0.15, 1.0);
            cmd = makeCmd(v, w);
            last_cmd_ = cmd;
          } else if ((t - last_seen_).seconds() < lost_hold_) {
            cmd = last_cmd_;
            cmd.linear.x *= 0.5;
          } else {
            cmd = makeCmd(0.0, search_dir_ * search_ang_);   // cari marker: putar KIRI
          }
          applySafety(cmd, fresh, true);
          break;
        }

      case State::PASS_THROUGH: {
          // Melewati gerbang secara MELENGKUNG (bukan lurus kaku): luruskan badan ke arah normal gerbang,
          // lalu pada separuh akhir mulai membelok ke gerbang berikutnya (posisi dari peta + pose).
          // Pada gerbang yang berselang-seling ini menghasilkan lintasan S yang halus.
          const int k = std::min(gates_passed_, kNumGates - 1);
          const double d = std::hypot(map_x_ - pass_x0_, map_y_ - pass_y0_);
          // Anti-macet: bila robot tidak maju selama 3 dtk -> mundur pelan 0.15 m (maks 2x), lalu paksa selesai
          const double now_s = t.seconds();
          bool force_done = false;
          if (back_until_ > now_s) {
            cmd = makeCmd(-0.08, 0.0);
            stall_t_ = now_s;
            stall_d_ = d;
            break;
          }
          if (stall_t_ < 0.0 || d - stall_d_ > 0.05) {
            stall_t_ = now_s;
            stall_d_ = d;
          } else if (now_s - stall_t_ > 3.0) {
            stall_t_ = now_s;
            stall_d_ = d;
            if (unstick_tries_ < 2) {
              unstick_tries_++;
              back_until_ = now_s + 1.9;   // 0.15 m dengan 0.08 m/s
              RCLCPP_WARN(get_logger(), "[POSITION-LOG] Gerbang %d: macet, mundur (percobaan %d/2) pose=(%.2f, %.2f)",
                gates_passed_ + 1, unstick_tries_, map_x_, map_y_);
              break;
            }
            force_done = true;
            RCLCPP_WARN(get_logger(), "[POSITION-LOG] Gerbang %d: tetap macet, paksa lanjut", gates_passed_ + 1);
          }
          const double prog = std::clamp(d / pass_distance_, 0.0, 1.0);
          const double th = kGates[k].heading_deg * kPi / 180.0;
          double desired = th;
          if (k + 1 < kNumGates) {
            const double bearing = std::atan2(kGates[k + 1].y - map_y_, kGates[k + 1].x - map_x_);
            const double blend = 0.7 * std::clamp((prog - 0.35) / 0.65, 0.0, 1.0);
            desired = wrapAngle(th + blend * wrapAngle(bearing - th));
          }
          const double e = wrapAngle(desired - map_yaw_);
          cmd = makeCmd(0.8 * max_linear_ * std::clamp(1.0 - 0.6 * std::fabs(e), 0.4, 1.0),
            std::clamp(2.2 * e, -0.9, 0.9));
          applySafety(cmd, fresh, false);   // penjaga dinding + jarak aman dari peta statis
          if (d >= pass_distance_ || force_done) {
            gates_passed_++;
            approach_done_ = false;
            stall_t_ = -1.0;
            unstick_tries_ = 0;
            back_until_ = 0.0;
            RCLCPP_INFO(get_logger(), "[POSITION-LOG] 3. Floating ball set %d/10 selesai", gates_passed_);
            last_seen_ = t;
            last_cmd_ = makeCmd(max_linear_ * 0.8, std::clamp(cmd.angular.z, -0.5, 0.5));
            if (gates_passed_ >= kNumGates) {
              wp_idx_ = 0;
              RCLCPP_INFO(get_logger(),
                "[POSITION-LOG] 10 gerbang selesai -> jalur bawah (foto balok biru & teal) -> docking E1");
              setState(State::RETURN_WAYPOINTS);
            } else {
              setState(State::FOLLOW);
            }
          }
          break;
        }

      // ---------- Jalur bawah: titik antara berbasis pose; titik foto menghentikan robot ----------
      case State::RETURN_WAYPOINTS: {
          if (wp_idx_ >= kNumMission) {setState(State::DOCK_APPROACH); break;}
          const MissionWp & wp = kMission[wp_idx_];
          const double dist = std::hypot(wp.x - map_x_, wp.y - map_y_);
          const double tol = (wp.photo != 0) ? 0.12 : wp_tol_;
          if (dist < tol) {
            const bool done = (wp.photo == 1 && photo_blue_done_) || (wp.photo == 2 && photo_teal_done_);
            if (wp.photo != 0 && !done) {startMissionPhoto(wp.photo); break;}
            RCLCPP_INFO(get_logger(), "[NAV] titik jalur bawah %d/%d tercapai", wp_idx_ + 1, kNumMission);
            wp_idx_++;
            break;
          }
          const double e = wrapAngle(std::atan2(wp.y - map_y_, wp.x - map_x_) - map_yaw_);
          const double v = (std::fabs(e) > 0.7) ? 0.0 : max_linear_ * std::clamp(std::cos(e), 0.2, 1.0);
          cmd = makeCmd(v, std::clamp(1.6 * e, -max_angular_, max_angular_));
          applySafety(cmd, fresh, true);
          break;
        }

      // ---------- Misi foto: berhenti -> menghadap balok -> konfirmasi HSV -> simpan -> lanjut ----------
      case State::PHOTO_ALIGN: {
          const double el = (t - state_since_).seconds();
          if (el < 0.4) {break;}                           // berhenti dulu (cmd = 0)
          const double tx = (pending_photo_ == 1) ? kBlueBlock[0] : kTealBlock[0];
          const double ty = (pending_photo_ == 1) ? kBlueBlock[1] : kTealBlock[1];
          const double e_pose = wrapAngle(std::atan2(ty - map_y_, tx - map_x_) - map_yaw_);   // + = balok di kiri
          const Blob & b = pendingBlob();
          double e = e_pose;
          if (fresh && blobInView(b) && std::fabs(e_pose) < 0.4) {   // penyempurnaan centering dengan citra HSV
            const double f = (img_w_ / 2.0) / std::tan(hfov_ / 2.0);
            e = -std::atan((b.cx - img_w_ / 2.0) / f);
          }
          if (std::fabs(e) < 0.05) {
            if (++align_ok_ >= 5) {setState(State::PHOTO_SNAP);}
          } else {
            align_ok_ = 0;
            cmd = makeCmd(0.0, withMin(std::clamp(1.5 * e, -0.6, 0.6), 0.10));
          }
          if (el > 8.0) {setState(State::PHOTO_SNAP);}
          break;
        }

      case State::PHOTO_SNAP: {
          const double el = (t - state_since_).seconds();
          const Blob & b = pendingBlob();
          const bool vis = fresh && blobInView(b) && b.h >= photo_confirm_h_;
          if (!photo_saved_ && el >= 0.6 && (vis || el >= 2.5)) {
            if (vis) {
              RCLCPP_INFO(get_logger(), "[POSITION-LOG] Balok terkonfirmasi HSV (tinggi %.0f px) -> ambil foto", b.h);
            } else {
              RCLCPP_WARN(get_logger(), "Balok belum terkonfirmasi HSV (tinggi %.0f px); foto tetap diambil",
                b.valid ? b.h : 0.0);
            }
            if (savePhoto()) {
              photo_saved_ = true;
            } else if (++save_fail_ >= 3) {
              RCLCPP_ERROR(get_logger(), "Foto gagal 3x, misi dilanjutkan tanpa foto (cek izin folder %s)", photo_dir_.c_str());
              if (pending_photo_ == 1) {photo_blue_done_ = true;} else {photo_teal_done_ = true;}
              photo_saved_ = true;
            }
          }
          if (photo_saved_ && el >= photo_pause_) {   // lanjut hanya SETELAH foto tersimpan
            wp_idx_++;
            last_seen_ = t;
            setState(State::RETURN_WAYPOINTS);
          }
          break;
        }

      // ---------- Docking: berhenti TOTAL begitu target tercapai ----------
      case State::DOCK_APPROACH: {
          const double dist = std::hypot(dock_x_ - map_x_, dock_y_ - map_y_);
          const bool ball_ok = fresh && det_.ball.valid && det_.ball.w >= 8.0;
          if (dist <= dock_park_dist_) {parkNow("jarak pose"); break;}
          if (ball_ok) {
            last_ball_ = t;
            ball_max_w_ = std::max(ball_max_w_, det_.ball.w);
            if (det_.ball.w >= dock_stop_w_) {parkNow("bola biru cukup dekat"); break;}
            const double err = (det_.ball.cx - img_w_ / 2.0) / (img_w_ / 2.0);
            target_x_ = det_.ball.cx;
            target_x_valid_ = true;
            cmd = makeCmd(dock_speed_ * std::clamp(1.0 - 0.6 * std::fabs(err), 0.3, 1.0),
              std::clamp(-1.6 * err, -1.0, 1.0));
          } else if (ball_max_w_ >= 0.6 * dock_stop_w_ && (t - last_ball_).seconds() > 0.3) {
            parkNow("bola hilang dari citra saat sangat dekat");   // jangan berputar mencari lagi
            break;
          } else {
            // bola belum/tidak terlihat: menuju titik dock dari pose (tanpa berputar-putar)
            const double e = wrapAngle(std::atan2(dock_y_ - map_y_, dock_x_ - map_x_) - map_yaw_);
            cmd = makeCmd((std::fabs(e) > 0.8) ? 0.0 : dock_speed_, std::clamp(1.6 * e, -0.8, 0.8));
          }
          applySafety(cmd, fresh, false);   // hanya penjaga dinding
          break;
        }

      case State::PARKIR_SELESAI:
        break;   // terkunci: cmd_vel.linear.x = 0, cmd_vel.angular.z = 0
    }

    if (state_ == State::PARKIR_SELESAI) {cmd = Twist();}
    cmd_pub_->publish(cmd);
  }

  // =============================== VISUALISASI ===============================
  // Panel monitoring bergaya "Tampilan Sistem Monitoring Lintasan A" (gambar acuan KKI), dikirim sebagai Image
  void publishHud()
  {
    const int W = 780, H = 470;
    cv::Mat img(H, W, CV_8UC3, cv::Scalar(255, 224, 190));
    const cv::Scalar black(0, 0, 0), green(0, 140, 0), gray(110, 110, 110), white(255, 255, 255);
    auto txt = [&](const std::string & s, int x, int y, double sc = 0.5, cv::Scalar c = cv::Scalar(0, 0, 0), int th = 1) {
        cv::putText(img, s, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, sc, c, th, cv::LINE_AA);
      };
    auto box = [&](int x, int y, int w, int h, const cv::Scalar & fill) {
        cv::rectangle(img, cv::Point(x, y), cv::Point(x + w, y + h), fill, cv::FILLED);
        cv::rectangle(img, cv::Point(x, y), cv::Point(x + w, y + h), black, 1);
      };
    auto flag = [&](bool ok, int x, int y) {
        txt(ok ? "[OK]" : "[ ]", x, y, 0.5, ok ? green : gray, 1);
      };

    box(10, 8, 450, 56, white);
    txt("Tampilan Sistem Monitoring Lintasan A", 20, 28, 0.55, black, 1);
    txt("Nama Tim : ....................   PT: ...........", 20, 54, 0.45);
    txt("Lintasan : A", 18, 84, 0.5);
    txt(std::string("State : ") + stateName(state_), 200, 84, 0.5, cv::Scalar(150, 0, 0), 1);

    txt("Position-log:", 18, 112, 0.55, black, 1);
    int y = 136;
    const int dy = 24;
    txt("1. Preparation (monitoring & komunikasi)", 18, y); flag(prep_anchor_, 395, y); y += dy;
    txt("2. Start", 18, y); flag(start_done_, 395, y); y += dy;
    txt("3. Floating ball set 1-10", 18, y);
    txt(std::to_string(gates_passed_) + "/10", 395, y, 0.5, gates_passed_ >= 10 ? green : black, 1); y += dy;
    txt("4. Mission Surface Imaging (balok biru)", 18, y); flag(photo_blue_done_, 395, y); y += dy;
    txt("5. Mission Underwater (balok teal)", 18, y); flag(photo_teal_done_, 395, y); y += dy;
    txt("6. Docking", 18, y); flag(dock_done_, 395, y); y += dy;
    txt("7. Finish", 18, y); flag(state_ == State::PARKIR_SELESAI, 395, y); y += dy + 8;

    box(18, y, 300, 120, white);
    txt("Attitude (time-based log)", 26, y + 20, 0.5, black, 1);
    std::ostringstream a;
    a << std::fixed << std::setprecision(2) << "SOG : " << sog_ << " m/s (" << sog_ * 1.944 << " kn)";
    txt(a.str(), 26, y + 44);
    a.str(""); a << "COG : " << std::setprecision(0) << cog_deg_ << " deg (0=N, 90=E)";
    txt(a.str(), 26, y + 66);
    a.str(""); a << std::fixed << std::setprecision(2) << "Pos : (" << map_x_ << ", " << map_y_ << ") m";
    txt(a.str(), 26, y + 88);
    a.str(""); a << "Heading: " << std::setprecision(0) << map_yaw_ * 180.0 / kPi << " deg";
    txt(a.str(), 26, y + 110);

    const double elapsed = prep_anchor_ ? (now() - start_time_).seconds() : 0.0;
    const double battery = std::max(0.0, 100.0 - 0.03 * elapsed);   // simulasi
    std::ostringstream b;
    b << std::fixed << std::setprecision(0) << "Battery Level: " << battery << " % (simulasi)";
    txt(b.str(), 335, y + 36, 0.45);
    txt("Visual Video: /camera/image_raw (aktif)", 335, y + 60, 0.45);
    b.str(""); b << std::fixed << std::setprecision(0) << "Waktu: " << elapsed << " s";
    txt(b.str(), 335, y + 84, 0.45);

    // peta mini: trajectory graph (mapping)
    const int mx = 480, my = 70, ms = 290;
    const double scale = ms / (2.0 * kArenaHalf);
    auto px = [&](double x) {return static_cast<int>(mx + (x + kArenaHalf) * scale);};
    auto py = [&](double yv) {return static_cast<int>(my + (kArenaHalf - yv) * scale);};
    txt("Trajectory graph (mapping)", mx, my - 10, 0.5, black, 1);
    box(mx, my, ms, ms, white);
    for (int i = 1; i < 5; ++i) {
      const int gx = mx + i * ms / 5, gy = my + i * ms / 5;
      cv::line(img, cv::Point(gx, my), cv::Point(gx, my + ms), cv::Scalar(215, 215, 215), 1);
      cv::line(img, cv::Point(mx, gy), cv::Point(mx + ms, gy), cv::Scalar(215, 215, 215), 1);
    }
    const char cols[5] = {'A', 'B', 'C', 'D', 'E'};
    for (int i = 0; i < 5; ++i) {
      txt(std::string(1, cols[i]), mx + i * ms / 5 + ms / 10 - 4, my + ms + 16, 0.45);
      txt(std::to_string(5 - i), mx - 14, my + i * ms / 5 + ms / 10 + 4, 0.45);
    }
    const bool rr = red_on_right_;
    for (const auto & g : kGates) {
      const double th = g.heading_deg * kPi / 180.0;
      const double rx = std::sin(th), ry = -std::cos(th);
      const double sgn = rr ? 1.0 : -1.0;
      cv::circle(img, cv::Point(px(g.x + sgn * kGateHalfWidth * rx), py(g.y + sgn * kGateHalfWidth * ry)), 3, cv::Scalar(0, 0, 220), cv::FILLED);
      cv::circle(img, cv::Point(px(g.x - sgn * kGateHalfWidth * rx), py(g.y - sgn * kGateHalfWidth * ry)), 3, cv::Scalar(0, 170, 0), cv::FILLED);
    }
    cv::rectangle(img, cv::Point(px(kBlueBlock[0] - 0.1), py(kBlueBlock[1] + 0.1)), cv::Point(px(kBlueBlock[0] + 0.1), py(kBlueBlock[1] - 0.1)), cv::Scalar(200, 40, 40), cv::FILLED);
    cv::rectangle(img, cv::Point(px(kTealBlock[0] - 0.1), py(kTealBlock[1] + 0.1)), cv::Point(px(kTealBlock[0] + 0.1), py(kTealBlock[1] - 0.1)), cv::Scalar(140, 150, 0), cv::FILLED);
    cv::circle(img, cv::Point(px(kDockBall[0]), py(kDockBall[1])), 6, cv::Scalar(255, 120, 0), cv::FILLED);
    for (size_t i = 1; i < path_.poses.size(); ++i) {
      const auto & p0 = path_.poses[i - 1].pose.position;
      const auto & p1 = path_.poses[i].pose.position;
      cv::line(img, cv::Point(px(p0.x), py(p0.y)), cv::Point(px(p1.x), py(p1.y)), cv::Scalar(0, 120, 0), 2, cv::LINE_AA);
    }
    cv::circle(img, cv::Point(px(map_x_), py(map_y_)), 6, cv::Scalar(0, 140, 255), cv::FILLED);
    cv::line(img, cv::Point(px(map_x_), py(map_y_)),
      cv::Point(px(map_x_ + 0.22 * std::cos(map_yaw_)), py(map_y_ + 0.22 * std::sin(map_yaw_))), black, 2);
    txt("Start/Finish (E1)", px(kDockBall[0]) - 100, py(kDockBall[1]) + 18, 0.4);

    std_msgs::msg::Header hdr;
    hdr.stamp = now();
    hdr.frame_id = "hud";
    hud_pub_->publish(*cv_bridge::CvImage(hdr, "bgr8", img).toImageMsg());

    std_msgs::msg::String s;
    std::ostringstream ss;
    ss << "state=" << stateName(state_) << " gates=" << gates_passed_ << "/10 foto_biru=" << photo_blue_done_
       << " foto_teal=" << photo_teal_done_ << " dock=" << dock_done_;
    s.data = ss.str();
    status_pub_->publish(s);
  }

  void publishArena()
  {
    visualization_msgs::msg::MarkerArray arr;
    int id = 0;
    using M = visualization_msgs::msg::Marker;
    auto add = [&](const std::string & ns, int type, double x, double y, double z,
      double sx, double sy, double sz, float r, float g, float b) {
        M m;
        m.header.frame_id = "map";
        m.ns = ns;
        m.id = id++;
        m.type = type;
        m.action = M::ADD;
        m.pose.position.x = x;
        m.pose.position.y = y;
        m.pose.position.z = z;
        m.pose.orientation.w = 1.0;
        m.scale.x = sx; m.scale.y = sy; m.scale.z = sz;
        m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0f;
        arr.markers.push_back(m);
      };
    const double sgn = red_on_right_ ? 1.0 : -1.0;
    for (const auto & g : kGates) {
      const double t = g.heading_deg * kPi / 180.0;
      const double rx = std::sin(t), ry = -std::cos(t);
      add("gate_red", M::SPHERE, g.x + sgn * kGateHalfWidth * rx, g.y + sgn * kGateHalfWidth * ry, kBallRadius,
        2 * kBallRadius, 2 * kBallRadius, 2 * kBallRadius, 0.9f, 0.05f, 0.05f);
      add("gate_green", M::SPHERE, g.x - sgn * kGateHalfWidth * rx, g.y - sgn * kGateHalfWidth * ry, kBallRadius,
        2 * kBallRadius, 2 * kBallRadius, 2 * kBallRadius, 0.05f, 0.8f, 0.1f);
    }
    add("block_blue", M::CUBE, kBlueBlock[0], kBlueBlock[1], 0.1, 0.2, 0.2, 0.2, 0.1f, 0.1f, 0.85f);
    add("block_teal", M::CUBE, kTealBlock[0], kTealBlock[1], 0.1, 0.2, 0.2, 0.2, 0.0f, 0.6f, 0.55f);
    add("dock_ball", M::SPHERE, kDockBall[0], kDockBall[1], kDockBallRadius,
      2 * kDockBallRadius, 2 * kDockBallRadius, 2 * kDockBallRadius, 0.0f, 0.45f, 1.0f);
    const double e = kArenaHalf + 0.025, L = 2.0 * kArenaHalf + 0.1;
    add("wall", M::CUBE, 0.0, e, 0.15, L, 0.05, 0.3, 0.85f, 0.85f, 0.85f);
    add("wall", M::CUBE, 0.0, -e, 0.15, L, 0.05, 0.3, 0.85f, 0.85f, 0.85f);
    add("wall", M::CUBE, e, 0.0, 0.15, 0.05, 2.0 * kArenaHalf, 0.3, 0.85f, 0.85f, 0.85f);
    add("wall", M::CUBE, -e, 0.0, 0.15, 0.05, 2.0 * kArenaHalf, 0.3, 0.85f, 0.85f, 0.85f);
    arena_pub_->publish(arr);
  }

  // =============================== MEMBER ===============================
  double max_linear_, max_angular_, kp_steer_, search_ang_, search_dir_, pass_distance_, pass_sep_ratio_;
  double photo_confirm_h_, map_clear_, photo_pause_, dock_speed_, dock_stop_w_, dock_park_dist_, dock_x_, dock_y_;
  double wp_tol_, start_delay_, lost_hold_, min_blob_area_, hfov_;
  double safe_look_, safe_stop_, safe_clear_, k_avoid_, wall_look_, wall_stop_;
  double spawn_x_, spawn_y_, spawn_yaw_;
  bool red_on_right_;
  bool approach_done_ = false;
  double stall_t_ = -1.0, stall_d_ = 0.0, back_until_ = 0.0;
  int unstick_tries_ = 0;
  std::string photo_dir_;

  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_, hud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr arena_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_, hud_timer_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;

  Detections det_;
  cv::Mat latest_bgr_, latest_overlay_;
  std::vector<std::array<double, 3>> obstacles_;
  int img_w_{640}, img_h_{480};
  bool image_ok_{false}, odom_ok_{false}, offset_ready_{false};
  double off_x_{0}, off_y_{0}, off_yaw_{0};
  double map_x_{0}, map_y_{0}, map_yaw_{0}, cog_deg_{0}, sog_{0};
  nav_msgs::msg::Path path_;
  bool have_path_pt_{false};
  double last_px_{0}, last_py_{0};

  State state_{State::PREPARATION};
  State resume_state_{State::FOLLOW};
  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time prep_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_seen_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_ball_{0, 0, RCL_ROS_TIME};
  Twist last_cmd_;
  double prev_w_{0.0};
  double target_x_{0.0};
  bool target_x_valid_{false};
  double pass_x0_{0}, pass_y0_{0};
  int gates_passed_{0};
  int wp_idx_{0};
  int pending_photo_{0};
  int align_ok_{0};
  int save_fail_{0};
  double saved_yaw_{0};
  double ball_max_w_{0};
  bool photo_saved_{false};
  bool prep_anchor_{false}, start_done_{false}, dock_done_{false};
  bool photo_blue_done_{false}, photo_teal_done_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AutonomousNavigator>());
  rclcpp::shutdown();
  return 0;
}
