#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <chrono>
#include <cmath>
#include <array>
#include <deque>

// ---------------------------------------------------------------------------
// Minimal UTM conversion (same algorithm as sbg_utm.cpp)
// ---------------------------------------------------------------------------
static int utmZoneNumber(double lat, double lon)
{
  double lon_temp = (lon + 180) - int((lon + 180) / 360) * 360 - 180;
  int zone = int((lon_temp + 180) / 6) + 1;
  if (lat >= 56.0 && lat < 64.0 && lon_temp >= 3.0 && lon_temp < 12.0) zone = 32;
  if (lat >= 72.0 && lat < 84.0) {
    if      (lon_temp < 9.0)  zone = 31;
    else if (lon_temp < 21.0) zone = 33;
    else if (lon_temp < 33.0) zone = 35;
    else if (lon_temp < 42.0) zone = 37;
  }
  return zone;
}

static std::array<double,2> latLonToUtm(double lat, double lon)
{
  constexpr double DEG2RAD   = M_PI / 180.0;
  constexpr double WGS84_A   = 6378137.0;
  constexpr double WGS84_E   = 0.0818191908;
  constexpr double UTM_K0    = 0.9996;
  constexpr double UTM_E2    = WGS84_E * WGS84_E;

  int    zone       = utmZoneNumber(lat, lon);
  double lon_origin = (zone - 1) * 6 - 180 + 3;

  double lon_temp   = (lon + 180) - int((lon + 180) / 360) * 360 - 180;
  double lat_rad    = lat * DEG2RAD;
  double lon_rad    = lon_temp * DEG2RAD;
  double lon_or_rad = lon_origin * DEG2RAD;

  double ecc2 = UTM_E2 / (1 - UTM_E2);
  double N    = WGS84_A / sqrt(1 - UTM_E2 * sin(lat_rad) * sin(lat_rad));
  double T    = tan(lat_rad) * tan(lat_rad);
  double C    = ecc2 * cos(lat_rad) * cos(lat_rad);
  double A    = cos(lat_rad) * (lon_rad - lon_or_rad);
  double M    = WGS84_A * (
      (1 - UTM_E2/4 - 3*UTM_E2*UTM_E2/64   - 5*UTM_E2*UTM_E2*UTM_E2/256)  * lat_rad
    - (3*UTM_E2/8   + 3*UTM_E2*UTM_E2/32   + 45*UTM_E2*UTM_E2*UTM_E2/1024)* sin(2*lat_rad)
    +                (15*UTM_E2*UTM_E2/256  + 45*UTM_E2*UTM_E2*UTM_E2/1024)* sin(4*lat_rad)
    -                (35*UTM_E2*UTM_E2*UTM_E2/3072)                         * sin(6*lat_rad));

  double easting  = UTM_K0 * N * (A + (1-T+C)*pow(A,3)/6
                    + (5-18*T+T*T+72*C-58*ecc2)*pow(A,5)/120) + 500000.0;
  double northing = UTM_K0 * (M + N*tan(lat_rad)*(A*A/2
                    + (5-T+9*C+4*C*C)*pow(A,4)/24
                    + (61-58*T+T*T+600*C-330*ecc2)*pow(A,6)/720));
  if (lat < 0) northing += 10000000.0;

  return {easting, northing};
}

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------
class GpsMapOdomTfNode : public rclcpp::Node
{
public:
  GpsMapOdomTfNode() : Node("gps_map_odom_tf_node")
  {
    // Parameters
    this->declare_parameter<double>("datum_lat",  66.480397);
    this->declare_parameter<double>("datum_lon",  25.720337);
    this->declare_parameter<double>("datum_alt",  0.0);
    this->declare_parameter<std::string>("map_frame",       "map");
    this->declare_parameter<std::string>("odom_frame",      "odom");
    this->declare_parameter<std::string>("base_link_frame", "base_footprint");
    this->declare_parameter<std::string>("fix_topic",       "/imu/nav_sat_fix");
    this->declare_parameter<std::string>("ekf_odom_topic",  "/odometry/filtered");

    double datum_lat = this->get_parameter("datum_lat").as_double();
    double datum_lon = this->get_parameter("datum_lon").as_double();
    datum_alt_        = this->get_parameter("datum_alt").as_double();
    map_frame_        = this->get_parameter("map_frame").as_string();
    odom_frame_       = this->get_parameter("odom_frame").as_string();
    base_link_frame_  = this->get_parameter("base_link_frame").as_string();

    // Compute datum UTM origin once
    auto utm = latLonToUtm(datum_lat, datum_lon);
    datum_easting_  = utm[0];
    datum_northing_ = utm[1];

    RCLCPP_INFO(this->get_logger(),
      "Datum UTM origin: easting=%.3f northing=%.3f",
      datum_easting_, datum_northing_);

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    tf_buffer_      = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_    = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    std::string fix_topic = this->get_parameter("fix_topic").as_string();
    sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      fix_topic, 10,
      std::bind(&GpsMapOdomTfNode::fixCallback, this, std::placeholders::_1));

    // Only used to tell whether the EKF is publishing, and to hold its last pose when it isn't
    ekf_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      this->get_parameter("ekf_odom_topic").as_string(), 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_ekf_odom_      = msg;
        last_ekf_odom_wall_ = steady_clock_.now();
      });

    // Fixes that arrive before the EKF has odom -> base at their stamp wait here
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&GpsMapOdomTfNode::onTimer, this));

    RCLCPP_INFO(this->get_logger(),
      "gps_map_odom_tf_node started. Listening on %s", fix_topic.c_str());
  }

private:
  // A fix waits until TF has odom -> base_footprint at the fix's stamp. It's dropped if
  // that still isn't there when the newest fix is kMaxWaitS newer.
  static constexpr double kMaxWaitS = 5.0;
  static constexpr size_t kMaxPending = 100;
  // The EKF counts as silent after this long without output on ekf_odom_topic
  static constexpr double kEkfSilentS = 1.0;
  // map -> odom is repeated if no fix has updated it for this long
  static constexpr double kHoldMapOdomS = 0.5;

  static double stampSeconds(const sensor_msgs::msg::NavSatFix & msg)
  {
    return rclcpp::Time(msg.header.stamp).seconds();
  }

  void fixCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    // Require a valid fix
    if (msg->status.status < 0) {
      return;
    }
    pending_.push_back(msg);
    if (pending_.size() > kMaxPending) {
      pending_.pop_front();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "more than %zu GNSS fixes waiting for odom -> %s, dropping the oldest",
        kMaxPending, base_link_frame_.c_str());
    }
    processPending();
  }

  void processPending()
  {
    while (!pending_.empty()) {
      const auto msg = pending_.front();

      // Where the EKF placed base_footprint in odom AT THE FIX'S TIME.
      // map -> odom = GPS_position - odom_position
      // so that robot_in_map = (map->odom) + (odom->base) = gps.
      // Using the latest odom pose instead (as before) puts the correction off by
      // speed x delay whenever the fix arrives late, and makes map -> odom jump.
      const double waited = stampSeconds(*pending_.back()) - stampSeconds(*msg);

      // Newest odom -> base first: it tells whether waiting can still help
      geometry_msgs::msg::TransformStamped latest;
      try {
        latest = tf_buffer_->lookupTransform(odom_frame_, base_link_frame_, tf2::TimePointZero);
      } catch (const tf2::TransformException & ex) {
        if (waited <= kMaxWaitS) {
          return;   // no odom -> base yet: wait for the EKF (or the hold below)
        }
        // odom -> base not available at all (no EKF); publish GPS directly as bootstrap
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "odom→base_footprint not yet available, bootstrapping: %s", ex.what());
        pending_.pop_front();
        publishMapOdom(*msg, 0.0, 0.0);
        continue;
      }
      if (rclcpp::Time(latest.header.stamp) < rclcpp::Time(msg->header.stamp) &&
        waited <= kMaxWaitS)
      {
        return;   // the EKF hasn't reached this fix's time yet: try again on the next fix or tick
      }

      double odom_x = latest.transform.translation.x;
      double odom_y = latest.transform.translation.y;
      try {
        auto odom_tf = tf_buffer_->lookupTransform(
          odom_frame_, base_link_frame_, tf2_ros::fromMsg(msg->header.stamp));
        odom_x = odom_tf.transform.translation.x;
        odom_y = odom_tf.transform.translation.y;
      } catch (const tf2::TransformException & ex) {
        // Still no odom -> base at this fix's time (older than all TF data, or the EKF stopped
        // short of it): use its latest pose rather than dropping a valid fix
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "no odom -> %s at a GNSS fix's time (waited %.1f s), used its latest pose: %s",
          base_link_frame_.c_str(), waited, ex.what());
      }
      pending_.pop_front();
      publishMapOdom(*msg, odom_x, odom_y);
    }
  }

  void onTimer()
  {
    holdOdomWhileEkfSilent();
    processPending();
    holdMapOdomWhileNoFixes();
  }

  // The EKF's only input is /imu/odometry, which the SBG driver publishes only while the SBG's
  // own filter is in full navigation mode. When the EKF goes silent (or never started), hold its
  // last pose so odom -> base stays connected and GNSS fixes keep producing map -> odom.
  // Publishing stops as soon as the EKF publishes again.
  void holdOdomWhileEkfSilent()
  {
    const auto since = last_ekf_odom_ ? last_ekf_odom_wall_ : start_wall_;
    if ((steady_clock_.now() - since).seconds() < kEkfSilentS) {
      return;
    }
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp    = this->now();
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id  = base_link_frame_;
    if (last_ekf_odom_) {
      tf.transform.translation.x = last_ekf_odom_->pose.pose.position.x;
      tf.transform.translation.y = last_ekf_odom_->pose.pose.position.y;
      tf.transform.translation.z = last_ekf_odom_->pose.pose.position.z;
      tf.transform.rotation      = last_ekf_odom_->pose.pose.orientation;
    } else {
      tf.transform.rotation.w = 1.0;
    }
    tf_broadcaster_->sendTransform(tf);
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
      "no EKF output on %s: holding odom -> %s at %s (the SBG publishes /imu/odometry only "
      "while its own filter is in full navigation mode)",
      ekf_sub_->get_topic_name(), base_link_frame_.c_str(),
      last_ekf_odom_ ? "the EKF's last pose" : "the origin");
  }

  // Keep map -> odom current through GNSS gaps by repeating the last correction
  void holdMapOdomWhileNoFixes()
  {
    if (!have_map_odom_ ||
        (steady_clock_.now() - last_fix_map_odom_wall_).seconds() < kHoldMapOdomS) {
      return;
    }
    sendMapOdom(this->now(), map_odom_x_, map_odom_y_);
  }

  void publishMapOdom(const sensor_msgs::msg::NavSatFix & msg, double odom_x, double odom_y)
  {
    auto utm = latLonToUtm(msg.latitude, msg.longitude);

    // GPS position of base_link in map frame (ENU, relative to datum)
    double gps_x = utm[0] - datum_easting_;
    double gps_y = utm[1] - datum_northing_;

    map_odom_x_             = gps_x - odom_x;
    map_odom_y_             = gps_y - odom_y;
    have_map_odom_          = true;
    last_fix_map_odom_wall_ = steady_clock_.now();
    sendMapOdom(msg.header.stamp, map_odom_x_, map_odom_y_);
  }

  void sendMapOdom(const rclcpp::Time & stamp, double x, double y)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp    = stamp;
    tf.header.frame_id = map_frame_;
    tf.child_frame_id  = odom_frame_;

    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.translation.z = 0.0;

    // No rotation — map and odom share the same orientation (ENU)
    tf.transform.rotation.x = 0.0;
    tf.transform.rotation.y = 0.0;
    tf.transform.rotation.z = 0.0;
    tf.transform.rotation.w = 1.0;

    tf_broadcaster_->sendTransform(tf);
  }

  std::deque<sensor_msgs::msg::NavSatFix::SharedPtr> pending_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Time start_wall_ = steady_clock_.now();

  nav_msgs::msg::Odometry::SharedPtr last_ekf_odom_;
  rclcpp::Time last_ekf_odom_wall_{0, 0, RCL_STEADY_TIME};

  bool have_map_odom_ = false;
  double map_odom_x_ = 0.0;
  double map_odom_y_ = 0.0;
  rclcpp::Time last_fix_map_odom_wall_{0, 0, RCL_STEADY_TIME};

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer>               tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener>    tf_listener_;

  double datum_easting_;
  double datum_northing_;
  double datum_alt_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_link_frame_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsMapOdomTfNode>());
  rclcpp::shutdown();
  return 0;
}
