#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/contrib/json.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "humanoid_task_bt/soccer_bt.hpp"

namespace humanoid_task_bt
{

class TaskBtNode : public rclcpp::Node
{
public:
  TaskBtNode()
  : Node("task_bt_node")
  {
    const std::string share_dir =
        ament_index_cpp::get_package_share_directory("humanoid_task_bt");

    declare_parameter<std::string>("tree_xml", share_dir + "/config/soccer_bt.xml");
    declare_parameter<double>("tick_hz", 20.0);
    declare_parameter<std::string>("base_frame", "base_footprint");
    declare_parameter<double>("ball_status_timeout_s", 1.0);
    declare_parameter<double>("mode_state_timeout_s", 2.0);
    declare_parameter<double>("walk_status_timeout_s", 2.0);
    declare_parameter<bool>("require_mode_manager", false);
    declare_parameter<bool>("enable_groot2", false);
    declare_parameter<int>("groot2_port", 1667);

    // Topic parameters (shadow outputs by default to avoid second-writer conflicts)
    declare_parameter<std::string>("cmd_vel_topic", "/task_bt/cmd_vel");
    declare_parameter<std::string>("head_yaw_topic", "/task_bt/head_yaw_rad");
    declare_parameter<std::string>("head_pitch_topic", "/task_bt/head_pitch_rad");
    declare_parameter<std::string>("mode_request_topic", "/mode_manager/request");
    declare_parameter<std::string>("walk_kick_topic", "/walk/kick");
    declare_parameter<std::string>("status_topic", "/task_bt/state");
    // Read-only monitoring stream for the bt_web_monitor workbench.
    declare_parameter<std::string>("tree_snapshot_topic", "/task_bt/tree_snapshot");
    declare_parameter<bool>("publish_tree_snapshot", true);
    declare_parameter<bool>("publish_mode_requests", false);
    declare_parameter<bool>("publish_walk_kick", false);
    declare_parameter<bool>("allow_test_override", false);
    declare_parameter<std::string>("test_override_topic", "/task_bt/test_override");

    // Optional static goal parameters (or overridden by /ball_chase/goal)
    declare_parameter<bool>("has_goal", false);
    declare_parameter<std::string>("goal_frame", "world");
    declare_parameter<double>("goal_x_m", 0.35);
    declare_parameter<double>("goal_y_m", 1.8);

    // Behavior Tree thresholds
    SoccerBTConfig cfg;
    cfg.kick_enabled = declare_parameter<bool>("kick_enabled", cfg.kick_enabled);
    cfg.dribble_enabled = declare_parameter<bool>("dribble_enabled", cfg.dribble_enabled);
    cfg.kick_target_x = declare_parameter<double>("kick_target_x", cfg.kick_target_x);
    cfg.kick_window_x = declare_parameter<double>("kick_window_x", cfg.kick_window_x);
    cfg.kick_window_y = declare_parameter<double>("kick_window_y", cfg.kick_window_y);
    cfg.kick_filter_s = declare_parameter<double>("kick_filter_s", cfg.kick_filter_s);
    cfg.kick_keep_ball_speed =
        declare_parameter<double>("kick_keep_ball_speed", cfg.kick_keep_ball_speed);
    cfg.kick_keep_pos_std = declare_parameter<double>("kick_keep_pos_std", cfg.kick_keep_pos_std);
    cfg.kick_enter_m = declare_parameter<double>("kick_enter_m", cfg.kick_enter_m);
    cfg.kick_exit_m = declare_parameter<double>("kick_exit_m", cfg.kick_exit_m);
    cfg.kick_cooldown_s = declare_parameter<double>("kick_cooldown_s", cfg.kick_cooldown_s);
    cfg.kick_walk_in = declare_parameter<bool>("kick_walk_in", cfg.kick_walk_in);
    cfg.walk_in_distance_m = declare_parameter<double>("walk_in_distance_m", cfg.walk_in_distance_m);
    cfg.walk_in_bearing_rad =
        declare_parameter<double>("walk_in_bearing_rad", cfg.walk_in_bearing_rad);
    cfg.walk_in_pos_std = declare_parameter<double>("walk_in_pos_std", cfg.walk_in_pos_std);
    cfg.walk_in_max_unseen_s =
        declare_parameter<double>("walk_in_max_unseen_s", cfg.walk_in_max_unseen_s);
    cfg.walk_in_min_distance_m =
        declare_parameter<double>("walk_in_min_distance_m", cfg.walk_in_min_distance_m);
    cfg.walk_in_rolling_distance_m =
        declare_parameter<double>("walk_in_rolling_distance_m", cfg.walk_in_rolling_distance_m);
    cfg.walk_in_rolling_speed =
        declare_parameter<double>("walk_in_rolling_speed", cfg.walk_in_rolling_speed);
    cfg.walk_in_rolling_max_speed =
        declare_parameter<double>("walk_in_rolling_max_speed", cfg.walk_in_rolling_max_speed);
    cfg.shoot_range_m = declare_parameter<double>("shoot_range_m", cfg.shoot_range_m);
    cfg.dribble_enter_m = declare_parameter<double>("dribble_enter_m", cfg.dribble_enter_m);
    cfg.dribble_exit_m = declare_parameter<double>("dribble_exit_m", cfg.dribble_exit_m);
    cfg.pass_mode = declare_parameter<bool>("pass_mode", cfg.pass_mode);
    cfg.pass_min_person_m = declare_parameter<double>("pass_min_person_m", cfg.pass_min_person_m);
    pass_ball_speed_ = declare_parameter<double>("pass_ball_speed", pass_ball_speed_);
    pass_person_m_ = declare_parameter<double>("pass_person_m", 3.0);
    cfg.dribble_speed = declare_parameter<double>("dribble_speed", cfg.dribble_speed);
    cfg.chase_max_speed = declare_parameter<double>("chase_max_speed", cfg.chase_max_speed);
    cfg.search_sweep_s = declare_parameter<double>("search_sweep_s", cfg.search_sweep_s);
    cfg.search_turn_s = declare_parameter<double>("search_turn_s", cfg.search_turn_s);
    cfg.search_idle_s = declare_parameter<double>("search_idle_s", cfg.search_idle_s);

    base_frame_ = get_parameter("base_frame").as_string();
    ball_timeout_s_ = get_parameter("ball_status_timeout_s").as_double();
    mode_timeout_s_ = get_parameter("mode_state_timeout_s").as_double();
    walk_timeout_s_ = get_parameter("walk_status_timeout_s").as_double();
    require_mode_manager_ = get_parameter("require_mode_manager").as_bool();
    publish_mode_requests_ = get_parameter("publish_mode_requests").as_bool();
    publish_walk_kick_ = get_parameter("publish_walk_kick").as_bool();
    allow_test_override_ = get_parameter("allow_test_override").as_bool();

    cmd_vel_topic_ = get_parameter("cmd_vel_topic").as_string();
    head_yaw_topic_ = get_parameter("head_yaw_topic").as_string();
    mode_request_topic_ = get_parameter("mode_request_topic").as_string();
    walk_kick_topic_ = get_parameter("walk_kick_topic").as_string();
    status_topic_ = get_parameter("status_topic").as_string();
    snapshot_topic_ = get_parameter("tree_snapshot_topic").as_string();

    if (get_parameter("has_goal").as_bool()) {
      geometry_msgs::msg::PointStamped g;
      g.header.frame_id = get_parameter("goal_frame").as_string();
      g.point.x = get_parameter("goal_x_m").as_double();
      g.point.y = get_parameter("goal_y_m").as_double();
      goal_world_ = g;
    }

    const std::string xml_path = get_parameter("tree_xml").as_string();
    tree_xml_path_ = xml_path;
    const bool enable_groot2 = get_parameter("enable_groot2").as_bool();
    const unsigned groot2_port = static_cast<unsigned>(get_parameter("groot2_port").as_int());
    bt_ = std::make_unique<SoccerBehaviorTree>(xml_path, cfg, enable_groot2, groot2_port);
    nodes_model_xml_ = SoccerBehaviorTree::nodesModelXml();
    publish_tree_snapshot_ = get_parameter("publish_tree_snapshot").as_bool();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/safety/estop", latched_qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          estop_ = msg->data;
        });

    mode_sub_ = create_subscription<std_msgs::msg::String>(
        "/mode_manager/state", latched_qos,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          onModeState(msg->data);
        });

    walk_sub_ = create_subscription<std_msgs::msg::String>(
        "/walk/status", 5,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          onWalkStatus(msg->data);
        });

    ball_sub_ = create_subscription<std_msgs::msg::String>(
        "/ball_chase/status", 5,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          onBallStatus(msg->data);
        });


    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/ball_chase/goal", 2,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          geometry_msgs::msg::PointStamped g;
          g.header = msg->header;
          g.point = msg->pose.position;
          goal_world_ = g;
        });

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic_, 2);
    head_yaw_pub_ = create_publisher<std_msgs::msg::Float32>(head_yaw_topic_, 2);
    head_pitch_pub_ = create_publisher<std_msgs::msg::Float32>(
        get_parameter("head_pitch_topic").as_string(), 2);
    mode_req_pub_ = create_publisher<std_msgs::msg::String>(mode_request_topic_, 2);
    walk_kick_pub_ = create_publisher<std_msgs::msg::String>(walk_kick_topic_, 2);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 2);
    snapshot_pub_ = create_publisher<std_msgs::msg::String>(snapshot_topic_, 2);

    if (allow_test_override_) {
      test_override_sub_ = create_subscription<std_msgs::msg::String>(
          get_parameter("test_override_topic").as_string(), 5,
          [this](const std_msgs::msg::String::SharedPtr msg) {
            onTestOverride(msg->data);
          });
    }

    // Task-layer hot reload only: swaps the BT XML after validation inside
    // SoccerBehaviorTree::reloadFromFile (temporary tree + SafetyBodyGuard
    // invariants). It never touches /safety/estop or motor commands.
    reload_srv_ = create_service<std_srvs::srv::Trigger>(
        "/task_bt/reload_tree",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          onReloadTree(*res);
        });

    if (cfg.pass_mode) {
      if (publish_mode_requests_ || !publish_walk_kick_) {
        RCLCPP_WARN(get_logger(), "pass_mode aims only through %s (publish_walk_kick, no mode requests)",
                    walk_kick_topic_.c_str());
      }
      mark_srv_ = create_service<std_srvs::srv::Trigger>(
          "/task_bt/mark_pass_spot",
          [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                 std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            onMarkPassSpot(*res);
          });
    }

    const double tick_hz = std::max(1.0, get_parameter("tick_hz").as_double());
    // The steady clock, except in simulated time: the system clock may jump, and a ROS-time
    // timer stands still after it was set back.
    timer_ = rclcpp::create_timer(
        this, get_clock()->ros_time_is_active() ? get_clock() : steady_clock_,
        rclcpp::Duration::from_seconds(1.0 / tick_hz),
        [this]() { onTick(); });

    RCLCPP_INFO(get_logger(), "humanoid_task_bt started (xml=%s, %.1f Hz, publish_mode_requests=%s)",
                xml_path.c_str(), tick_hz, publish_mode_requests_ ? "true" : "false");
  }

private:
  const rclcpp::Clock::SharedPtr steady_clock_{std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)};

  // For ages and durations, never for message stamps.
  double nowSec()
  {
    return get_clock()->ros_time_is_active() ? get_clock()->now().seconds()
                                             : steady_clock_->now().seconds();
  }

  void onReloadTree(std_srvs::srv::Trigger::Response& res)
  {
    std::string err;
    bool ok = false;
    unsigned count = 0;
    {
      std::lock_guard<std::mutex> lock(bt_mutex_);
      ok = bt_->reloadFromFile(tree_xml_path_, &err);
      count = bt_->reloadCount();
    }
    res.success = ok;
    if (ok) {
      res.message = "reloaded " + tree_xml_path_ + " (reload_count=" + std::to_string(count) + ")";
      if (!err.empty()) {
        res.message += "; " + err;
      }
      RCLCPP_INFO(get_logger(), "%s", res.message.c_str());
    } else {
      res.message = err.empty() ? std::string("reload failed") : err;
      RCLCPP_WARN(get_logger(), "tree reload rejected, active tree kept: %s",
                  res.message.c_str());
    }
  }

  // Play from here, with the person pass_person_m straight ahead.
  void onMarkPassSpot(std_srvs::srv::Trigger::Response& res)
  {
    // The odometry stands still outside the walk, so a robot moved in PREP would play from a wrong place.
    const auto mode_age = ageOf(last_mode_rx_, nowSec());
    if (mode_age.is_null() || mode_age.get<double>() > mode_timeout_s_ ||
        (robot_mode_ != "stand" && robot_mode_ != "walk")) {
      res.success = false;
      res.message = "not marked: the robot is not walking by itself yet (mode " + robot_mode_ + "): X, A, then mark";
      RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
      return;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(ball_frame_, base_frame_, tf2::TimePointZero);
      const double age = (get_clock()->now() - rclcpp::Time(tf.header.stamp)).seconds();
      const auto& p = tf.transform.translation;
      const auto& q = tf.transform.rotation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      if (!std::isfinite(p.x + p.y + yaw) || std::abs(age) > 1.0) {
        throw tf2::ExtrapolationException("the robot's position is " + std::to_string(age) + " s old");
      }
      pass_frame_ = ball_frame_;
      pass_spot_ = Point2D{p.x, p.y};
      pass_person_ = Point2D{p.x + pass_person_m_ * std::cos(yaw), p.y + pass_person_m_ * std::sin(yaw)};
      res.success = true;
      res.message = "playing from here; the person is " + std::to_string(pass_person_m_) + " m straight ahead";
      RCLCPP_INFO(get_logger(), "%s", res.message.c_str());
    } catch (const tf2::TransformException& e) {
      res.success = false;
      res.message = std::string("not marked: ") + e.what();
      RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
    }
  }

  static nlohmann::json ageOf(const std::optional<double>& last_rx, double now)
  {
    if (!last_rx.has_value()) {
      return nullptr;
    }
    return now - *last_rx;
  }

  void onModeState(const std::string& raw)
  {
    auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
      return;
    }
    if (j.contains("mode") && j["mode"].is_string()) {
      robot_mode_ = j["mode"].get<std::string>();
    }
    if (j.contains("nav") && j["nav"].is_string()) {
      nav_mode_ = j["nav"].get<std::string>();
    }
    last_mode_rx_ = nowSec();
  }

  void onWalkStatus(const std::string& raw)
  {
    auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
      return;
    }
    if (j.contains("standing") && j["standing"].is_boolean()) {
      standing_ = j["standing"].get<bool>();
    }
    if (j.contains("kick") && j["kick"].is_string()) {
      walk_kick_ = j["kick"].get<std::string>();
    } else {
      walk_kick_.clear();
    }
    if (j.contains("kicks") && j["kicks"].is_number_integer()) {
      walk_kicks_ = j["kicks"].get<int>();
    }
    last_walk_rx_ = nowSec();
  }

  void onBallStatus(const std::string& raw)
  {
    auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
      return;
    }
    if (!j.contains("world_model") || !j["world_model"].is_object()) {
      return;
    }
    const auto& wm = j["world_model"];
    if (wm.contains("status") && wm["status"].is_string()) {
      ball_state_ = wm["status"].get<std::string>();
    }
    if (wm.contains("frame_id") && wm["frame_id"].is_string()) {
      ball_frame_ = wm["frame_id"].get<std::string>();
    }
    if (wm.contains("position") && wm["position"].is_array() && wm["position"].size() >= 2 &&
        wm["position"][0].is_number() && wm["position"][1].is_number()) {
      ball_world_xy_ = Point2D{wm["position"][0].get<double>(), wm["position"][1].get<double>()};
    } else {
      ball_world_xy_.reset();
    }
    if (wm.contains("velocity") && wm["velocity"].is_array() && wm["velocity"].size() >= 2 &&
        wm["velocity"][0].is_number() && wm["velocity"][1].is_number()) {
      ball_speed_ = std::hypot(wm["velocity"][0].get<double>(), wm["velocity"][1].get<double>());
    } else {
      ball_speed_ = 0.0;
    }
    // Position and velocity on the robot's axes; the velocity is the ball's over the ground.
    ball_closing_speed_ = 0.0;
    const auto pair = [&wm](const char* key) -> std::optional<Point2D> {
      if (!wm.contains(key) || !wm[key].is_array() || wm[key].size() < 2 ||
          !wm[key][0].is_number() || !wm[key][1].is_number()) {
        return std::nullopt;
      }
      return Point2D{wm[key][0].get<double>(), wm[key][1].get<double>()};
    };
    const auto pos = pair("position_robot");
    const auto vel = pair("velocity_robot");
    if (pos && vel) {
      const double dist = std::hypot(pos->x, pos->y);
      const double closing = -(pos->x * vel->x + pos->y * vel->y) / std::max(dist, 1e-6);
      ball_closing_speed_ = std::isfinite(closing) ? closing : 0.0;
    }
    if (wm.contains("position_std_m") && wm["position_std_m"].is_number()) {
      ball_pos_std_ = wm["position_std_m"].get<double>();
    } else {
      ball_pos_std_ = std::numeric_limits<double>::infinity();
    }
    last_ball_rx_ = nowSec();
    ball_seen_at_.reset();
    if (wm.contains("since_seen_s") && wm["since_seen_s"].is_number()) {
      ball_seen_at_ = *last_ball_rx_ - wm["since_seen_s"].get<double>();
    }
    // Where to look for it once it is lost. Not where the tracker carries it long after the last detection.
    if ((ball_state_ == "tracking" || ball_state_ == "coasting") && ball_world_xy_.has_value() &&
        ball_world_xy_->isFinite() && (!ball_seen_at_.has_value() || *last_ball_rx_ - *ball_seen_at_ < 1.0)) {
      last_ball_xy_ = ball_world_xy_;
      last_ball_frame_ = ball_frame_;
    }
  }


  void onTestOverride(const std::string& raw)
  {
    auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
      return;
    }
    TestOverrideState next;
    next.active = j.value("active", false);
    if (!next.active) {
      test_override_ = TestOverrideState{};
      return;
    }
    next.estop = j.value("estop", false);
    next.robot_mode = j.value("robot_mode", std::string("stand"));
    next.nav_mode = j.value("nav_mode", std::string("navigate"));
    next.ball_state = j.value("ball_state", std::string("lost"));
    if (j.contains("ball_x") && j.contains("ball_y") &&
        j["ball_x"].is_number() && j["ball_y"].is_number()) {
      next.ball_base_xy = Point2D{j["ball_x"].get<double>(), j["ball_y"].get<double>()};
    }
    next.ball_speed = j.value("ball_speed", 0.0);
    next.ball_pos_std = j.contains("ball_pos_std") && j["ball_pos_std"].is_number()
        ? j["ball_pos_std"].get<double>()
        : 0.03;
    next.standing = j.value("standing", true);
    next.walk_kick = j.contains("walk_kick") && j["walk_kick"].is_string()
        ? j["walk_kick"].get<std::string>()
        : std::string("");
    next.walk_kicks = j.value("walk_kicks", 0);
    if (j.contains("goal_x") && j.contains("goal_y") &&
        j["goal_x"].is_number() && j["goal_y"].is_number()) {
      next.goal_base_xy = Point2D{j["goal_x"].get<double>(), j["goal_y"].get<double>()};
    }
    test_override_ = next;
  }

  std::optional<Point2D> transformToBase(const std::string& src_frame, const Point2D& pt)
  {
    if (src_frame.empty() || !pt.isFinite()) {
      return std::nullopt;
    }
    if (src_frame == base_frame_) {
      return pt;
    }
    geometry_msgs::msg::PointStamped in_pt;
    in_pt.header.frame_id = src_frame;
    in_pt.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    in_pt.point.x = pt.x;
    in_pt.point.y = pt.y;
    in_pt.point.z = 0.0;
    try {
      const auto out_pt = tf_buffer_->transform(in_pt, base_frame_, tf2::durationFromSec(0.02));
      return Point2D{out_pt.point.x, out_pt.point.y};
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  void onTick()
  {
    const auto t0 = std::chrono::steady_clock::now();
    const double now = nowSec();

    Observation obs;
    obs.now = now;
    obs.estop = estop_.value_or(false);

    if (last_mode_rx_.has_value() && (now - *last_mode_rx_) <= mode_timeout_s_) {
      obs.robot_mode = robot_mode_;
      obs.nav_mode = nav_mode_;
    } else {
      obs.robot_mode = require_mode_manager_ ? "boot" : "gantry";
      obs.nav_mode = "navigate";
    }

    if (last_walk_rx_.has_value() && (now - *last_walk_rx_) <= walk_timeout_s_) {
      obs.standing = standing_;
      obs.walk_kick = walk_kick_;
      obs.walk_kicks = walk_kicks_;
    }

    if (last_ball_rx_.has_value() && (now - *last_ball_rx_) <= ball_timeout_s_ &&
        ball_world_xy_.has_value()) {
      obs.ball_base_xy = transformToBase(ball_frame_, *ball_world_xy_);
      obs.ball_state = obs.ball_base_xy.has_value() ? ball_state_ : "lost";
      obs.ball_speed = ball_speed_;
      obs.ball_closing_speed = ball_closing_speed_;
      obs.ball_seen_at = ball_seen_at_;
      obs.ball_pos_std = ball_pos_std_;
    } else {
      obs.ball_state = "lost";
    }

    if (last_ball_xy_.has_value()) {
      obs.last_ball_base_xy = transformToBase(last_ball_frame_, *last_ball_xy_);
    }

    if (goal_world_.has_value()) {
      obs.goal_base_xy = transformToBase(
          goal_world_->header.frame_id,
          Point2D{goal_world_->point.x, goal_world_->point.y});
    }

    if (pass_spot_.has_value()) {
      obs.spot_base_xy = transformToBase(pass_frame_, *pass_spot_);
      obs.person_base_xy = transformToBase(pass_frame_, *pass_person_);
    }

    if (allow_test_override_ && test_override_.active) {
      // Real latched estop remains fail-closed: override can trigger test estop
      // but never clear a real estop from humanoid_safety.
      obs.estop = obs.estop || test_override_.estop;
      obs.robot_mode = test_override_.robot_mode;
      obs.nav_mode = test_override_.nav_mode;
      obs.ball_state = test_override_.ball_state;
      obs.ball_base_xy = test_override_.ball_base_xy;
      obs.ball_speed = test_override_.ball_speed;
      obs.ball_seen_at.reset();
      obs.last_ball_base_xy.reset();
      obs.ball_pos_std = test_override_.ball_pos_std;
      obs.standing = test_override_.standing;
      obs.walk_kick = test_override_.walk_kick;
      obs.walk_kicks = test_override_.walk_kicks;
      if (test_override_.goal_base_xy.has_value()) {
        obs.goal_base_xy = test_override_.goal_base_xy;
      }
    }

    std::unique_lock<std::mutex> bt_lock(bt_mutex_);
    const Intent intent = bt_->tick(obs);
    const std::string kick_block = bt_->kickBlock();
    const auto t1 = std::chrono::steady_clock::now();
    const double tick_us =
        std::chrono::duration<double, std::micro>(t1 - t0).count();
    std::string snapshot_raw;
    if (publish_tree_snapshot_) {
      snapshot_raw = bt_->exportTreeSnapshotJson(tick_us);
    }
    bt_lock.unlock();

    if (intent.active_node == "HaltAndClearMemory") {
      last_ball_xy_.reset();  // the odometry may jump until the robot walks again
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = get_clock()->now();
    cmd.header.frame_id = base_frame_;
    cmd.twist.linear.x = intent.vx;
    cmd.twist.angular.z = intent.wz;
    cmd_vel_pub_->publish(cmd);

    if (intent.head_yaw_offset_rad.has_value() && ball_state_ != "tentative") {
      std_msgs::msg::Float32 yaw_msg;
      yaw_msg.data = static_cast<float>(*intent.head_yaw_offset_rad);
      head_yaw_pub_->publish(yaw_msg);
      std_msgs::msg::Float32 pitch_msg;
      pitch_msg.data = static_cast<float>(intent.head_pitch_rad.value_or(0.0));
      head_pitch_pub_->publish(pitch_msg);
    }

    if (publish_mode_requests_ && !intent.kick_foot.empty()) {
      std_msgs::msg::String req;
      req.data = (intent.kick_foot == "left_foot") ? "kick_left" : "kick_right";
      mode_req_pub_->publish(req);
    } else if (publish_walk_kick_ && !intent.kick_foot.empty()) {
      std_msgs::msg::String kick_msg;
      kick_msg.data = intent.kick_foot;
      if (intent.kick_direction_rad.has_value()) {
        kick_msg.data = "pass:" + std::to_string(*intent.kick_direction_rad) + ":" +
                        std::to_string(pass_ball_speed_);
      }
      walk_kick_pub_->publish(kick_msg);
    }

    nlohmann::json st = {
      {"high_level_state", intent.high_level_state},
      {"active_node", intent.active_node},
      {"vx", intent.vx},
      {"wz", intent.wz},
      {"head_track_ball", intent.head_track_ball},
      {"kick_foot", intent.kick_foot},
      {"robot_mode", obs.robot_mode},
      {"nav_mode", obs.nav_mode},
      {"ball_state", obs.ball_state},
      {"tick_us", tick_us},
      {"kick_block", kick_block}
    };
    if (pass_spot_.has_value() && obs.spot_base_xy.has_value() && obs.person_base_xy.has_value()) {
      st["pass"] = {{"spot_m", std::hypot(obs.spot_base_xy->x, obs.spot_base_xy->y)},
                    {"person_m", std::hypot(obs.person_base_xy->x, obs.person_base_xy->y)},
                    {"spot_x", obs.spot_base_xy->x},
                    {"spot_y", obs.spot_base_xy->y}};
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "pass: spot %.2f m ahead, %.2f m left; person at %.0f deg; %s, vx %.2f wz %.2f, ball %s, mode %s %s",
        obs.spot_base_xy->x, obs.spot_base_xy->y,
        std::atan2(obs.person_base_xy->y, obs.person_base_xy->x) * 180.0 / M_PI,
        intent.active_node.c_str(), intent.vx, intent.wz, obs.ball_state.c_str(),
        obs.robot_mode.c_str(), kick_block.c_str());
    }
    const nlohmann::json ages = {
      {"mode_age_s", ageOf(last_mode_rx_, now)},
      {"walk_age_s", ageOf(last_walk_rx_, now)},
      {"ball_age_s", ageOf(last_ball_rx_, now)},
      {"mode_timeout_s", mode_timeout_s_},
      {"walk_timeout_s", walk_timeout_s_},
      {"ball_timeout_s", ball_timeout_s_},
      {"estop_received", estop_.has_value()},
    };
    st["ages"] = ages;
    std_msgs::msg::String st_msg;
    st_msg.data = st.dump();
    status_pub_->publish(st_msg);

    if (publish_tree_snapshot_) {
      auto snap = nlohmann::json::parse(snapshot_raw, nullptr, false);
      if (!snap.is_discarded()) {
        snap["stamp"] = get_clock()->now().seconds();
        snap["ages"] = ages;
        snap["tree_xml_path"] = tree_xml_path_;
        snap["nodes_model_xml"] = nodes_model_xml_;
        snap["topics"] = {
          {"pub", {
            {"cmd_vel", cmd_vel_topic_},
            {"head_yaw", head_yaw_topic_},
            {"mode_request", mode_request_topic_},
            {"publish_mode_requests", publish_mode_requests_},
            {"walk_kick", walk_kick_topic_},
            {"publish_walk_kick", publish_walk_kick_},
            {"state", status_topic_},
            {"tree_snapshot", snapshot_topic_},
          }},
          {"sub", {
            {"estop", "/safety/estop"},
            {"mode_state", "/mode_manager/state"},
            {"walk_status", "/walk/status"},
            {"ball_status", "/ball_chase/status"},
            {"goal", "/ball_chase/goal"},
          }},
          {"allow_test_override", allow_test_override_},
          {"test_override_active", allow_test_override_ && test_override_.active},
        };
        std_msgs::msg::String snap_msg;
        snap_msg.data = snap.dump();
        snapshot_pub_->publish(snap_msg);
      }
    }
  }

  struct TestOverrideState
  {
    bool active{false};
    bool estop{false};
    std::string robot_mode{"stand"};
    std::string nav_mode{"navigate"};
    std::string ball_state{"lost"};
    std::optional<Point2D> ball_base_xy;
    double ball_speed{0.0};
    double ball_pos_std{0.03};
    bool standing{true};
    std::string walk_kick;
    int walk_kicks{0};
    std::optional<Point2D> goal_base_xy;
  };

  std::string base_frame_{"base_footprint"};
  double ball_timeout_s_{1.0};
  double mode_timeout_s_{2.0};
  double walk_timeout_s_{2.0};
  bool require_mode_manager_{false};
  bool publish_mode_requests_{false};
  bool publish_walk_kick_{false};
  bool publish_tree_snapshot_{true};
  bool allow_test_override_{false};
  std::string tree_xml_path_;
  std::string nodes_model_xml_;
  std::string cmd_vel_topic_;
  std::string head_yaw_topic_;
  std::string mode_request_topic_;
  std::string walk_kick_topic_;
  std::string status_topic_;
  std::string snapshot_topic_;
  TestOverrideState test_override_;


  double pass_ball_speed_{1.5};
  double pass_person_m_{3.0};
  std::string pass_frame_;
  std::optional<Point2D> pass_spot_;
  std::optional<Point2D> pass_person_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mark_srv_;

  std::optional<bool> estop_;
  std::string robot_mode_{"stand"};
  std::string nav_mode_{"navigate"};
  std::optional<double> last_mode_rx_;

  bool standing_{false};
  std::string walk_kick_;
  int walk_kicks_{0};
  std::optional<double> last_walk_rx_;

  std::string ball_state_{"lost"};
  std::string ball_frame_{"odom"};
  std::optional<Point2D> ball_world_xy_;
  std::optional<Point2D> last_ball_xy_;  // in last_ball_frame_
  std::string last_ball_frame_;
  double ball_speed_{0.0};
  double ball_closing_speed_{0.0};
  double ball_pos_std_{std::numeric_limits<double>::infinity()};
  std::optional<double> last_ball_rx_;
  std::optional<double> ball_seen_at_;  // when the ball was last detected, on nowSec()'s clock

  std::optional<geometry_msgs::msg::PointStamped> goal_world_;

  std::mutex bt_mutex_;  // guards bt_ against reload vs tick (multi-threaded executors)
  std::unique_ptr<SoccerBehaviorTree> bt_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr walk_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ball_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr test_override_sub_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr head_yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr head_pitch_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_req_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr walk_kick_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr snapshot_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace humanoid_task_bt

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<humanoid_task_bt::TaskBtNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
