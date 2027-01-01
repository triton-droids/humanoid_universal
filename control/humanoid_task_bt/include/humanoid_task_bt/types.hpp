#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>

namespace humanoid_task_bt
{

struct Point2D
{
  double x{0.0};
  double y{0.0};

  bool isFinite() const
  {
    return std::isfinite(x) && std::isfinite(y);
  }
};

struct SoccerBTConfig
{
  // Foot geometry matching kick.py / URDF convention:
  // 'left_foot' sits on robot's right (y < 0), 'right_foot' on robot's left (y > 0).
  double left_foot_y{-0.15};
  double right_foot_y{0.16};
  double foot_switch_y{0.08};
  // Ball centre ahead of base_footprint at the strike. The current leg model's toe is
  // 0.108 m ahead and the ball radius 0.10 m, so the ball cannot come closer than about
  // 0.21 m in front of a foot: 0.19 (kick.py's default) was unreachable and the approach
  // pushed the ball away. 0.23 is the value the working shoot path (shoot.py) uses.
  double kick_target_x{0.23};
  double kick_window_x{0.04};
  double kick_window_y{0.035};
  double settle_exit_scale{1.6};

  // Kick state thresholds
  bool kick_enabled{true};
  double kick_enter_m{0.55};
  double kick_exit_m{0.70};
  double shoot_range_m{2.0};
  double kick_max_ball_speed{0.15};
  double kick_max_pos_std{0.12};
  // Once the kick zone is engaged, keep it on these wider limits (kick.py keep_ball_speed /
  // keep_pos_std): close to the feet the estimate gets noisier and a touch moves the ball,
  // and dropping out then hands the ball to the dribble branch, which pushes it away.
  double kick_keep_ball_speed{0.30};
  double kick_keep_pos_std{0.25};
  // Time constant of the low-pass on the ball position used for line-up and the kick window.
  // Stepping in place sways the base +-5 cm sideways each step, so the raw estimate in
  // base_footprint swings across the +-3.5 cm window and the robot never settles. 0 = raw.
  double kick_filter_s{0.6};
  double kick_bearing_enter_rad{0.12};
  double kick_bearing_exit_rad{0.24};
  double goal_align_tol_rad{0.18};
  double kick_settle_s{0.3};
  double kick_approach_speed{0.08};
  double kick_approach_min_speed{0.035};
  double kick_approach_max_wz{0.15};
  double kick_max_wz{0.25};
  double kick_timeout_s{3.0};
  double kick_cooldown_s{1.0};
  // A kick that walks its last steps to the ball by itself (Booster K1: k1_bhuman_soccer_bt in
  // booster_deploy) needs the ball near and ahead, not lined up in front of a foot, and starts
  // while walking. The limits stay inside that policy's own; on the K1 a ball lying still has a
  // std of 0.35-0.75 m, because detections are old when they arrive.
  bool kick_walk_in{false};
  double walk_in_distance_m{0.65};
  double walk_in_bearing_rad{0.30};
  double walk_in_pos_std{0.9};
  // Not for a ball out of sight for longer than this, nor for one reported under the robot: the kick
  // ends by itself once the ball is unseen for 1 s (K1, 2026-12-31, kick 8: asked for 1.2 s after the
  // last detection, 0.06 m ahead, over after 0.02 s). Below the kick policy's own 0.85 s, which refuses
  // a request without saying so: that costs kick_timeout_s.
  double walk_in_max_unseen_s{0.7};
  double walk_in_min_distance_m{0.2};
  // A ball rolling to the robot at walk_in_rolling_speed (m/s) or faster is asked for from
  // walk_in_rolling_distance_m, because the kick takes 1.0-1.4 s to reach it. 0 = off. The kick
  // policy must accept that distance too (booster_deploy: rolling_trigger_distance).
  double walk_in_rolling_distance_m{0.0};
  // Above the policy's own 0.3 m/s, so that the next status does not make it drop the request.
  // Walking to a still ball, the tracker reported up to 0.26 m/s (K1, 2026-12-31).
  double walk_in_rolling_speed{0.35};
  // One wrong detection looks like a fast ball (K1, 2026-12-31: 2.4 m/s reported, 1.1 measured on video,
  // and the kick was asked for). So two detections in a row must have it coming: this one at
  // walk_in_rolling_speed, the one before at half of it; faster than this is no pass but an error.
  double walk_in_rolling_max_speed{3.0};

  // Passing with a person (off by default). The spot and the person are marked once, standing where
  // the robot should play from; unmarked, or carried away from the spot, it neither walks nor kicks.
  // The person is not detected: this is a remembered place, no replacement for the emergency stop.
  bool pass_mode{false};
  double pass_min_person_m{1.0};        // nearer than this: no step forward and no kick
  double pass_max_spot_m{1.5};          // farther from the spot than this: stand still
  double pass_spot_enter_m{0.12};       // back at the spot
  double pass_spot_exit_m{0.25};        // drifted off it: walk back
  double pass_reach_m{0.9};             // fetch a ball that stopped this near the spot
  double pass_kick_spot_m{0.7};         // farther off the spot: back first, no kick (each walks ~0.5 m)
  double pass_back_speed{0.2};
  double pass_face_rad{0.5};            // face the ball, but at most this far off the person
  double pass_kick_rad{0.8};            // no kick farther off straight ahead than this

  // Dribble state thresholds
  bool dribble_enabled{true};
  double dribble_enter_m{0.85};
  double dribble_exit_m{1.05};
  double dribble_max_ball_speed{0.50};
  double dribble_max_pos_std{0.20};
  double dribble_recenter_rad{0.35};
  double dribble_speed{0.12};
  double dribble_max_wz{0.25};

  // Chase state thresholds
  double chase_max_speed{0.22};
  double chase_heading_gate_rad{0.40};
  double chase_max_wz{0.35};
  double coast_speed_scale{0.5};
  double coast_turn_only_std{0.5};

  // Search state thresholds
  // First where the ball was last seen, then down in front of the feet, then left and right, then turn.
  // The looks are as long as the head (K1: 0.6 rad/s sideways, 0.3 rad/s down) and a detection (0.4 s) need.
  double search_look_s{1.5};
  double search_down_s{2.5};
  double search_down_rad{0.7};          // + is down
  double search_head_max_rad{0.9};      // how far the head turns to the remembered place
  double search_camera_height_m{0.8};   // above the ball's centre
  double search_head_speed{0.5};        // rad/s of the sweep; faster, the head lags and sweeps less
  double search_sweep_s{4.0};           // at that speed: to one side, then to the other
  double search_turn_s{5.0};
  double search_wz{0.18};
  double search_head_amp_rad{0.65};
  // Stand still this long after the in-place turn, then sweep and turn again,
  // so a ball outside the field of view is eventually found (was: wait forever).
  double search_idle_s{1.0};
  // Pass mode: search once after losing the ball, on the spot, then face the person again.
  double pass_search_turn_s{5.0};
  double pass_search_turn_rad{1.05};    // at most this far off the person

  // Localization hold scan
  double hold_head_amp_rad{0.45};
};

struct Observation
{
  double now{0.0};
  bool estop{false};
  std::string robot_mode{"stand"};      // Mode values from humanoid_mode_manager
  std::string nav_mode{"navigate"};     // NavMode: navigate | local_only | hold | unknown
  std::string ball_state{"lost"};       // none | tentative | tracking | coasting | lost
  std::optional<Point2D> ball_base_xy;
  double ball_speed{0.0};
  double ball_closing_speed{0.0};       // m/s toward the robot, the robot's own motion left out
  std::optional<double> ball_seen_at;   // when the last detection was taken, on now's clock; unset: unknown
  double ball_pos_std{std::numeric_limits<double>::infinity()};
  std::optional<Point2D> last_ball_base_xy;  // where it was last seen on the field, from here; kept when lost
  std::optional<Point2D> goal_base_xy;
  std::optional<Point2D> spot_base_xy;    // pass mode: where to play from
  std::optional<Point2D> person_base_xy;  // pass mode: whom to pass to
  bool standing{false};
  std::string walk_kick;                // "" | "requested" | "armed" | "kicking"
  int walk_kicks{0};
};

struct Intent
{
  double vx{0.0};
  double wz{0.0};
  bool head_track_ball{false};
  std::optional<double> head_yaw_offset_rad;
  std::optional<double> head_pitch_rad;  // + is down; unset with a yaw: level
  std::string kick_foot;                // "" | "left_foot" | "right_foot"
  std::optional<double> kick_direction_rad;  // from straight ahead; unset: as the kick chooses
  std::string high_level_state{"safety"};  // safety | kick | pass | dribble | chase | search
  std::string active_node;
};

struct RuntimeContext
{
  SoccerBTConfig cfg;
  Observation obs;
  Intent intent;

  // Scoped cross-tick / cross-branch memory
  std::string chosen_foot;
  std::optional<double> kick_sent_at;
  int kicks_at_request{0};
  std::optional<double> cooldown_until;
  std::optional<double> standing_since;
  double last_ball_bearing_rad{0.0};
  std::unordered_map<std::string, bool> hysteresis;
  std::string reject_reason;
  std::optional<double> pass_direction;  // of the kick asked for on this tick
  std::optional<double> head_pitch;      // of the search on this tick
  // The search since the ball was lost: cleared by a tracked ball (updateSearch()).
  double search_dir{0.0};                // the side it turns to, +1 left; kept, or it would turn back and forth
  bool search_looked{false};             // the remembered place and the feet are done
  std::optional<double> pass_search_at;  // pass mode: when it began
  bool pass_search_done{false};
  // Why the kick branch did not send a kick on this tick (first failing check in
  // tree order); cleared at the start of every tick. Diagnostics only.
  std::string kick_block;
  // Low-passed ball position for the kick branch (kick_filter_s); reset on leaving it.
  std::optional<Point2D> kick_ball;
  double kick_ball_t{0.0};
  // The ball is rolling to the robot, on the word of two detections (updateRollingIn).
  bool rolling_in{false};
  std::optional<double> rolling_seen_at;   // the detection looked at last
  double rolling_closing{0.0};             // its closing speed
  bool rolling_before{false};              // the detection before it had the ball coming too

  // Once per tick, before the tree. The closing speed of one detection changes a little from tick to
  // tick (friction, the robot turning), so only a new detection counts as a second word.
  void updateRollingIn()
  {
    const double closing = obs.ball_closing_speed;
    const bool tracked = (obs.ball_state == "tracking" || obs.ball_state == "coasting") &&
                         obs.ball_base_xy.has_value() && std::isfinite(closing);
    const bool coming = tracked && closing >= cfg.walk_in_rolling_speed &&
                        closing <= cfg.walk_in_rolling_max_speed;
    if (!tracked || !obs.ball_seen_at.has_value()) {
      rolling_in = coming;  // no detection times (test override): on the word of this tick alone
      rolling_seen_at.reset();
      rolling_before = false;
      return;
    }
    if (!rolling_seen_at.has_value()) {
      rolling_before = false;
      rolling_seen_at = obs.ball_seen_at;
    } else if (std::abs(*obs.ball_seen_at - *rolling_seen_at) > 0.05) {  // detections are 0.2 s apart
      rolling_before = rolling_closing >= 0.5 * cfg.walk_in_rolling_speed &&
                       rolling_closing <= cfg.walk_in_rolling_max_speed;
      rolling_seen_at = obs.ball_seen_at;
    }
    rolling_closing = closing;
    rolling_in = coming && rolling_before;
  }

  void clearSearch()
  {
    search_dir = 0.0;
    search_looked = false;
    pass_search_at.reset();
    pass_search_done = false;
  }

  // Once per tick, before the tree.
  void updateSearch()
  {
    if (obs.ball_state == "tracking" || obs.ball_state == "coasting") {
      clearSearch();
    }
  }

  const Point2D& kickBall() const
  {
    return kick_ball.has_value() ? *kick_ball : *obs.ball_base_xy;
  }

  void blockKick(const std::string& why)
  {
    if (kick_block.empty()) {
      kick_block = why;
    }
  }

  void resetIntent()
  {
    intent = Intent{};
  }

  bool band(const std::string& key, double value, double enter_le, double exit_gt)
  {
    if (!std::isfinite(value)) {
      hysteresis[key] = false;
      return false;
    }
    const bool prev = hysteresis[key];
    const bool active = prev ? (value <= exit_gt) : (value <= enter_le);
    hysteresis[key] = active;
    return active;
  }

  void clearMotionMemory()
  {
    chosen_foot.clear();
    kick_sent_at.reset();
    kicks_at_request = 0;
    cooldown_until.reset();
    standing_since.reset();
    hysteresis.clear();
    reject_reason.clear();
    kick_ball.reset();
    clearSearch();
  }
};

}  // namespace humanoid_task_bt
