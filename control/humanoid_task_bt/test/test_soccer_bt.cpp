#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <behaviortree_cpp/contrib/json.hpp>

#include "humanoid_task_bt/soccer_bt.hpp"

namespace humanoid_task_bt
{
namespace
{

std::string defaultXmlPath()
{
  return std::filesystem::path(__FILE__).parent_path().parent_path() / "config" / "soccer_bt.xml";
}

TEST(SoccerBT, SearchProgressionAndHaltResetOnPreemption)
{
  SoccerBTConfig cfg;
  cfg.search_sweep_s = 2.0;
  cfg.search_turn_s = 3.0;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.ball_state = "lost";

  // No place to look at: down first, in front of the feet.
  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "LookDownSearch");
  EXPECT_DOUBLE_EQ(intent.head_pitch_rad.value_or(0.0), cfg.search_down_rad);

  obs.now = cfg.search_down_s + 0.1;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "search");
  EXPECT_EQ(intent.active_node, "SweepHeadLastKnown");
  EXPECT_FALSE(intent.head_pitch_rad.has_value());
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_DOUBLE_EQ(intent.wz, 0.0);
  EXPECT_TRUE(intent.head_yaw_offset_rad.has_value());

  // Advance past search_sweep_s -> SequenceWithMemory moves to TurnInPlaceSearch.
  obs.now += 2.1;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "search");
  EXPECT_EQ(intent.active_node, "TurnInPlaceSearch");
  EXPECT_NEAR(intent.wz, cfg.search_wz, 1e-9);

  // Ball found -> ChaseBall preempts SearchLostBall and triggers BT.CPP onHalted().
  obs.now += 0.4;
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{2.0, 0.0};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "chase");
  EXPECT_EQ(intent.active_node, "WalkTowardBall");
  EXPECT_TRUE(intent.head_track_ball);
  EXPECT_GT(intent.vx, 0.0);

  // Ball lost again -> SearchLostBall restarts cleanly from Step 0, now with a place to look at.
  obs.now = 20.0;
  obs.ball_state = "lost";
  obs.ball_base_xy.reset();
  obs.last_ball_base_xy = Point2D{1.0, 0.5};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "search");
  EXPECT_EQ(intent.active_node, "LookAtLastBall");
}

TEST(SoccerBT, ChaseHeadingGateAndCoastingUncertainty)
{
  SoccerBTConfig cfg;
  cfg.chase_heading_gate_rad = 0.4;
  cfg.coast_turn_only_std = 0.5;
  cfg.coast_speed_scale = 0.5;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.1;
  obs.robot_mode = "walk";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{0.5, 1.5};
  obs.ball_pos_std = 0.05;

  // Large bearing -> turn in place.
  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "chase");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_GT(intent.wz, 0.0);
  EXPECT_TRUE(intent.head_track_ball);

  // Aligned -> walk forward.
  obs.now = 0.2;
  obs.ball_base_xy = Point2D{1.5, 0.05};
  intent = bt.tick(obs);
  EXPECT_GT(intent.vx, 0.0);

  // Coasting with high sigma -> turn-only, zero forward speed.
  obs.now = 0.3;
  obs.ball_state = "coasting";
  obs.ball_base_xy = Point2D{1.5, 0.2};
  obs.ball_pos_std = 0.8;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "chase");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_GT(intent.wz, 0.0);
}

TEST(SoccerBT, DribbleZoneWhenGoalIsFarAndHysteresisToChase)
{
  SoccerBTConfig cfg;
  cfg.kick_enter_m = 0.40;
  cfg.dribble_enter_m = 0.70;
  cfg.dribble_exit_m = 0.90;
  cfg.shoot_range_m = 1.5;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.1;
  obs.robot_mode = "walk";
  obs.nav_mode = "navigate";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{0.35, 0.0};
  obs.goal_base_xy = Point2D{4.35, 0.5};
  obs.ball_pos_std = 0.03;

  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "dribble");
  EXPECT_EQ(intent.active_node, "DribblePush");
  EXPECT_GT(intent.vx, 0.0);
  EXPECT_GT(intent.wz, 0.0);
  EXPECT_TRUE(intent.head_track_ball);

  // Within [dribble_enter_m, dribble_exit_m] -> remains in dribble due to hysteresis.
  obs.now = 0.2;
  obs.ball_base_xy = Point2D{0.82, 0.0};
  obs.goal_base_xy = Point2D{4.82, 0.0};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "dribble");

  // Past dribble_exit_m -> drops back to chase.
  obs.now = 0.3;
  obs.ball_base_xy = Point2D{0.95, 0.0};
  obs.goal_base_xy = Point2D{4.95, 0.0};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "chase");
}

TEST(SoccerBT, KickBackwardChainingFootConventionAndAtomicLock)
{
  SoccerBTConfig cfg;
  cfg.kick_settle_s = 0.3;
  cfg.kick_cooldown_s = 1.0;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.standing = false;
  obs.walk_kicks = 2;
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, -0.15};  // robot's right -> URDF 'left_foot'
  obs.ball_pos_std = 0.02;

  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_TRUE(intent.kick_foot.empty());

  obs.now = 0.5;
  obs.standing = true;
  intent = bt.tick(obs);
  EXPECT_TRUE(intent.kick_foot.empty());

  obs.now = 0.85;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_EQ(intent.kick_foot, "left_foot");

  // Leg occludes ball during kick -> atomic lock holds zero and does not fall back to search.
  obs.now = 0.90;
  obs.ball_state = "lost";
  obs.ball_base_xy.reset();
  obs.robot_mode = "kick";
  obs.walk_kick = "kicking";
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_EQ(intent.active_node, "HoldZeroForKick");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_DOUBLE_EQ(intent.wz, 0.0);

  // Kick completes -> cooldown holds zero in kick state.
  obs.now = 1.4;
  obs.robot_mode = "stand";
  obs.walk_kick.clear();
  obs.walk_kicks = 3;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);

  // After cooldown expires -> transitions cleanly to search.
  obs.now = 2.5;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "search");
}

TEST(SoccerBT, KickFootBearingHysteresisPreventsChattering)
{
  SoccerBTConfig cfg;
  cfg.kick_filter_s = 0.0;  // step changes of the raw position: test the bearing band alone
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  // Start inside kick zone (dist ~ 0.36m) with ball slightly inward of left_foot (-0.15):
  // ball at (0.35, -0.09) -> bearing_err = atan2(y,x) - asin(-0.15/dist) ~ +0.176 rad
  // > kick_bearing_enter_rad (0.12) -> TurnToLineUpFoot.
  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.standing = false;
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{0.35, -0.09};
  obs.ball_pos_std = 0.02;

  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_EQ(intent.active_node, "TurnToLineUpFoot");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);

  // Align within enter threshold (bearing_err ~ +0.029 rad <= 0.12) -> enters SlowLineUpApproach.
  obs.now = 0.1;
  obs.ball_base_xy = Point2D{0.35, -0.14};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "SlowLineUpApproach");
  EXPECT_GE(intent.vx, cfg.kick_approach_min_speed);
  EXPECT_LE(std::abs(intent.wz), cfg.kick_approach_max_wz + 1e-9);

  // Sway back to (0.35, -0.09) where bearing_err ~ +0.176 rad (between enter=0.12 and exit=0.24):
  // hysteresis must keep SlowLineUpApproach instead of chattering back to TurnToLineUpFoot.
  obs.now = 0.2;
  obs.ball_base_xy = Point2D{0.35, -0.09};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "SlowLineUpApproach");
  EXPECT_GE(intent.vx, cfg.kick_approach_min_speed);
  EXPECT_LE(std::abs(intent.wz), cfg.kick_approach_max_wz + 1e-9);

  // Exceed exit threshold ((0.35, -0.05) -> bearing_err ~ +0.296 rad > 0.24) -> TurnToLineUpFoot.
  obs.now = 0.3;
  obs.ball_base_xy = Point2D{0.35, -0.05};
  intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "TurnToLineUpFoot");
}

TEST(SoccerBT, KickWindowHoldsZeroToSettleBeforeStriking)
{
  SoccerBTConfig cfg;
  cfg.kick_settle_s = 0.3;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.standing = false;  // still walking / stepping when entering kick window
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, -0.15};  // inside InKickWindow for left_foot
  obs.ball_pos_std = 0.02;

  // Must command HoldZeroForSettle (vx=0, wz=0), NOT fall back to SlowLineUpApproach.
  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_EQ(intent.active_node, "HoldZeroForSettle");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_DOUBLE_EQ(intent.wz, 0.0);
  EXPECT_TRUE(intent.kick_foot.empty());

  // Robot finishes its last step and reports standing=true -> still settles for kick_settle_s.
  obs.now = 0.2;
  obs.standing = true;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "HoldZeroForSettle");
  EXPECT_TRUE(intent.kick_foot.empty());

  // Once settled for >= kick_settle_s -> triggers SendKickRequest.
  obs.now = 0.55;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "SendKickRequest");
  EXPECT_EQ(intent.kick_foot, "left_foot");
}

TEST(SoccerBT, WalkInKickNeedsOnlyANearBallAhead)
{
  Observation obs;
  obs.now = 1.0;
  obs.robot_mode = "walk";
  obs.standing = false;
  obs.ball_state = "coasting";
  obs.ball_base_xy = Point2D{0.6, 0.1};
  obs.ball_pos_std = 0.6;  // what the K1 reports for a ball lying still

  SoccerBehaviorTree lined_up(defaultXmlPath(), SoccerBTConfig{});
  EXPECT_TRUE(lined_up.tick(obs).kick_foot.empty());

  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  const auto refuses = [&](Observation o) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    return bt.tick(o).kick_foot.empty() ? bt.kickBlock() : std::string("kicked");
  };
  Observation bad = obs;
  bad.ball_base_xy = Point2D{0.8, 0.0};
  EXPECT_EQ(refuses(bad), "outside_kick_zone");
  bad.ball_base_xy = Point2D{0.4, 0.3};
  EXPECT_EQ(refuses(bad), "ball_not_ahead");
  bad = obs;
  bad.ball_pos_std = 1.0;
  EXPECT_EQ(refuses(bad), "ball_uncertain");
  bad = obs;
  bad.ball_state = "lost";
  EXPECT_EQ(refuses(bad), "ball_not_tracked");
  bad = obs;
  bad.estop = true;
  EXPECT_NE(refuses(bad), "kicked");

  SoccerBehaviorTree bt(defaultXmlPath(), cfg);
  EXPECT_FALSE(bt.tick(obs).kick_foot.empty());
  obs.now += 0.05;  // one request, then it holds still until the kick is reported
  const auto next = bt.tick(obs);
  EXPECT_TRUE(next.kick_foot.empty());
  EXPECT_DOUBLE_EQ(next.vx, 0.0);
}

TEST(SoccerBT, WalkInKickAsksEarlierForABallRollingIn)
{
  Observation obs;
  obs.now = 1.0;
  obs.robot_mode = "walk";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{1.1, 0.1};
  obs.ball_pos_std = 0.6;
  obs.ball_speed = obs.ball_closing_speed = 0.5;

  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  const auto result = [&cfg](const Observation& o) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    return bt.tick(o).kick_foot.empty() ? bt.kickBlock() : std::string("kicked");
  };
  EXPECT_EQ(result(obs), "outside_kick_zone");  // off by default
  cfg.walk_in_rolling_distance_m = 1.15;
  EXPECT_EQ(result(obs), "kicked");

  Observation o = obs;
  o.ball_closing_speed = 0.2;  // still, or noise
  EXPECT_EQ(result(o), "outside_kick_zone");
  o.ball_closing_speed = -0.5;  // rolling away
  EXPECT_EQ(result(o), "outside_kick_zone");
  o = obs;
  o.ball_base_xy = Point2D{1.3, 0.0};
  EXPECT_EQ(result(o), "outside_kick_zone");
  o.ball_base_xy = Point2D{0.9, 0.5};
  EXPECT_EQ(result(o), "ball_not_ahead");
  o = obs;
  o.ball_pos_std = 1.0;
  EXPECT_EQ(result(o), "ball_uncertain");
  o = obs;
  o.ball_base_xy = Point2D{0.6, 0.0};
  o.ball_closing_speed = 0.0;  // the still ball is asked for as before
  EXPECT_EQ(result(o), "kicked");
}

// K1, 2026-12-31, kick 7: one wrong detection had the ball coming at 2.4 m/s (1.1 on video).
TEST(SoccerBT, RollingBallNeedsTwoDetections)
{
  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  cfg.walk_in_rolling_distance_m = 1.15;
  // One detection every 0.24 s, seen on 5 ticks each; returns the detection the kick was asked on, or -1.
  const auto asked_on = [&cfg](const std::vector<double>& closing, double dist, double age_jitter = 0.0) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    for (std::size_t i = 0; i < closing.size(); ++i) {
      for (int k = 0; k < 5; ++k) {
        Observation o;
        o.now = 1.0 + 0.24 * i + 0.05 * k;
        o.robot_mode = "walk";
        o.ball_state = k == 0 ? "tracking" : "coasting";
        o.ball_base_xy = Point2D{dist, 0.0};
        o.ball_pos_std = 0.3;
        o.ball_speed = std::abs(closing[i]);
        o.ball_closing_speed = closing[i] * (1.0 - 0.02 * k);
        o.ball_seen_at = 1.0 + 0.24 * i - 0.3 + (k % 2 ? age_jitter : 0.0);
        if (!bt.tick(o).kick_foot.empty()) {
          return static_cast<int>(i);
        }
      }
    }
    return -1;
  };
  EXPECT_EQ(asked_on({0.0, 2.6, -1.4, -0.7, 0.0}, 0.97), -1);  // a still ball, one detection 0.5 m off
  EXPECT_EQ(asked_on({0.0, 4.2, -4.5, -0.3, 0.0}, 0.97), -1);  // 0.8 m off
  EXPECT_EQ(asked_on({0.0, 6.3, 5.7, -4.9, 0.0}, 0.97), -1);   // 1.2 m off: wrong twice, but too fast
  EXPECT_EQ(asked_on({2.4}, 0.97), -1);                        // the first detection of all
  EXPECT_EQ(asked_on({2.4, 0.1, 0.0}, 0.97, 0.03), -1);        // the clock's jitter is no detection
  EXPECT_EQ(asked_on({0.0, 0.13, 0.40, 0.58}, 1.1), 3);        // a pass at 1 m/s, as the tracker reports it
  EXPECT_EQ(asked_on({0.0, 0.20, 0.40, 0.58}, 1.1), 2);
  EXPECT_EQ(asked_on({0.0, 2.6}, 0.6), 0);                     // near: as for a still ball

  // Confirmed on its way, so nothing is lost at the line.
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);
  Observation o;
  o.robot_mode = "walk";
  o.ball_state = "tracking";
  o.ball_pos_std = 0.2;
  o.ball_speed = o.ball_closing_speed = 0.8;
  for (int i = 0; i < 20; ++i) {
    o.now = 1.0 + 0.24 * i;
    o.ball_seen_at = o.now - 0.3;
    o.ball_base_xy = Point2D{2.5 - 0.8 * 0.24 * i, 0.0};
    const bool asked = !bt.tick(o).kick_foot.empty();
    EXPECT_EQ(asked, o.ball_base_xy->x <= 1.15) << o.ball_base_xy->x;
    if (asked) {
      break;
    }
  }
}

TEST(SoccerBT, PassModeKicksAtThePersonAndGoesBackInsteadOfChasing)
{
  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  cfg.walk_in_rolling_distance_m = 1.15;
  Observation obs;
  obs.now = 1.0;
  obs.robot_mode = "walk";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{1.0, 0.0};
  obs.ball_pos_std = 0.1;
  obs.ball_speed = obs.ball_closing_speed = 0.6;
  obs.spot_base_xy = Point2D{0.0, 0.0};
  obs.person_base_xy = Point2D{2.6, 1.6};

  const auto tick = [&cfg](const Observation& o) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    return bt.tick(o);
  };
  EXPECT_FALSE(tick(obs).kick_foot.empty());  // off by default: as before, with no direction
  EXPECT_FALSE(tick(obs).kick_direction_rad.has_value());

  cfg.pass_mode = true;
  auto in = tick(obs);
  ASSERT_FALSE(in.kick_foot.empty());
  ASSERT_TRUE(in.kick_direction_rad.has_value());
  EXPECT_NEAR(*in.kick_direction_rad, M_PI / 4, 1e-9);  // from the ball to the person

  // The ball is with the person, 0.6 m were walked during the kick: straight back.
  obs.ball_base_xy = Point2D{2.4, 0.0};
  obs.ball_speed = obs.ball_closing_speed = 0.0;
  obs.spot_base_xy = Point2D{-0.6, 0.0};
  obs.person_base_xy = Point2D{2.4, 0.0};
  in = tick(obs);
  EXPECT_EQ(in.active_node, "HoldPassSpot");
  EXPECT_LT(in.vx, 0.0);
  EXPECT_NEAR(in.wz, 0.0, 1e-9);
  obs.ball_closing_speed = 0.6;  // it comes: stand for the kick
  EXPECT_DOUBLE_EQ(tick(obs).vx, 0.0);

  obs.spot_base_xy = Point2D{0.05, 0.0};  // at the spot: wait, also for a ball near the dribble zone
  obs.ball_closing_speed = 0.0;
  EXPECT_DOUBLE_EQ(tick(obs).vx, 0.0);
  obs.ball_base_xy = Point2D{0.8, 0.0};  // stopped short of it: fetch it
  EXPECT_GT(tick(obs).vx, 0.0);
  obs.ball_state = "lost";  // no search turn: look at the person
  obs.ball_base_xy.reset();
  in = tick(obs);
  EXPECT_EQ(in.active_node, "HoldPassSpot");
  EXPECT_DOUBLE_EQ(in.wz, 0.0);
  EXPECT_DOUBLE_EQ(in.head_yaw_offset_rad.value_or(9.0), 0.0);
}

// The side comes from the place on the field, not from the bearing the ball had: a kick turns the robot.
// It is kept while the robot turns past that place, and the two looks are not repeated.
TEST(SoccerBT, SearchGoesToTheLastPlaceAndKeepsItsSide)
{
  SoccerBTConfig cfg;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);
  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{1.5, 0.3};  // last on the left
  bt.tick(obs);
  obs.ball_state = "lost";
  obs.ball_base_xy.reset();

  std::map<std::string, int> starts;
  std::string last;
  double heading = 100.0 * M_PI / 180.0;  // the kick turned it 100 deg left: the ball is now on the right
  double turned = 0.0;
  double yaw_lo = 0.0;
  double yaw_hi = 0.0;
  for (; obs.now < 40.0; obs.now += 0.05) {
    const double b = std::atan2(0.3, 1.5) - heading;
    obs.last_ball_base_xy = Point2D{1.53 * std::cos(b), 1.53 * std::sin(b)};
    const auto in = bt.tick(obs);
    EXPECT_EQ(in.high_level_state, "search");
    EXPECT_DOUBLE_EQ(in.vx, 0.0);
    EXPECT_LE(in.wz, 0.0) << "at " << obs.now;
    if (in.active_node != last) {
      last = in.active_node;
      ++starts[last];
      if (last == "LookAtLastBall") {
        EXPECT_NEAR(*in.head_yaw_offset_rad, -cfg.search_head_max_rad, 1e-9);
        EXPECT_NEAR(in.head_pitch_rad.value_or(0.0), std::atan2(cfg.search_camera_height_m, 1.53), 1e-9);
      }
    }
    if (last == "SweepHeadLastKnown") {
      yaw_lo = std::min(yaw_lo, *in.head_yaw_offset_rad);
      yaw_hi = std::max(yaw_hi, *in.head_yaw_offset_rad);
    }
    heading += in.wz * 0.05;
    turned += std::abs(in.wz) * 0.05;
  }
  EXPECT_EQ(starts["LookAtLastBall"], 1);
  EXPECT_EQ(starts["LookDownSearch"], 1);
  EXPECT_GE(starts["TurnInPlaceSearch"], 3);
  EXPECT_GT(turned, 2.0);
  EXPECT_NEAR(yaw_lo, -cfg.search_head_amp_rad, 0.05);  // the sweep is done to both ends
  EXPECT_NEAR(yaw_hi, cfg.search_head_amp_rad, 0.05);
}

// Pass mode: one search on the spot, at most pass_search_turn_rad off the person, then back to facing them.
TEST(SoccerBT, PassModeSearchesOnceAndFacesThePersonAgain)
{
  SoccerBTConfig cfg;
  cfg.pass_mode = true;
  for (const double ball_deg : {5.0, 60.0, -150.0}) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    Observation obs;
    obs.robot_mode = "stand";
    obs.ball_state = "lost";
    obs.spot_base_xy = Point2D{0.05, 0.0};
    double heading = 0.0;
    double most = 0.0;
    double down = 0.0;
    for (obs.now = 0.0; obs.now < 40.0; obs.now += 0.05) {
      const double b = ball_deg * M_PI / 180.0 - heading;
      obs.last_ball_base_xy = Point2D{std::cos(b), std::sin(b)};
      obs.person_base_xy = Point2D{3.0 * std::cos(heading), -3.0 * std::sin(heading)};
      const auto in = bt.tick(obs);
      EXPECT_EQ(in.active_node, "HoldPassSpot");
      EXPECT_DOUBLE_EQ(in.vx, 0.0);
      down = std::max(down, in.head_pitch_rad.value_or(0.0));
      heading += in.wz * 0.05;
      most = std::abs(heading) > std::abs(most) ? heading : most;
    }
    EXPECT_NEAR(down, cfg.search_down_rad, 1e-9);
    EXPECT_LE(std::abs(most), cfg.pass_search_turn_rad + 0.01);
    EXPECT_EQ(std::abs(most) > 0.5, std::abs(ball_deg) > 30.0) << ball_deg;
    if (std::abs(ball_deg) > 30.0) {
      EXPECT_GT(most * ball_deg, 0.0);  // to the ball's side
    }
    EXPECT_NEAR(heading, 0.0, 0.02);
    EXPECT_TRUE(bt.context().pass_search_done);

    // Carried off the spot and back: no second search. A tracked ball allows the next one.
    obs.spot_base_xy = Point2D{-0.5, 0.0};
    bt.tick(obs);
    obs.spot_base_xy = Point2D{0.05, 0.0};
    obs.now += 5.0;
    EXPECT_FALSE(bt.tick(obs).head_pitch_rad.has_value());
    obs.ball_state = "tracking";
    obs.ball_base_xy = Point2D{2.5, 0.0};
    bt.tick(obs);
    obs.ball_state = "lost";
    obs.ball_base_xy.reset();
    EXPECT_TRUE(bt.tick(obs).head_pitch_rad.has_value());
  }
}

// K1, 2026-12-31, kick 8: asked for 1.2 s after the last detection, with the ball 0.06 m ahead.
TEST(SoccerBT, WalkInKickNeedsARecentBallInFrontOfTheFeet)
{
  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  const auto asks = [&cfg](double x, std::optional<double> age) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    Observation obs;
    obs.now = 10.0;
    obs.robot_mode = "stand";
    obs.standing = true;
    obs.ball_state = "tracking";
    obs.ball_base_xy = Point2D{x, 0.0};
    obs.ball_pos_std = 0.4;
    if (age.has_value()) {
      obs.ball_seen_at = obs.now - *age;
    }
    return !bt.tick(obs).kick_foot.empty();
  };
  EXPECT_TRUE(asks(0.6, 0.4));
  EXPECT_TRUE(asks(0.6, std::nullopt));
  EXPECT_FALSE(asks(0.6, 1.2));
  EXPECT_FALSE(asks(0.06, 0.4));
}

// On the K1 (2026-12-31) it stepped in place for good 0.7 m to the side of the spot.
TEST(SoccerBT, PassModeGetsBackFromAnySide)
{
  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  cfg.pass_mode = true;
  const std::vector<Point2D> starts = {{0.6, 0.0}, {-0.6, 0.0}, {0.0, 0.3}, {0.0, -0.7}, {0.5, 0.5},
                                       {-0.11, 0.71}, {-0.4, -0.6}, {1.0, -0.9}};
  for (const auto& start : starts) {
    for (const double yaw0 : {0.0, 1.2, -2.0, 3.1}) {
      SoccerBehaviorTree bt(defaultXmlPath(), cfg);
      double x = start.x, y = start.y, yaw = yaw0;
      for (int i = 0; i < 40 * 20; ++i) {
        const auto base = [&](double px, double py) {
          const double dx = px - x, dy = py - y;
          return Point2D{std::cos(yaw) * dx + std::sin(yaw) * dy, -std::sin(yaw) * dx + std::cos(yaw) * dy};
        };
        Observation o;
        o.now = 1.0 + 0.05 * i;
        o.robot_mode = "walk";
        o.ball_state = "lost";
        o.spot_base_xy = base(0.0, 0.0);
        o.person_base_xy = base(3.0, 0.0);
        const auto in = bt.tick(o);
        EXPECT_LE(std::abs(in.vx), cfg.pass_back_speed + 1e-9);
        x += 0.05 * in.vx * std::cos(yaw);
        y += 0.05 * in.vx * std::sin(yaw);
        yaw += 0.05 * in.wz;
      }
      EXPECT_LE(std::hypot(x, y), cfg.pass_spot_exit_m) << start.x << "," << start.y << " yaw " << yaw0;
      EXPECT_LT(std::abs(std::remainder(yaw, 2 * M_PI)), 0.15) << start.x << "," << start.y << " yaw " << yaw0;
    }
  }
}

TEST(SoccerBT, PassModeStandsStillWhenItMayNotPlay)
{
  SoccerBTConfig cfg;
  cfg.kick_walk_in = true;
  cfg.pass_mode = true;
  Observation ok;
  ok.now = 1.0;
  ok.robot_mode = "walk";
  ok.ball_state = "tracking";
  ok.ball_base_xy = Point2D{0.5, 0.0};
  ok.ball_pos_std = 0.1;
  ok.spot_base_xy = Point2D{0.0, 0.0};
  ok.person_base_xy = Point2D{3.0, 0.0};
  const auto check = [&cfg](const Observation& o, const std::string& why, bool still) {
    SoccerBehaviorTree bt(defaultXmlPath(), cfg);
    const auto in = bt.tick(o);
    EXPECT_TRUE(in.kick_foot.empty()) << why;
    EXPECT_EQ(bt.kickBlock(), why);
    EXPECT_LE(in.vx, 0.0) << why;
    if (still) {
      EXPECT_DOUBLE_EQ(in.vx, 0.0) << why;
      EXPECT_DOUBLE_EQ(in.wz, 0.0) << why;
    }
  };
  Observation o = ok;
  o.spot_base_xy.reset();
  check(o, "pass_spot_not_marked", true);
  o = ok;
  o.person_base_xy.reset();
  check(o, "pass_spot_not_marked", true);
  o = ok;
  o.spot_base_xy = Point2D{-1.6, 0.0};
  check(o, "too_far_from_pass_spot", true);
  o = ok;
  o.spot_base_xy = Point2D{-0.8, 0.0};
  o.ball_base_xy = Point2D{0.6, 0.0};
  check(o, "off_the_pass_spot", false);
  o = ok;
  o.person_base_xy = Point2D{0.9, 0.0};
  check(o, "person_too_close", false);
  o = ok;
  o.person_base_xy = Point2D{0.0, 3.0};
  o.ball_base_xy = Point2D{0.5, 0.0};
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);
  EXPECT_TRUE(bt.tick(o).kick_foot.empty());
  EXPECT_EQ(bt.kickBlock(), "person_not_ahead");
}

TEST(SoccerBT, SafetyPreemptsAllStatesAndClearsMemory)
{
  SoccerBTConfig cfg;
  cfg.kick_settle_s = 0.1;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.standing = true;
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, 0.16};
  obs.ball_pos_std = 0.02;

  bt.tick(obs);
  obs.now = 0.2;
  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.kick_foot, "right_foot");
  EXPECT_TRUE(bt.context().kick_sent_at.has_value());

  // Falling immediately preempts ongoing kick and clears volatile memory.
  obs.now = 0.3;
  obs.robot_mode = "falling";
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "safety");
  EXPECT_EQ(intent.active_node, "HaltAndClearMemory");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_DOUBLE_EQ(intent.wz, 0.0);
  EXPECT_TRUE(intent.kick_foot.empty());
  EXPECT_FALSE(bt.context().kick_sent_at.has_value());

  // NavMode HOLD stops base and scans head features.
  obs.now = 1.0;
  obs.robot_mode = "stand";
  obs.nav_mode = "hold";
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "safety");
  EXPECT_EQ(intent.active_node, "HoldAndScanFeatures");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);
  EXPECT_DOUBLE_EQ(intent.wz, 0.0);
  EXPECT_TRUE(intent.head_yaw_offset_rad.has_value());
}

TEST(SoccerBT, LocalOnlyNavModeForbidsGoalKickButAllowsDribble)
{
  SoccerBTConfig cfg;
  cfg.shoot_range_m = 3.0;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.nav_mode = "local_only";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, 0.16};
  obs.goal_base_xy = Point2D{1.5, 0.0};
  obs.ball_pos_std = 0.02;
  obs.standing = true;

  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "dribble");
  EXPECT_TRUE(intent.kick_foot.empty());
}

TEST(SoccerBT, SearchRepeatsSweepAndTurnAfterIdle)
{
  SoccerBTConfig cfg;
  cfg.search_down_s = 1.0;
  cfg.search_sweep_s = 1.0;
  cfg.search_turn_s = 1.0;
  cfg.search_idle_s = 1.0;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.robot_mode = "stand";
  obs.ball_state = "lost";
  const std::vector<std::pair<double, std::string>> steps = {
    {0.0, "LookDownSearch"},
    {1.1, "SweepHeadLastKnown"}, {2.2, "TurnInPlaceSearch"}, {3.3, "SearchIdleHold"},
    {4.4, "SearchIdleHold"},     // idle elapsed: the search sequence completes ...
    {4.5, "SweepHeadLastKnown"},  // ... and starts again, without the look down, instead of waiting forever
    {5.6, "TurnInPlaceSearch"},
  };
  for (const auto& [now, node] : steps) {
    obs.now = now;
    const auto intent = bt.tick(obs);
    EXPECT_EQ(intent.high_level_state, "search") << now;
    EXPECT_EQ(intent.active_node, node) << now;
  }
}

TEST(SoccerBT, KickBlockNamesTheFirstFailingCheck)
{
  SoccerBTConfig cfg;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "walk";
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, -0.15};  // inside the left-foot kick window
  obs.ball_pos_std = 0.02;

  // A goal without trusted localization: the goal check blocks, and says so.
  obs.nav_mode = "unknown";
  obs.goal_base_xy = Point2D{1.5, -0.15};
  bt.tick(obs);
  EXPECT_EQ(bt.kickBlock(), "goal_needs_nav_navigate_got_unknown");

  // No goal, in the window, but the walking controller does not report standing.
  obs.now = 0.1;
  obs.goal_base_xy.reset();
  obs.nav_mode = "navigate";
  obs.standing = false;
  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "HoldZeroForSettle");
  EXPECT_EQ(bt.kickBlock(), "not_standing");

  obs.now = 0.2;
  obs.standing = true;
  bt.tick(obs);
  EXPECT_EQ(bt.kickBlock(), "settling");

  // Engaged: a ball touched to 0.2 m/s (under kick_keep_ball_speed) keeps the kick branch.
  obs.now = 0.25;
  obs.ball_speed = 0.2;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "kick");
  EXPECT_NE(bt.kickBlock(), "ball_moving");

  // Faster than the keep limit blocks before any geometry check.
  obs.now = 0.3;
  obs.ball_speed = 0.5;
  bt.tick(obs);
  EXPECT_EQ(bt.kickBlock(), "ball_moving");

  // When the kick is sent the block is empty and exported in the snapshot.
  obs.ball_speed = 0.0;
  obs.now = 0.4;
  bt.tick(obs);
  obs.now = 0.8;
  intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "SendKickRequest");
  EXPECT_EQ(bt.kickBlock(), "");
  const auto snap = nlohmann::json::parse(bt.exportTreeSnapshotJson());
  EXPECT_TRUE(snap["memory"].contains("kick_block"));

  // Ball behind the kick point (the gait cannot step back): leave the kick branch.
  obs.now = 5.0;  // after the kick timeout and cooldown
  obs.walk_kicks = 1;
  bt.tick(obs);
  obs.now = 7.0;
  obs.ball_base_xy = Point2D{0.05, -0.15};
  intent = bt.tick(obs);
  EXPECT_EQ(bt.kickBlock(), "overran_ball");
  EXPECT_NE(intent.high_level_state, "kick");
}

TEST(SoccerBT, KickWindowRidesThroughGaitSway)
{
  SoccerBTConfig cfg;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);
  Observation obs;
  obs.robot_mode = "walk";
  obs.ball_state = "tracking";
  obs.ball_pos_std = 0.03;
  obs.standing = false;
  // Stepping in place: the ball estimate swings +-6 cm sideways at 1 Hz around the
  // left foot's line, wider than the +-3.5 cm window; the filtered position stays inside.
  int settle = 0, ticks = 0;
  for (double t = 0.0; t < 6.0; t += 0.05) {
    obs.now = t;
    obs.ball_base_xy = Point2D{cfg.kick_target_x, cfg.left_foot_y + 0.06 * std::sin(2 * M_PI * t)};
    const auto intent = bt.tick(obs);
    if (t > 2.0) {
      ++ticks;
      settle += intent.active_node == "HoldZeroForSettle";
    }
  }
  EXPECT_EQ(settle, ticks);

  // Raw positions (kick_filter_s = 0) leave the window during the sway.
  cfg.kick_filter_s = 0.0;
  SoccerBehaviorTree raw_bt(defaultXmlPath(), cfg);
  settle = ticks = 0;
  for (double t = 0.0; t < 6.0; t += 0.05) {
    obs.now = t;
    obs.ball_base_xy = Point2D{cfg.kick_target_x, cfg.left_foot_y + 0.06 * std::sin(2 * M_PI * t)};
    const auto intent = raw_bt.tick(obs);
    if (t > 2.0) {
      ++ticks;
      settle += intent.active_node == "HoldZeroForSettle";
    }
  }
  EXPECT_LT(settle, ticks);
}

TEST(SoccerBT, XmlContainsTreeNodesModelForGroot2)
{
  std::ifstream ifs(defaultXmlPath());
  ASSERT_TRUE(ifs.is_open());
  std::ostringstream buf;
  buf << ifs.rdbuf();
  const std::string xml = buf.str();
  const auto model_pos = xml.find("<TreeNodesModel>");
  ASSERT_NE(model_pos, std::string::npos);
  const std::string model_section = xml.substr(model_pos);

  const std::string generated = SoccerBehaviorTree::nodesModelXml();
  EXPECT_NE(generated.find("<Condition ID=\"IsBodyNotControllable\">"), std::string::npos);
  // Check every registered node ID appears inside soccer_bt.xml's <TreeNodesModel>.
  for (const char* id : {
           "AimHeadAtBall", "CanAttemptKick", "CanDribble", "DribblePush",
           "FootBearingOK", "HaltAndClearMemory", "HasBallTrack", "HoldAndScanFeatures",
           "HoldZeroForKick", "HoldZeroForSettle", "InKickWindow", "IsBodyNotControllable",
           "HoldPassSpot", "IsGoalAligned", "IsPassMode", "IsKickInFlightOrCooldown", "IsNavHold", "SearchIdleHold",
           "SendKickRequest", "SlowLineUpApproach", "StandingSettled",
           "LookAtLastBall", "LookDownSearch", "SweepHeadLastKnown", "TurnInPlaceSearch", "TurnToLineUpFoot",
           "WalkTowardBall"}) {
    EXPECT_NE(model_section.find(std::string("ID=\"") + id + "\""), std::string::npos)
        << "Missing node ID: " << id;
  }
}

std::string readDefaultXml()
{
  std::ifstream ifs(defaultXmlPath());
  std::ostringstream buf;
  buf << ifs.rdbuf();
  return buf.str();
}

std::string replaceOnce(std::string s, const std::string& from, const std::string& to)
{
  const auto pos = s.find(from);
  if (pos != std::string::npos) {
    s.replace(pos, from.size(), to);
  }
  return s;
}

// Remove the substring [from_marker, to_marker + len(to_marker)).
std::string cutBetween(std::string s, const std::string& from_marker, const std::string& to_marker)
{
  const auto a = s.find(from_marker);
  const auto b = s.find(to_marker, a);
  if (a != std::string::npos && b != std::string::npos) {
    s.erase(a, b + to_marker.size() - a);
  }
  return s;
}

std::map<std::string, nlohmann::json> nodesByName(const nlohmann::json& snap)
{
  std::map<std::string, nlohmann::json> out;
  for (const auto& n : snap["nodes"]) {
    out[n["name"].get<std::string>()] = n;
  }
  return out;
}

TEST(SoccerBTSnapshot, StructureNodeCountAndLiveStatus)
{
  SoccerBehaviorTree bt(defaultXmlPath());
  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.ball_state = "lost";
  bt.tick(obs);

  const auto snap = nlohmann::json::parse(bt.exportTreeSnapshotJson(42.5));
  EXPECT_DOUBLE_EQ(snap["tick_us"].get<double>(), 42.5);
  ASSERT_TRUE(snap["nodes"].is_array());
  // soccer_bt.xml: 1 root + 3 safety/kick-lock groups (3 each) + KickBall (15)
  // + Pass (3) + Dribble (4) + Chase (4) + Search (6) = 42 nodes.
  EXPECT_EQ(snap["nodes"].size(), 42u);
  EXPECT_EQ(snap["node_count"].get<std::size_t>(), 42u);

  std::set<int> uids;
  std::map<int, nlohmann::json> by_uid;
  const std::set<std::string> statuses{"IDLE", "RUNNING", "SUCCESS", "FAILURE"};
  const std::set<std::string> types{"Control", "Decorator", "Condition", "Action"};
  for (const auto& n : snap["nodes"]) {
    for (const char* key : {"uid", "parent_uid", "name", "registration_name", "type", "status",
                            "children_uids"}) {
      ASSERT_TRUE(n.contains(key)) << "node missing key " << key;
    }
    EXPECT_TRUE(statuses.count(n["status"].get<std::string>())) << n.dump();
    EXPECT_TRUE(types.count(n["type"].get<std::string>())) << n.dump();
    uids.insert(n["uid"].get<int>());
    by_uid[n["uid"].get<int>()] = n;
  }
  EXPECT_EQ(uids.size(), 42u) << "UIDs must be unique";

  // Root is first with parent -1; every child link is mirrored by parent_uid.
  EXPECT_EQ(snap["nodes"][0]["parent_uid"].get<int>(), -1);
  EXPECT_EQ(snap["root_uid"].get<int>(), snap["nodes"][0]["uid"].get<int>());
  for (const auto& [uid, n] : by_uid) {
    for (const auto& c : n["children_uids"]) {
      ASSERT_TRUE(by_uid.count(c.get<int>()));
      EXPECT_EQ(by_uid[c.get<int>()]["parent_uid"].get<int>(), uid);
    }
  }

  auto named = nodesByName(snap);
  EXPECT_EQ(named["RootPriority"]["registration_name"], "ReactiveFallback");
  EXPECT_EQ(named["RootPriority"]["type"], "Control");
  EXPECT_EQ(named["RootPriority"]["status"], "RUNNING");
  EXPECT_EQ(named["SearchLostBall"]["status"], "RUNNING");
  EXPECT_EQ(named["LookDownSearch"]["status"], "RUNNING");
  EXPECT_EQ(named["LookDownSearch"]["type"], "Action");
  EXPECT_EQ(named["SafetyBodyGuard"]["status"], "FAILURE");
  EXPECT_EQ(named["IsBodyNotControllable"]["type"], "Condition");
  EXPECT_EQ(named["IsBodyNotControllable"]["ports"]["estop"], "{estop}");
  EXPECT_EQ(named["RootPriority"]["children_uids"].size(), 8u);

  EXPECT_EQ(snap["intent"]["high_level_state"], "search");
  EXPECT_EQ(snap["intent"]["active_node"], "LookDownSearch");
  EXPECT_EQ(snap["obs"]["ball_state"], "lost");
  EXPECT_TRUE(snap["obs"]["ball_base_xy"].is_null());
  EXPECT_TRUE(snap["obs"]["ball_pos_std"].is_null()) << "inf must export as null";
}

TEST(SoccerBTSnapshot, MemoryAndCfgFields)
{
  SoccerBTConfig cfg;
  cfg.kick_settle_s = 0.3;
  cfg.kick_enter_m = 0.42;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.walk_kicks = 2;
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, -0.15};
  obs.ball_pos_std = 0.02;
  bt.tick(obs);
  obs.now = 0.5;
  obs.standing = true;
  bt.tick(obs);
  obs.now = 0.85;
  const auto intent = bt.tick(obs);
  ASSERT_EQ(intent.kick_foot, "left_foot");

  const auto snap = nlohmann::json::parse(bt.exportTreeSnapshotJson());
  const auto& mem = snap["memory"];
  for (const char* key : {"chosen_foot", "kick_sent_at", "kicks_at_request", "cooldown_until",
                          "standing_since", "last_ball_bearing_rad", "hysteresis",
                          "reject_reason"}) {
    EXPECT_TRUE(mem.contains(key)) << key;
  }
  EXPECT_EQ(mem["chosen_foot"], "left_foot");
  EXPECT_DOUBLE_EQ(mem["kick_sent_at"].get<double>(), 0.85);
  EXPECT_EQ(mem["kicks_at_request"].get<int>(), 2);
  EXPECT_TRUE(mem["hysteresis"].is_object());

  const auto& c = snap["cfg"];
  EXPECT_DOUBLE_EQ(c["left_foot_y"].get<double>(), -0.15);
  EXPECT_DOUBLE_EQ(c["right_foot_y"].get<double>(), 0.16);
  EXPECT_DOUBLE_EQ(c["kick_target_x"].get<double>(), cfg.kick_target_x);
  EXPECT_DOUBLE_EQ(c["kick_window_x"].get<double>(), cfg.kick_window_x);
  EXPECT_DOUBLE_EQ(c["kick_window_y"].get<double>(), cfg.kick_window_y);
  EXPECT_DOUBLE_EQ(c["kick_enter_m"].get<double>(), 0.42);
  for (const char* key : {"kick_exit_m", "dribble_enter_m", "dribble_exit_m", "shoot_range_m"}) {
    EXPECT_TRUE(c[key].is_number()) << key;
  }

  EXPECT_EQ(snap["intent"]["kick_foot"], "left_foot");
  EXPECT_DOUBLE_EQ(snap["obs"]["ball_base_xy"]["y"].get<double>(), -0.15);
  EXPECT_DOUBLE_EQ(snap["obs"]["ball_pos_std"].get<double>(), 0.02);
}

TEST(SoccerBTReload, ValidXmlSwapsTreeAndKeepsKickLock)
{
  SoccerBTConfig cfg;
  cfg.kick_settle_s = 0.1;
  SoccerBehaviorTree bt(defaultXmlPath(), cfg);

  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  obs.standing = true;
  obs.ball_state = "tracking";
  obs.ball_base_xy = Point2D{cfg.kick_target_x, 0.16};
  obs.ball_pos_std = 0.02;
  bt.tick(obs);
  obs.now = 0.2;
  ASSERT_EQ(bt.tick(obs).kick_foot, "right_foot");

  const std::string xml =
      replaceOnce(readDefaultXml(), "name=\"SearchLostBall\"", "name=\"SearchLostBallV2\"");
  std::string err = "stale";
  ASSERT_TRUE(bt.reloadFromXmlText(xml, &err)) << err;
  EXPECT_TRUE(err.empty());
  EXPECT_EQ(bt.reloadCount(), 1u);
  // Kick lock memory survives reload: the in-flight kick still holds zero.
  EXPECT_TRUE(bt.context().kick_sent_at.has_value());

  obs.now = 0.3;
  obs.robot_mode = "kick";
  obs.walk_kick = "kicking";
  obs.ball_state = "lost";
  obs.ball_base_xy.reset();
  auto intent = bt.tick(obs);
  EXPECT_EQ(intent.active_node, "HoldZeroForKick");
  EXPECT_DOUBLE_EQ(intent.vx, 0.0);

  auto named = nodesByName(nlohmann::json::parse(bt.exportTreeSnapshotJson()));
  EXPECT_TRUE(named.count("SearchLostBallV2"));
  EXPECT_FALSE(named.count("SearchLostBall"));

  // reloadFromFile round-trip.
  ASSERT_TRUE(bt.reloadFromFile(defaultXmlPath(), &err)) << err;
  EXPECT_EQ(bt.reloadCount(), 2u);
}

TEST(SoccerBTReload, InvalidXmlRejectedAndActiveTreePreserved)
{
  SoccerBehaviorTree bt(defaultXmlPath());
  Observation obs;
  obs.now = 0.0;
  obs.robot_mode = "stand";
  bt.tick(obs);
  const auto before = nlohmann::json::parse(bt.exportTreeSnapshotJson());
  const std::string good = readDefaultXml();

  const std::vector<std::pair<std::string, std::string>> bad_cases = {
    {"malformed", "<root BTCPP_format=\"4\"><BehaviorTree ID=\"X\"><Sequence>"},
    {"empty", ""},
    {"unknown_node", replaceOnce(good, "<CanDribble/>", "<NoSuchNodeXyz/>")},
    {"safety_removed",
     cutBetween(good, "<ReactiveSequence name=\"SafetyBodyGuard\">", "</ReactiveSequence>")},
    {"safety_renamed",
     replaceOnce(good, "name=\"SafetyBodyGuard\"", "name=\"SomethingElse\"")},
    {"estop_unbound", replaceOnce(good, "estop=\"{estop}\"", "estop=\"false\"")},
    {"root_not_reactive",
     replaceOnce(replaceOnce(good, "<ReactiveFallback name=\"RootPriority\">",
                             "<Fallback name=\"RootPriority\">"),
                 "</ReactiveFallback>\n  </BehaviorTree>", "</Fallback>\n  </BehaviorTree>")},
  };

  for (const auto& [label, xml] : bad_cases) {
    std::string err;
    EXPECT_FALSE(bt.reloadFromXmlText(xml, &err)) << label;
    EXPECT_FALSE(err.empty()) << label;
    EXPECT_EQ(bt.reloadCount(), 0u) << label;
  }
  std::string err;
  EXPECT_FALSE(bt.reloadFromFile("/nonexistent/path/tree.xml", &err));
  EXPECT_NE(err.find("cannot open"), std::string::npos);

  // Active tree untouched: same node names/uids, still ticks, safety still preempts.
  const auto after = nlohmann::json::parse(bt.exportTreeSnapshotJson());
  ASSERT_EQ(after["nodes"].size(), before["nodes"].size());
  for (std::size_t i = 0; i < before["nodes"].size(); ++i) {
    EXPECT_EQ(after["nodes"][i]["uid"], before["nodes"][i]["uid"]);
    EXPECT_EQ(after["nodes"][i]["name"], before["nodes"][i]["name"]);
  }
  obs.now = 0.1;
  obs.robot_mode = "falling";
  const auto intent = bt.tick(obs);
  EXPECT_EQ(intent.high_level_state, "safety");
  EXPECT_EQ(intent.active_node, "HaltAndClearMemory");
}

}  // namespace
}  // namespace humanoid_task_bt
