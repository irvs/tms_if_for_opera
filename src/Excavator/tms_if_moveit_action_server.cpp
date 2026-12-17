#include <memory>
#include <atomic>
#include <string>
#include <vector>
#include <map>
#include <mutex>
#include <thread>
#include <algorithm>
#include <cmath>
#include <limits>
#include <functional>
#include <cstdio>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tms_if_for_opera/common/communication_monitor.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"

#include "moveit_msgs/msg/move_it_error_codes.hpp"

#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include "moveit/planning_scene_monitor/planning_scene_monitor.h"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "moveit/robot_model/robot_model.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit/trajectory_processing/time_optimal_trajectory_generation.h"

#include "tms_msg_rp/action/tms_rp_excavator.hpp"
#include "tms_msg_rp/srv/tms_rp_excavator_param_get.hpp"
#include "tms_msg_rp/srv/tms_rp_excavator_param_set.hpp"
#include <unordered_map>

#include <tf2_eigen/tf2_eigen.hpp>

using TmsRpExcavator = tms_msg_rp::action::TmsRpExcavator;
using GoalHandleTms = rclcpp_action::ServerGoalHandle<TmsRpExcavator>;
using TmsRpExcavatorParamGet = tms_msg_rp::srv::TmsRpExcavatorParamGet;
using TmsRpExcavatorParamSet = tms_msg_rp::srv::TmsRpExcavatorParamSet;

class TmsIfMoveItActionServer : public rclcpp::Node
{
public:
  explicit TmsIfMoveItActionServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
  : Node("tms_if_moveit_action_server", options)
  {
    // パラメータの取得
    if (!this->has_parameter("planning_group")) {
      this->declare_parameter<std::string>("planning_group", "manipulator");
    }
    this->get_parameter("planning_group", planning_group_);
    RCLCPP_INFO(this->get_logger(), "Planning group: %s", planning_group_.c_str());

    // swing の移動量チェック
    //   プラン中に swing_joint が動く幅（最大−最小）が max_swing_range_deg を超えたら、そのプランを棄却する。
    //   近回りのプランなら 180 度を超えないため、逆回り（ほぼ 1 周）のプランを弾ける。
    //   max_swing_range_deg <= 0 でチェック無効。
    this->declare_parameter<std::string>("swing_joint_name", "swing_joint");
    this->declare_parameter<double>("max_swing_range_deg", 180.0);
    this->declare_parameter<int>("max_replan_attempts", 3);
    this->get_parameter("swing_joint_name", swing_joint_name_);
    this->get_parameter("max_swing_range_deg", max_swing_range_deg_);
    this->get_parameter("max_replan_attempts", max_replan_attempts_);
    RCLCPP_INFO(this->get_logger(), "Swing range check: joint=%s, max=%.1f deg, max_replan_attempts=%d%s",
                swing_joint_name_.c_str(), max_swing_range_deg_, max_replan_attempts_,
                max_swing_range_deg_ > 0.0 ? "" : " (disabled)");

    // MoveGroupInterface用の専用ノードを作成
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    
    // 現在のノードのすべてのパラメータを取得して専用ノードに引き継ぐ
    auto param_names = this->list_parameters({}, 0).names;
    for (const auto& param_name : param_names)
    {
      rclcpp::Parameter param = this->get_parameter(param_name);
      node_options.append_parameter_override(param_name, param.get_parameter_value());
    }
    
    // 専用ノードを作成（ネームスペースを保持）
    std::string node_namespace = this->get_namespace();
    move_group_node_ = rclcpp::Node::make_shared(
      std::string(this->get_name()) + "_move_group", 
      node_namespace,
      node_options
    );
    
    // Robot状態監視のため、専用のExecutorでスピン（detachで常駐）
    // executor_.add_node(move_group_node_);
    // std::thread([this]() { 
    //   RCLCPP_INFO(this->get_logger(), "MoveGroup executor thread started");
    //   executor_.spin(); 
    // }).detach();
    
    RCLCPP_INFO(get_logger(), "MoveGroup node created: %s", move_group_node_->get_name());
    
    // MoveGroupInterfaceを一度だけ初期化
    RCLCPP_INFO(get_logger(), "Creating MoveGroupInterface with planning_group: %s", planning_group_.c_str());
    move_group_options_ = std::make_shared<moveit::planning_interface::MoveGroupInterface::Options>(
        planning_group_, "robot_description", node_namespace);
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        move_group_node_, *move_group_options_);

    try {
      planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
          move_group_node_, "robot_description");
      planning_scene_monitor_->startStateMonitor("/zx200/joint_states", "/zx200/collision_object");
      planning_scene_monitor_->startSceneMonitor();
      RCLCPP_INFO(get_logger(), "PlanningSceneMonitor started: state=true, scene=true");
      
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (!planning_scene_monitor_->requestPlanningSceneState()) {
        RCLCPP_WARN(get_logger(), "Failed to request planning scene state from service; trying local copy");
      } else {
        RCLCPP_INFO(get_logger(), "Successfully requested planning scene state");
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "PlanningSceneMonitor initialization failed: %s", e.what());
      planning_scene_monitor_.reset();
    }
    
    RCLCPP_INFO(get_logger(), "MoveGroupInterface created successfully");

    communication_monitor_ = std::make_shared<CommunicationMonitor>(this);
    communication_monitor_->set_disconnect_callback([this]() {
      communication_lost_.store(true);
      RCLCPP_ERROR(get_logger(), "Robot communication lost; stopping MoveIt execution");
      if (move_group_) {
        move_group_->stop();
      }
    });
    
    action_server_ = rclcpp_action::create_server<TmsRpExcavator>(
      this,
      "tms_rp_excavator",
      std::bind(&TmsIfMoveItActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TmsIfMoveItActionServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&TmsIfMoveItActionServer::handle_accepted, this, std::placeholders::_1)
    );

    // サービスサーバーの作成
    param_get_service_ = this->create_service<TmsRpExcavatorParamGet>(
      "tms_rp_excavator_param_get",
      std::bind(&TmsIfMoveItActionServer::handle_param_get, this, std::placeholders::_1, std::placeholders::_2)
    );
    
    param_set_service_ = this->create_service<TmsRpExcavatorParamSet>(
      "tms_rp_excavator_param_set",
      std::bind(&TmsIfMoveItActionServer::handle_param_set, this, std::placeholders::_1, std::placeholders::_2)
    );

    apply_planning_scene_server_ = this->create_service<moveit_msgs::srv::ApplyPlanningScene>(
      "tms_rp_excavator_apply_planning_scene",
      std::bind(&TmsIfMoveItActionServer::handle_apply_planning_scene, this, std::placeholders::_1, std::placeholders::_2)
    );

    RCLCPP_INFO(get_logger(), "Action server ready.");
    RCLCPP_INFO(get_logger(), "Services ready: tms_rp_excavator_param_get, tms_rp_excavator_param_set");
  }
  
  ~TmsIfMoveItActionServer()
  {
    executor_.cancel();
  }

  rclcpp::Node::SharedPtr get_move_group_node() const { return move_group_node_; }
  std::mutex move_group_mtx_;
  std::atomic<bool> executing_{false};

private:
  rclcpp_action::Server<TmsRpExcavator>::SharedPtr action_server_;
  std::shared_ptr<CommunicationMonitor> communication_monitor_;
  std::atomic<bool> communication_lost_{false};
  
  // MoveGroupInterface用の専用ノードとExecutor
  rclcpp::Node::SharedPtr move_group_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  
  // MoveGroupInterfaceをメンバー変数として保持
  std::string planning_group_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface::Options> move_group_options_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;

  // MoveGroupの設定値を保存（Getterがないため）
  double current_max_velocity_scaling_factor_{1.0};
  double current_max_acceleration_scaling_factor_{1.0};
  int current_num_planning_attempts_{10};
  std::string current_planner_id_;
  std::string current_planning_pipeline_id_;

  // swing の移動量チェック
  std::string swing_joint_name_{"swing_joint"};
  double max_swing_range_deg_{180.0};
  int max_replan_attempts_{3};

  enum class PlanCheckResult { OK, PLAN_FAILED, SWING_REJECTED, CANCELED };

  // サービスサーバー
  rclcpp::Service<TmsRpExcavatorParamGet>::SharedPtr param_get_service_;
  rclcpp::Service<TmsRpExcavatorParamSet>::SharedPtr param_set_service_;
  rclcpp::Service<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_planning_scene_server_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const TmsRpExcavator::Goal> goal)
  {
    if (!communication_monitor_->is_connected()) {
      RCLCPP_WARN(get_logger(), "Robot communication unavailable; rejecting MoveIt goal");
      return rclcpp_action::GoalResponse::REJECT;
    }
    RCLCPP_INFO(get_logger(), "=== Received Goal ===");
    RCLCPP_INFO(get_logger(), "  Command: %d", goal->command);
    RCLCPP_INFO(get_logger(), "  Planning group: %s", goal->planning_group.c_str());
    
    if (goal->planning_group.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected: planning_group is empty.");
      return rclcpp_action::GoalResponse::REJECT;
    }
    
    RCLCPP_INFO(get_logger(), "Goal ACCEPTED");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleTms> /*goal_handle*/)
  {
    RCLCPP_INFO(get_logger(), "Cancel request received");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleTms> goal_handle)
  {
    communication_lost_.store(!communication_monitor_->is_connected());
    RCLCPP_INFO(get_logger(), "Goal accepted, starting execution thread");
    std::thread{std::bind(&TmsIfMoveItActionServer::execute, this, std::placeholders::_1), goal_handle}.detach();
  }

  // -------- main execute --------

  void execute(const std::shared_ptr<GoalHandleTms> goal_handle)
  {

    executing_ = true;
    // execute() は途中の return が多いため、どの経路で抜けても executing_ を必ず戻す
    struct ExecutingGuard {
      std::atomic<bool>& flag;
      ~ExecutingGuard() { flag = false; }
    } executing_guard{executing_};

    std::lock_guard<std::mutex> lk(move_group_mtx_);
    RCLCPP_INFO(get_logger(), ">>> Execute thread started");
    
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<TmsRpExcavator::Result>();
    auto feedback = std::make_shared<TmsRpExcavator::Feedback>();

    auto publish_fb = [&](const std::string& st, float prog){
      RCLCPP_INFO(get_logger(), "Feedback: %s (%.1f%%)", st.c_str(), prog * 100.0f);
      feedback->state = st;
      feedback->progress = prog;
      goal_handle->publish_feedback(feedback);
    };

    auto finish = [&](bool ok, int32_t err_code, const std::string& msg){
      std::string final_message = msg;
      if (communication_lost_.load()) {
        ok = false;
        err_code = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
        final_message = "Robot communication lost.";
      }
      RCLCPP_INFO(get_logger(), "Finish: success=%d, error_code=%d, msg=%s", ok, err_code, final_message.c_str());
      result->success = ok;
      result->moveit_error_code = err_code;
      result->message = final_message;
      if (ok) goal_handle->succeed(result);
      else goal_handle->abort(result);
    };

    auto cancel_if_needed = [&]()->bool{
      if (communication_lost_.load()) {
        RCLCPP_ERROR(get_logger(), "Aborting MoveIt goal because robot-state topic timed out");
        move_group_->stop();
        result->success = false;
        result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
        result->message = "Robot communication lost.";
        if (goal_handle->is_active()) goal_handle->abort(result);
        return true;
      }
      if (goal_handle->is_canceling()) {
        RCLCPP_WARN(get_logger(), "Goal is being canceled");
        move_group_->stop();
        result->success = false;
        result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
        result->message = "Canceled.";
        goal_handle->canceled(result);
        return true;
      }
      return false;
    };

    publish_fb("received", 0.05f);

    // 前回のゴールで設定された制約をクリア
    move_group_->clearPathConstraints();
    RCLCPP_INFO(get_logger(), "Cleared previous path constraints");

    // Apply path constraints if provided
    if (!goal->constraints.name.empty() || 
        !goal->constraints.joint_constraints.empty() ||
        !goal->constraints.position_constraints.empty() ||
        !goal->constraints.orientation_constraints.empty() ||
        !goal->constraints.visibility_constraints.empty()) {
      RCLCPP_INFO(get_logger(), "Applying path constraints");
      move_group_->setPathConstraints(goal->constraints);
    }

    if (cancel_if_needed()) return;

    // ---- CMD_EXECUTE_PLAN ----
    if (goal->command == TmsRpExcavator::Goal::CMD_EXECUTE_PLAN) {
      publish_fb("executing_plan", 0.3f);

      if (goal->plan.joint_trajectory.points.empty()) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE, "No plan provided.");
        return;
      }

      RCLCPP_INFO(get_logger(), "Executing plan with %zu waypoints", 
                  goal->plan.joint_trajectory.points.size());

      publish_fb("executing_trajectory", 0.7f);

      moveit::planning_interface::MoveGroupInterface::Plan final_plan;
      final_plan.trajectory_ = goal->plan;

      // execute() は軌道が終わるまで戻らないため、その間のキャンセル要求は別スレッドで監視する。
      // 軌道の開始直前に送った stop() は無視されることがあるので、execute() が戻るまで送り続ける。
      std::atomic<bool> execution_finished{false};
      std::thread cancel_watcher([&]() {
        while (!execution_finished.load()) {
          if (goal_handle->is_canceling()) {
            RCLCPP_WARN(get_logger(), "Cancel requested during execution; stopping MoveIt execution");
            move_group_->stop();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
          }
        }
      });

      auto exec_res = move_group_->execute(final_plan);

      execution_finished.store(true);
      cancel_watcher.join();

      // キャンセルまたは通信途絶で止めた場合は、ここでゴールを終了する
      if (cancel_if_needed()) return;

      if (exec_res != moveit::core::MoveItErrorCode::SUCCESS) {
        finish(false, exec_res.val, "Execute trajectory failed.");
        return;
      }

      publish_fb("execution_complete", 0.95f);
      finish(true, moveit_msgs::msg::MoveItErrorCodes::SUCCESS, 
             "Successfully executed trajectory.");
      return;
    }

    // ---- CMD_PLAN_TO_POSE ----
    if (goal->command == TmsRpExcavator::Goal::CMD_PLAN_TO_POSE)
    {
      publish_fb("setting_pose_target", 0.25f);

      // Set start state from previous trajectory if provided
      if (const auto* prev = pickPrevTrajectory(goal->previous_pose)) {
        if (!setStartStateFromPrevRobotTrajectory(*prev, *move_group_, planning_group_, get_logger())) {
          finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE, "Failed to set start state from previous trajectory.");
          return;
        }
      } else {
        move_group_->setStartStateToCurrentState();
      }

      move_group_->setPoseTarget(goal->pose);

      if (cancel_if_needed()) return;

      publish_fb("planning", 0.50f);

      moveit::planning_interface::MoveGroupInterface::Plan plan;
      moveit::core::MoveItErrorCode plan_res;
      const auto check = planWithSwingCheck(plan, plan_res, cancel_if_needed);
      if (check == PlanCheckResult::CANCELED) return;
      if (check == PlanCheckResult::PLAN_FAILED) {
        finish(false, plan_res.val, "Planning to pose failed.");
        return;
      }
      if (check == PlanCheckResult::SWING_REJECTED) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED,
               "Planning to pose failed: swing range exceeded the limit.");
        return;
      }

      // Store plan in result
      result->plan = plan.trajectory_;
      
      publish_fb("plan_complete", 0.95f);
      finish(true, moveit_msgs::msg::MoveItErrorCodes::SUCCESS, "Planned successfully.");
      return;
    }

    // ---- CMD_CHECK_POSE_COLLISION ----
    if (goal->command == TmsRpExcavator::Goal::CMD_CHECK_POSE_COLLISION)
    {
      publish_fb("checking_pose_collision", 0.25f);

      if (!planning_scene_monitor_) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "PlanningSceneMonitor is not available.");
        return;
      }

      auto current_state = move_group_->getCurrentState();
      if (!current_state) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "Failed to get current robot state.");
        return;
      }

      moveit::core::RobotState test_state(*current_state);
      test_state.update();

      if (const auto* prev = pickPrevTrajectory(goal->previous_pose)) {
        if (!setStateFromPrevRobotTrajectory(*prev, test_state, planning_group_, get_logger())) {
          finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
                 "Failed to set test state from previous trajectory.");
          return;
        }
      }

      const moveit::core::JointModelGroup* jmg = test_state.getJointModelGroup(planning_group_);
      if (!jmg) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "JointModelGroup not found for planning_group: " + planning_group_);
        return;
      }

      const bool has_joint_values = !goal->joint_values.joint_names.empty() && 
                                    (goal->joint_values.joint_names.size() == goal->joint_values.joint_values.size());

      std::string ik_tip = "";
      if (!has_joint_values) {
        const std::string default_ik_tip = move_group_->getEndEffectorLink();
        const std::string fallback_ik_tip = "bucket_link";
        ik_tip = default_ik_tip;
        bool ik_available = jmg->canSetStateFromIK(ik_tip);
        if (!ik_available && ik_tip != fallback_ik_tip) {
          RCLCPP_WARN(get_logger(), "IK solver not available for tip '%s'; trying fallback tip '%s'", ik_tip.c_str(), fallback_ik_tip.c_str());
          if (jmg->canSetStateFromIK(fallback_ik_tip)) {
            ik_tip = fallback_ik_tip;
            ik_available = true;
          }
        }

        if (!ik_available) {
          finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
                 "No IK solver instantiated for group '" + planning_group_ + "' tip '" + ik_tip + "'.");
          return;
        }
      }

      if (cancel_if_needed()) return;

      publish_fb("checking_collision", 0.50f);

      planning_scene_monitor::LockedPlanningSceneRO locked_scene(planning_scene_monitor_);
      if (!locked_scene) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "Failed to access current planning scene.");
        return;
      }

      if (has_joint_values) {
        RCLCPP_INFO(get_logger(), "Checking collision for joint values (%zu joints)", goal->joint_values.joint_names.size());
      } else {
        RCLCPP_INFO(get_logger(), "Checking collision for pose: [%.3f, %.3f, %.3f]",
                     goal->pose.position.x, goal->pose.position.y, goal->pose.position.z);
      }

      const int max_attempts = 1;
      bool collision_free_found = false;

      // 障害物干渉チェックを実行
      for (int attempt = 1; attempt <= max_attempts; attempt++) {
        if (const auto* prev = pickPrevTrajectory(goal->previous_pose)) {
          setStateFromPrevRobotTrajectory(*prev, test_state, planning_group_, get_logger());
        } else {
          test_state = *current_state;
        }

        if (has_joint_values) {
          for (size_t i = 0; i < goal->joint_values.joint_names.size(); ++i) {
            test_state.setVariablePosition(goal->joint_values.joint_names[i], goal->joint_values.joint_values[i]);
          }
          if (!test_state.satisfiesBounds(jmg)) {
            RCLCPP_DEBUG(get_logger(), "Joint values out of bounds on attempt %d", attempt);
            continue;
          }
        } else {
          const double ik_timeout = 0.05; // 50ms timeout for fast IK failure detection
          if (!test_state.setFromIK(jmg, goal->pose, ik_tip, ik_timeout)) {
            RCLCPP_DEBUG(get_logger(), "IK failed on attempt %d/%d", attempt, max_attempts);
            continue;
          }
        }
        test_state.update();

        collision_detection::CollisionRequest collision_request;
        collision_request.group_name = planning_group_;
        collision_request.contacts = true;
        collision_request.max_contacts = 10;
        collision_detection::CollisionResult collision_result;

        locked_scene->checkCollision(collision_request, collision_result, test_state);

        if (!collision_result.collision) {
          collision_free_found = true;
          RCLCPP_INFO(get_logger(), "Target state is collision-free (passed on attempt %d/%d)",
                      attempt, max_attempts);
          break;
        } else {
          RCLCPP_WARN(get_logger(), "Target state collision check attempt %d/%d failed (contacts: %zu)",
                      attempt, max_attempts, collision_result.contacts.size());
          for (const auto& contact : collision_result.contacts) {
            RCLCPP_WARN(get_logger(), "  Attempt %d contact: '%s' and '%s'",
                        attempt, contact.first.first.c_str(), contact.first.second.c_str());
          }
        }
      }

      if (!collision_free_found) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "Target state is colliding in current planning scene.");
        return;
      }

      // IKで得られた関節角をresult->planに格納して返す
      {
        const auto& joint_names = jmg->getActiveJointModelNames();
        std::vector<double> joint_positions;
        test_state.copyJointGroupPositions(jmg, joint_positions);

        trajectory_msgs::msg::JointTrajectoryPoint ik_point;
        ik_point.positions = joint_positions;
        ik_point.time_from_start = rclcpp::Duration::from_seconds(0.0);

        trajectory_msgs::msg::JointTrajectory ik_traj;
        ik_traj.joint_names = joint_names;
        ik_traj.points.push_back(ik_point);

        result->plan.joint_trajectory = ik_traj;

        RCLCPP_INFO(get_logger(), "IK joint angles packed into result->plan (%zu joints):", joint_names.size());
        for (size_t i = 0; i < joint_names.size(); ++i) {
          RCLCPP_INFO(get_logger(), "  %s: %.4f rad", joint_names[i].c_str(), joint_positions[i]);
        }
      }

      publish_fb("pose_check_complete", 0.95f);
      finish(true, moveit_msgs::msg::MoveItErrorCodes::SUCCESS,
             "Target pose is collision-free in current planning scene.");
      return;
    }

    // ---- CMD_PLAN_TO_JOINTS ----
    if (goal->command == TmsRpExcavator::Goal::CMD_PLAN_TO_JOINTS)
    {
      publish_fb("setting_joint_target", 0.25f);

      // Set start state from previous trajectory if provided
      if (const auto* prev = pickPrevTrajectory(goal->previous_pose)) {
        if (!setStartStateFromPrevRobotTrajectory(*prev, *move_group_, planning_group_, get_logger())) {
          finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE, "Failed to set start state from previous trajectory.");
          return;
        }
      } else {
        move_group_->setStartStateToCurrentState();
      }

      // Validate joint values
      const auto& jv = goal->joint_values;
      if (jv.joint_names.size() != jv.joint_values.size() || jv.joint_names.empty()) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "joint_names and joint_values mismatch/empty.");
        return;
      }

      // Build joint target map
      std::map<std::string, double> joint_map;
      for (size_t i = 0; i < jv.joint_names.size(); ++i) {
        joint_map[jv.joint_names[i]] = jv.joint_values[i];
      }

      // Fill in missing joints with current values
      auto current_state = move_group_->getCurrentState();
      const auto* jmg = current_state->getJointModelGroup(planning_group_);
      if (!jmg) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "JointModelGroup not found for planning_group: " + planning_group_);
        return;
      }

      const auto& active_names = jmg->getActiveJointModelNames();
      std::vector<double> curr_positions;
      current_state->copyJointGroupPositions(jmg, curr_positions);

      if (active_names.size() != curr_positions.size()) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "Active joint names and positions size mismatch.");
        return;
      }

      for (size_t i = 0; i < active_names.size(); ++i) {
        if (joint_map.find(active_names[i]) == joint_map.end()) {
          joint_map[active_names[i]] = curr_positions[i];
        }
      }

      move_group_->setJointValueTarget(joint_map);

      if (cancel_if_needed()) return;

      publish_fb("planning", 0.50f);

      moveit::planning_interface::MoveGroupInterface::Plan plan;
      moveit::core::MoveItErrorCode plan_res;
      const auto check = planWithSwingCheck(plan, plan_res, cancel_if_needed);
      if (check == PlanCheckResult::CANCELED) return;
      if (check == PlanCheckResult::PLAN_FAILED) {
        finish(false, plan_res.val, "Planning to joints failed.");
        return;
      }
      if (check == PlanCheckResult::SWING_REJECTED) {
        finish(false, moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED,
               "Planning to joints failed: swing range exceeded the limit.");
        return;
      }

      // Store plan in result
      result->plan = plan.trajectory_;
      
      publish_fb("plan_complete", 0.95f);
      finish(true, moveit_msgs::msg::MoveItErrorCodes::SUCCESS, "Planned successfully.");
      return;
    }

    // ---- CMD_PLAN_CARTESIAN_PATH ----
    if (goal->command == TmsRpExcavator::Goal::CMD_PLAN_CARTESIAN_PATH)
    {
      publish_fb("setting_cartesian_path", 0.25f);

      // Set start state from previous trajectory if provided
      if (const auto* prev = pickPrevTrajectory(goal->previous_pose)) {
        if (!setStartStateFromPrevRobotTrajectory(*prev, *move_group_, planning_group_, get_logger())) {
          finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE, "Failed to set start state from previous trajectory.");
          return;
        }
      } else {
        move_group_->setStartStateToCurrentState();
      }

      move_group_->setPoseTarget(goal->pose);

      if (cancel_if_needed()) return;

      publish_fb("planning", 0.50f);

      std::vector<geometry_msgs::msg::Pose> waypoints;
      geometry_msgs::msg::Pose start_pose;

      //開始位置を取得
      auto state = move_group_->getCurrentState();
      
      if (!goal->previous_pose.empty()){
        const auto& traj = goal->previous_pose.back().joint_trajectory;
        const auto& last_pt = traj.points.back();
        const auto* jmg = state->getJointModelGroup(planning_group_);

        std::unordered_map<std::string,double> joint_map;

        for(size_t i=0;i<traj.joint_names.size();++i){
          joint_map[traj.joint_names[i]] = last_pt.positions[i];
        }

        std::vector<double> group_positions;

        for(const auto& name : jmg->getActiveJointModelNames()){
          group_positions.push_back(joint_map.at(name));
        }

        state->setJointGroupPositions(jmg, group_positions);
        state->update();
      }

      const auto& tf = state->getGlobalLinkTransform(move_group_->getEndEffectorLink());

      tf2::convert(tf,start_pose);
      

      //waypointを設定
      waypoints.push_back(start_pose);
      waypoints.push_back(goal->pose);

      moveit_msgs::msg::RobotTrajectory trajectory;

      //経路を作成
      double fraction =move_group_->computeCartesianPath(waypoints, 0.01, 0.0, trajectory);
      
      if (fraction < 0.95){
        finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE,
               "Cartesian path planning fraction is below 0.95.");
        return;
      }

      // computeCartesianPath は決定的なので、再プランせずチェックのみ行う
      {
        std::string reason;
        if (!checkSwingRange(trajectory, reason)) {
          RCLCPP_ERROR(get_logger(), "Rejected cartesian path: %s", reason.c_str());
          finish(false, moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED,
                 "Cartesian path planning failed: swing range exceeded the limit.");
          return;
        }
      }

      //速度、加速度の情報を追加
      // robot_trajectory::RobotTrajectory rt(move_group_->getRobotModel(), planning_group_);
      // rt.setRobotTrajectoryMsg(*state, trajectory);

      // trajectory_processing::TimeOptimalTrajectoryGeneration totg;
      // totg.computeTimeStamps(rt, current_max_velocity_scaling_factor_, current_max_acceleration_scaling_factor_);

      // rt.getRobotTrajectoryMsg(trajectory);

      // Store plan in result
      result->plan = trajectory;
      
      publish_fb("plan_complete", 0.95f);
      finish(true, moveit_msgs::msg::MoveItErrorCodes::SUCCESS, "Planned successfully.");
      return;
    }

    // Unknown command
    finish(false, moveit_msgs::msg::MoveItErrorCodes::FAILURE, "Unknown command.");
  }

  // -------- Service Handlers --------

  void handle_param_get(
    const std::shared_ptr<TmsRpExcavatorParamGet::Request> request,
    std::shared_ptr<TmsRpExcavatorParamGet::Response> response)
  {
    RCLCPP_INFO(get_logger(), "TmsRpExcavatorParamGet service called");

    try {
      if (request->get_joint_limits) {
        const moveit::core::RobotModelConstPtr& robot_model = move_group_->getRobotModel();
        const moveit::core::JointModelGroup* joint_model_group = 
            robot_model->getJointModelGroup(planning_group_);

        if (!joint_model_group) {
          response->success = false;
          response->message = "Failed to get joint model group: " + planning_group_;
          RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
          return;
        }

        const std::vector<std::string>& joint_names = joint_model_group->getActiveJointModelNames();
        response->joint_names = joint_names;

        for (const auto& joint_name : joint_names) {
          const moveit::core::JointModel* joint_model = robot_model->getJointModel(joint_name);
          if (!joint_model) continue;

          const moveit::core::JointModel::Bounds& bounds = joint_model->getVariableBounds();
          
          if (!bounds.empty()) {
            response->min_positions.push_back(bounds[0].min_position_);
            response->max_positions.push_back(bounds[0].max_position_);
            response->max_velocities.push_back(bounds[0].max_velocity_);
            response->max_accelerations.push_back(bounds[0].max_acceleration_);
          }
        }

        RCLCPP_INFO(get_logger(), "Retrieved joint limits for %zu joints", joint_names.size());
      }
      
      if (request->get_current_state) {
        auto state = move_group_->getCurrentState();
        if (!state) {
          response->success = false;
          response->message = "Failed to get current robot state";
          RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
          return;
        }
        sensor_msgs::msg::JointState js;
        js.header.stamp = this->now();
        js.name = move_group_->getJointNames();
        state->copyJointGroupPositions(
            state->getJointModelGroup(planning_group_),
            js.position);
        response->joint_states = js;

        geometry_msgs::msg::PoseStamped current_pose_stamped = move_group_->getCurrentPose();
        response->current_ee_pose = current_pose_stamped.pose;

        RCLCPP_INFO(get_logger(), "Retrieved current state: pose=[%.3f, %.3f, %.3f], %zu joints",
                    response->current_ee_pose.position.x,
                    response->current_ee_pose.position.y,
                    response->current_ee_pose.position.z,
                    response->joint_states.name.size());
      }
      
      if (request->get_configuration) {
        response->goal_position_tolerance = move_group_->getGoalPositionTolerance();
        response->goal_orientation_tolerance = move_group_->getGoalOrientationTolerance();
        response->goal_joint_tolerance = move_group_->getGoalJointTolerance();
        response->max_velocity_scaling_factor = current_max_velocity_scaling_factor_;
        response->max_acceleration_scaling_factor = current_max_acceleration_scaling_factor_;
        response->planning_time = move_group_->getPlanningTime();
        response->num_planning_attempts = current_num_planning_attempts_;
        response->planner_id = current_planner_id_;
        response->planning_pipeline_id = current_planning_pipeline_id_;

        RCLCPP_INFO(get_logger(), "Retrieved configuration: vel_scale=%.2f, acc_scale=%.2f, planner=%s, pipeline=%s",
                    response->max_velocity_scaling_factor,
                    response->max_acceleration_scaling_factor,
                    response->planner_id.c_str(),
                    response->planning_pipeline_id.c_str());
      }

      response->success = true;
      response->message = "Successfully retrieved MoveGroup info";
      RCLCPP_INFO(get_logger(), "%s", response->message.c_str());

    } catch (const std::exception& e) {
      response->success = false;
      response->message = std::string("Exception: ") + e.what();
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
  }

  void handle_param_set(
    const std::shared_ptr<TmsRpExcavatorParamSet::Request> request,
    std::shared_ptr<TmsRpExcavatorParamSet::Response> response)
  {
    RCLCPP_INFO(get_logger(), "TmsRpExcavatorParamSet service called");

    try {
      if (request->goal_position_tolerance >= 0.0 && !std::isnan(request->goal_position_tolerance)) {
        move_group_->setGoalPositionTolerance(request->goal_position_tolerance);
        RCLCPP_INFO(get_logger(), "Set goal position tolerance: %.4f", request->goal_position_tolerance);
      }

      if (request->goal_orientation_tolerance >= 0.0 && !std::isnan(request->goal_orientation_tolerance)) {
        move_group_->setGoalOrientationTolerance(request->goal_orientation_tolerance);
        RCLCPP_INFO(get_logger(), "Set goal orientation tolerance: %.4f", request->goal_orientation_tolerance);
      }

      if (request->goal_joint_tolerance >= 0.0 && !std::isnan(request->goal_joint_tolerance)) {
        move_group_->setGoalJointTolerance(request->goal_joint_tolerance);
        RCLCPP_INFO(get_logger(), "Set goal joint tolerance: %.4f", request->goal_joint_tolerance);
      }

      if (request->max_velocity_scaling_factor >= 0.0 && request->max_velocity_scaling_factor <= 1.0 &&
          !std::isnan(request->max_velocity_scaling_factor)) {
        move_group_->setMaxVelocityScalingFactor(request->max_velocity_scaling_factor);
        current_max_velocity_scaling_factor_ = request->max_velocity_scaling_factor;
        RCLCPP_INFO(get_logger(), "Set max velocity scaling factor: %.4f", request->max_velocity_scaling_factor);
      }

      if (request->max_acceleration_scaling_factor >= 0.0 && request->max_acceleration_scaling_factor <= 1.0 &&
          !std::isnan(request->max_acceleration_scaling_factor)) {
        move_group_->setMaxAccelerationScalingFactor(request->max_acceleration_scaling_factor);
        current_max_acceleration_scaling_factor_ = request->max_acceleration_scaling_factor;
        RCLCPP_INFO(get_logger(), "Set max acceleration scaling factor: %.4f", request->max_acceleration_scaling_factor);
      }

      if (request->planning_time > 0.0 && !std::isnan(request->planning_time)) {
        move_group_->setPlanningTime(request->planning_time);
        RCLCPP_INFO(get_logger(), "Set planning time: %.2f sec", request->planning_time);
      }

      if (request->num_planning_attempts > 0) {
        move_group_->setNumPlanningAttempts(request->num_planning_attempts);
        current_num_planning_attempts_ = request->num_planning_attempts;
        RCLCPP_INFO(get_logger(), "Set num planning attempts: %d", request->num_planning_attempts);
      }

      move_group_->allowReplanning(request->allow_replanning);
      RCLCPP_INFO(get_logger(), "Set allow replanning: %s", request->allow_replanning ? "true" : "false");

      if (!request->planning_pipeline_id.empty()) {
        move_group_->setPlanningPipelineId(request->planning_pipeline_id);
        current_planning_pipeline_id_ = request->planning_pipeline_id;
        RCLCPP_INFO(get_logger(), "Set planning pipeline ID: %s", request->planning_pipeline_id.c_str());
      }

      if (!request->planner_id.empty()) {
        move_group_->setPlannerId(request->planner_id);
        current_planner_id_ = request->planner_id;
        RCLCPP_INFO(get_logger(), "Set planner ID: %s", request->planner_id.c_str());
      }

      // 現在の設定値をレスポンスに返す
      response->goal_position_tolerance = move_group_->getGoalPositionTolerance();
      response->goal_orientation_tolerance = move_group_->getGoalOrientationTolerance();
      response->goal_joint_tolerance = move_group_->getGoalJointTolerance();
      response->max_velocity_scaling_factor = current_max_velocity_scaling_factor_;
      response->max_acceleration_scaling_factor = current_max_acceleration_scaling_factor_;
      response->planning_time = move_group_->getPlanningTime();
      response->num_planning_attempts = current_num_planning_attempts_;
      response->allow_replanning = request->allow_replanning;
      response->planner_id = current_planner_id_;
      response->planning_pipeline_id = current_planning_pipeline_id_;

      response->success = true;
      response->message = "Successfully configured MoveGroup";
      RCLCPP_INFO(get_logger(), "%s", response->message.c_str());

    } catch (const std::exception& e) {
      response->success = false;
      response->message = std::string("Exception: ") + e.what();
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
  }

  // -------- swing の移動量チェック --------

  // 軌道中の swing_joint が動く幅 [rad] を求める。
  // 隣り合う点の差を [-π, π] に直して積算した回転量の、最大値 − 最小値。
  // （値が ±π をまたいで 2π 飛んでも誤検知せず、逆回りで 1 周近く回る軌道は大きな値になる）
  // swing_joint が軌道に含まれない、または点が 2 未満のときは false を返す。
  static bool computeSwingRange(const moveit_msgs::msg::RobotTrajectory& traj,
                                const std::string& joint_name,
                                double& range, double& start, double& end)
  {
    const auto& jt = traj.joint_trajectory;
    const auto it = std::find(jt.joint_names.begin(), jt.joint_names.end(), joint_name);
    if (it == jt.joint_names.end() || jt.points.size() < 2) return false;
    const size_t idx = static_cast<size_t>(std::distance(jt.joint_names.begin(), it));

    double prev = 0.0, cum = 0.0, cum_min = 0.0, cum_max = 0.0;
    bool first = true;
    for (const auto& pt : jt.points) {
      if (idx >= pt.positions.size()) return false;
      const double v = pt.positions[idx];
      if (first) {
        start = v;
        first = false;
      } else {
        cum += std::remainder(v - prev, 2.0 * M_PI);  // [-π, π]
        cum_min = std::min(cum_min, cum);
        cum_max = std::max(cum_max, cum);
      }
      prev = v;
    }
    end = prev;
    range = cum_max - cum_min;
    return true;
  }

  // swing の移動量が上限以内なら true。超えていれば false を返し、reason に理由を入れる。
  bool checkSwingRange(const moveit_msgs::msg::RobotTrajectory& traj, std::string& reason) const
  {
    if (max_swing_range_deg_ <= 0.0) return true;  // チェック無効

    double range, start, end;
    if (!computeSwingRange(traj, swing_joint_name_, range, start, end)) return true;  // swing を含まない

    const double range_deg = range * 180.0 / M_PI;
    if (range_deg <= max_swing_range_deg_) {
      RCLCPP_INFO(get_logger(), "Swing range check OK: %.1f deg (%.1f -> %.1f deg, limit %.1f deg)",
                  range_deg, start * 180.0 / M_PI, end * 180.0 / M_PI, max_swing_range_deg_);
      return true;
    }

    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "swing range %.1f deg exceeds limit %.1f deg (%s: %.1f -> %.1f deg, %zu points)",
                  range_deg, max_swing_range_deg_, swing_joint_name_.c_str(),
                  start * 180.0 / M_PI, end * 180.0 / M_PI, traj.joint_trajectory.points.size());
    reason = buf;
    return false;
  }

  // プランして swing の移動量をチェックする。超えていたら max_replan_attempts 回まで再プランする。
  // CANCELED のときは cancel_if_needed() がゴールを終了済み。
  PlanCheckResult planWithSwingCheck(moveit::planning_interface::MoveGroupInterface::Plan& plan,
                                     moveit::core::MoveItErrorCode& plan_res,
                                     const std::function<bool()>& cancel_if_needed)
  {
    const int total = 1 + std::max(0, max_replan_attempts_);
    for (int attempt = 1; attempt <= total; ++attempt) {
      plan = moveit::planning_interface::MoveGroupInterface::Plan();
      plan_res = move_group_->plan(plan);
      if (cancel_if_needed()) return PlanCheckResult::CANCELED;
      if (plan_res != moveit::core::MoveItErrorCode::SUCCESS) return PlanCheckResult::PLAN_FAILED;

      std::string reason;
      if (checkSwingRange(plan.trajectory_, reason)) return PlanCheckResult::OK;

      RCLCPP_ERROR(get_logger(), "Rejected plan (attempt %d/%d): %s", attempt, total, reason.c_str());
      if (attempt < total) RCLCPP_WARN(get_logger(), "Replanning...");
    }
    RCLCPP_ERROR(get_logger(), "All %d plans exceeded the swing range limit.", total);
    return PlanCheckResult::SWING_REJECTED;
  }

  static bool setStartStateFromPrevRobotTrajectory(
    const moveit_msgs::msg::RobotTrajectory& prev_traj,
    moveit::planning_interface::MoveGroupInterface& mg,
    const std::string& planning_group,
    const rclcpp::Logger& logger)
  {
    const auto& jt = prev_traj.joint_trajectory;
  
    if (jt.joint_names.empty() || jt.points.empty()) {
      RCLCPP_WARN(logger, "prev RobotTrajectory is empty; fallback to current state.");
      mg.setStartStateToCurrentState();
      return false;
    }
  
    const auto& last_pt = jt.points.back();
    if (last_pt.positions.size() != jt.joint_names.size()) {
      RCLCPP_ERROR(logger,
        "prev_traj last point mismatch: positions=%zu joint_names=%zu",
        last_pt.positions.size(), jt.joint_names.size());
      return false;
    }
  
    const auto robot_model = mg.getRobotModel();
    const auto* jmg = robot_model->getJointModelGroup(planning_group);
    if (!jmg) {
      RCLCPP_ERROR(logger, "JointModelGroup not found: %s", planning_group.c_str());
      return false;
    }
  
    std::unordered_map<std::string, double> name_to_pos;
    name_to_pos.reserve(jt.joint_names.size());
    for (size_t i = 0; i < jt.joint_names.size(); ++i) {
      name_to_pos[jt.joint_names[i]] = last_pt.positions[i];
    }
  
    const auto& active = jmg->getActiveJointModelNames();
    std::vector<double> group_positions;
    group_positions.reserve(active.size());
  
    for (const auto& jn : active) {
      auto it = name_to_pos.find(jn);
      if (it == name_to_pos.end()) {
        RCLCPP_ERROR(logger,
          "prev_traj does not contain required joint '%s' for group '%s'",
          jn.c_str(), planning_group.c_str());
        return false;
      }
      group_positions.push_back(it->second);
    }
  
    moveit::core::RobotState start_state(*mg.getCurrentState());
    start_state.setJointGroupPositions(jmg, group_positions);
    start_state.update();
  
    mg.setStartState(start_state);
    RCLCPP_INFO(logger, "Start state set from prev RobotTrajectory last point.");
    return true;
  }

  static const moveit_msgs::msg::RobotTrajectory* pickPrevTrajectory(
    const std::vector<moveit_msgs::msg::RobotTrajectory>& prev_vec)
  {
    if (prev_vec.empty()) return nullptr;
    const auto& t = prev_vec.back();
    if (t.joint_trajectory.joint_names.empty()) return nullptr;
    if (t.joint_trajectory.points.empty()) return nullptr;
    return &t;
  }

  static bool setStateFromPrevRobotTrajectory(
    const moveit_msgs::msg::RobotTrajectory& prev_traj,
    moveit::core::RobotState& state,
    const std::string& planning_group,
    const rclcpp::Logger& logger)
  {
    const auto& jt = prev_traj.joint_trajectory;
    if (jt.joint_names.empty() || jt.points.empty()) {
      RCLCPP_WARN(logger, "prev RobotTrajectory is empty; fallback to current state.");
      return false;
    }

    const auto& last_pt = jt.points.back();
    if (last_pt.positions.size() != jt.joint_names.size()) {
      RCLCPP_ERROR(logger,
        "prev_traj last point mismatch: positions=%zu joint_names=%zu",
        last_pt.positions.size(), jt.joint_names.size());
      return false;
    }

    const auto* jmg = state.getJointModelGroup(planning_group);
    if (!jmg) {
      RCLCPP_ERROR(logger, "JointModelGroup not found: %s", planning_group.c_str());
      return false;
    }

    std::unordered_map<std::string, double> name_to_pos;
    name_to_pos.reserve(jt.joint_names.size());
    for (size_t i = 0; i < jt.joint_names.size(); ++i) {
      name_to_pos[jt.joint_names[i]] = last_pt.positions[i];
    }

    const auto& active = jmg->getActiveJointModelNames();
    std::vector<double> group_positions;
    group_positions.reserve(active.size());

    for (const auto& jn : active) {
      auto it = name_to_pos.find(jn);
      if (it == name_to_pos.end()) {
        RCLCPP_ERROR(logger,
          "prev_traj does not contain required joint '%s' for group '%s'",
          jn.c_str(), planning_group.c_str());
        return false;
      }
      group_positions.push_back(it->second);
    }

    state.setJointGroupPositions(jmg, group_positions);
    state.update();
    return true;
  }

  void handle_apply_planning_scene(
    const std::shared_ptr<moveit_msgs::srv::ApplyPlanningScene::Request> request,
    std::shared_ptr<moveit_msgs::srv::ApplyPlanningScene::Response> response)
  {

    if (executing_) {
      response->success = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "ApplyPlanningScene rejected: an action is currently executing");
      return;
    }
    std::lock_guard<std::mutex> lk(move_group_mtx_);
    RCLCPP_INFO(get_logger(), "ApplyPlanningScene service called");
    try {
      moveit::planning_interface::PlanningSceneInterface psi;
      psi.applyPlanningScene(request->scene);

      if (planning_scene_monitor_) {
        planning_scene_monitor::LockedPlanningSceneRW scene(planning_scene_monitor_);
        if (scene) {
          scene->usePlanningSceneMsg(request->scene);
          RCLCPP_INFO(get_logger(), "Applied planning scene to local PlanningSceneMonitor");
        }
      }

      response->success = true;
      RCLCPP_INFO(get_logger(), "Applied planning scene successfully");
    } catch (const std::exception& e) {
      response->success = false;
      RCLCPP_ERROR(get_logger(), "Failed to apply planning scene: %s", e.what());
    }
  }
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto server = std::make_shared<TmsIfMoveItActionServer>(options);

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(server);

  // move_group_node_ を getter で取れるようにしておいて、それも add_node
  exec.add_node(server->get_move_group_node());

  exec.spin();
  rclcpp::shutdown();
  return 0;
}
