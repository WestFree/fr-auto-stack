#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "moveit/collision_detection/collision_tools.h"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/robot_state/conversions.h"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "moveit_msgs/srv/get_state_validity.hpp"
#include "moveit_msgs/srv/get_motion_plan.hpp"
#include "ompl/base/ScopedState.h"
#include "ompl/base/SpaceInformation.h"
#include "ompl/base/spaces/RealVectorStateSpace.h"
#include "ompl/geometric/SimpleSetup.h"
#include "ompl/geometric/planners/rrt/RRTConnect.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "srdfdom/model.h"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "urdf_parser/urdf_parser.h"

namespace
{

using ApplyScene = moveit_msgs::srv::ApplyPlanningScene;
using GetScene = moveit_msgs::srv::GetPlanningScene;
using CheckState = moveit_msgs::srv::GetStateValidity;
using GetMotionPlan = moveit_msgs::srv::GetMotionPlan;

// Exposes only the scene services used by the task. It has no motion client.
class BottleScene : public rclcpp::Node
{
public:
  BottleScene() : Node("fr_auto_stack_bottle_scene")
  {
    const auto urdf = urdf::parseURDF(declare_parameter<std::string>("robot_description", ""));
    const auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initString(*urdf, declare_parameter<std::string>(
        "robot_description_semantic", "")))
    {
      throw std::runtime_error("Invalid FR5 URDF or SRDF");
    }
    robot_model_ = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    planning_group_ = declare_parameter<std::string>(
      "planning_group", "fairino5_v6_group");
    planning_group_model_ = robot_model_->getJointModelGroup(planning_group_);
    if (!planning_group_model_) {
      throw std::runtime_error("Unknown planning group: " + planning_group_);
    }
    joint_names_ = planning_group_model_->getVariableNames();
    if (joint_names_.size() != 6) {
      throw std::runtime_error("Planning group must expose six FR5 joints");
    }
    for (const auto & name : joint_names_) {
      const auto & bounds = robot_model_->getVariableBounds(name);
      if (!bounds.position_bounded_) {
        throw std::runtime_error("Planning joint has no position bounds: " + name);
      }
      joint_bounds_.emplace_back(bounds.min_position_, bounds.max_position_);
    }
    ompl_validity_resolution_ = declare_parameter<double>(
      "ompl_state_validity_resolution", 0.002);
    ompl_planner_range_ = declare_parameter<double>("ompl_planner_range", 0.5);
    default_planning_time_s_ = declare_parameter<double>("ompl_planning_time_s", 2.0);
    if (!std::isfinite(ompl_validity_resolution_) ||
        ompl_validity_resolution_ <= 0.0 || ompl_validity_resolution_ >= 1.0 ||
        !std::isfinite(ompl_planner_range_) || ompl_planner_range_ <= 0.0 ||
        !std::isfinite(default_planning_time_s_) || default_planning_time_s_ <= 0.0)
    {
      throw std::runtime_error("Invalid OMPL planner parameters");
    }
    scene_ = std::make_unique<planning_scene::PlanningScene>(robot_model_);
    for (const auto & encoded : declare_parameter<std::vector<std::string>>(
        "allowed_collision_pairs", std::vector<std::string>{})) {
      const auto separator = encoded.find(':');
      if (separator == std::string::npos || separator == 0 ||
          separator + 1 >= encoded.size()) {
        throw std::runtime_error(
          "allowed_collision_pairs 必须形如 link:object");
      }
      allowed_pairs_.emplace_back(
        encoded.substr(0, separator), encoded.substr(separator + 1));
    }
    apply_allowed_pairs();

    joint_states_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState & positions) {
        moveit_msgs::msg::RobotState measured;
        measured.is_diff = true;
        measured.joint_state = positions;
        moveit::core::robotStateMsgToRobotState(measured, scene_->getCurrentStateNonConst(), false);
      });
    apply_ = create_service<ApplyScene>(
      "apply_planning_scene", [this](const ApplyScene::Request::SharedPtr request,
      ApplyScene::Response::SharedPtr response) {
        response->success = scene_->usePlanningSceneMsg(request->scene);
        if (response->success) {
          apply_allowed_pairs();
        }
      });
    get_ = create_service<GetScene>(
      "get_planning_scene", [this](const GetScene::Request::SharedPtr request,
      GetScene::Response::SharedPtr response) {
        scene_->getPlanningSceneMsg(response->scene, request->components);
      });
    check_ = create_service<CheckState>(
      "check_state_validity", [this](const CheckState::Request::SharedPtr request,
      CheckState::Response::SharedPtr response) {check(*request, *response);});
    plan_ = create_service<GetMotionPlan>(
      "plan_kinematic_path", [this](const GetMotionPlan::Request::SharedPtr request,
      GetMotionPlan::Response::SharedPtr response) {planFreeSpace(*request, *response);});
  }

private:
  bool stateValid(const moveit::core::RobotState & state) const
  {
    return scene_->isStateValid(state, "", false);
  }

  bool omplStateValid(
    const moveit::core::RobotState & template_state,
    const ompl::base::State * raw_state) const
  {
    const auto * state =
      raw_state->as<ompl::base::RealVectorStateSpace::StateType>();
    moveit::core::RobotState probe(template_state);
    for (size_t index = 0; index < joint_names_.size(); ++index) {
      probe.setVariablePosition(joint_names_[index], (*state)[index]);
    }
    probe.update();
    return stateValid(probe);
  }

  void planFreeSpace(
    const GetMotionPlan::Request & request,
    GetMotionPlan::Response & response)
  {
    using Clock = std::chrono::steady_clock;
    const auto started = Clock::now();
    auto & motion_response = response.motion_plan_response;
    motion_response.group_name = planning_group_;
    motion_response.error_code.val =
      moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    const auto & motion_request = request.motion_plan_request;
    if (!motion_request.group_name.empty() &&
      motion_request.group_name != planning_group_)
    {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::INVALID_GROUP_NAME;
      return;
    }

    moveit::core::RobotState start_state = scene_->getCurrentState();
    if (!moveit::core::robotStateMsgToRobotState(
        scene_->getTransforms(), motion_request.start_state, start_state, true))
    {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
      return;
    }
    start_state.update();
    if (!start_state.satisfiesBounds()) {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::START_STATE_INVALID;
      return;
    }

    std::vector<double> goal_values(joint_names_.size(),
      std::numeric_limits<double>::quiet_NaN());
    if (motion_request.goal_constraints.empty() ||
      !motion_request.goal_constraints.front().position_constraints.empty() ||
      !motion_request.goal_constraints.front().orientation_constraints.empty() ||
      !motion_request.goal_constraints.front().visibility_constraints.empty())
    {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::UNRECOGNIZED_GOAL_TYPE;
      return;
    }
    for (const auto & constraint :
      motion_request.goal_constraints.front().joint_constraints)
    {
      const auto found = std::find(
        joint_names_.begin(), joint_names_.end(), constraint.joint_name);
      if (found == joint_names_.end()) {
        motion_response.error_code.val =
          moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
        return;
      }
      const auto index = static_cast<size_t>(found - joint_names_.begin());
      if (!std::isnan(goal_values[index])) {
        motion_response.error_code.val =
          moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
        return;
      }
      goal_values[index] = constraint.position;
    }
    if (std::any_of(goal_values.begin(), goal_values.end(),
      [](double value) {return !std::isfinite(value);}))
    {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
      return;
    }

    moveit::core::RobotState goal_state(start_state);
    for (size_t index = 0; index < joint_names_.size(); ++index) {
      goal_state.setVariablePosition(joint_names_[index], goal_values[index]);
    }
    goal_state.update();
    if (!goal_state.satisfiesBounds()) {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::GOAL_STATE_INVALID;
      return;
    }
    if (!stateValid(start_state)) {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::START_STATE_IN_COLLISION;
      return;
    }
    if (!stateValid(goal_state)) {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::GOAL_IN_COLLISION;
      return;
    }

    std::vector<const moveit::core::AttachedBody *> attached;
    start_state.getAttachedBodies(attached);
    const double allowed_time =
      motion_request.allowed_planning_time > 0.0 ?
      motion_request.allowed_planning_time : default_planning_time_s_;
    try {
      auto space =
        std::make_shared<ompl::base::RealVectorStateSpace>(
        joint_names_.size());
      ompl::base::RealVectorBounds bounds(joint_names_.size());
      for (size_t index = 0; index < joint_names_.size(); ++index) {
        bounds.setLow(index, joint_bounds_[index].first);
        bounds.setHigh(index, joint_bounds_[index].second);
      }
      space->setBounds(bounds);
      auto information =
        std::make_shared<ompl::base::SpaceInformation>(space);
      information->setStateValidityCheckingResolution(
        ompl_validity_resolution_);
      information->setStateValidityChecker(
        [this, start_state](const ompl::base::State * state) {
          return omplStateValid(start_state, state);
        });
      information->setup();

      ompl::geometric::SimpleSetup setup(information);
      ompl::base::ScopedState<ompl::base::RealVectorStateSpace>
      start(space);
      ompl::base::ScopedState<ompl::base::RealVectorStateSpace>
      goal(space);
      std::vector<double> start_values(joint_names_.size());
      start_state.copyJointGroupPositions(
        planning_group_model_, start_values);
      for (size_t index = 0; index < joint_names_.size(); ++index) {
        start[index] = start_values[index];
        goal[index] = goal_values[index];
      }
      setup.setStartAndGoalStates(start, goal, 1e-5);
      auto planner =
        std::make_shared<ompl::geometric::RRTConnect>(information);
      planner->setRange(ompl_planner_range_);
      setup.setPlanner(planner);
      const ompl::base::PlannerStatus solved =
        setup.solve(allowed_time);
      if (!solved) {
        motion_response.error_code.val =
          solved == ompl::base::PlannerStatus::TIMEOUT ?
          moveit_msgs::msg::MoveItErrorCodes::TIMED_OUT :
          moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED;
        RCLCPP_WARN(
          get_logger(), "OMPL 规划失败: %s", solved.asString().c_str());
        return;
      }
      setup.simplifySolution(0.25);
      auto & path = setup.getSolutionPath();
      auto & trajectory =
        motion_response.trajectory.joint_trajectory;
      trajectory.joint_names = joint_names_;
      double elapsed = 0.0;
      for (std::size_t path_index = 0;
        path_index < path.getStateCount(); ++path_index)
      {
        const auto * raw = path.getState(path_index);
        const auto * state =
          raw->as<ompl::base::RealVectorStateSpace::StateType>();
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions.resize(joint_names_.size());
        for (size_t index = 0; index < joint_names_.size(); ++index) {
          point.positions[index] = (*state)[index];
        }
        const auto seconds = static_cast<int32_t>(std::floor(elapsed));
        point.time_from_start.sec = seconds;
        point.time_from_start.nanosec = static_cast<uint32_t>(
          std::llround((elapsed - seconds) * 1e9));
        trajectory.points.push_back(point);
        elapsed += 0.1;
      }
      if (trajectory.points.empty()) {
        motion_response.error_code.val =
          moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED;
        return;
      }
      moveit::core::robotStateToRobotStateMsg(
        start_state, motion_response.trajectory_start, true);
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
      motion_response.planning_time =
        std::chrono::duration<double>(Clock::now() - started).count();
      RCLCPP_INFO(
        get_logger(),
        "OMPL 规划成功: states=%zu, attached=%zu, time=%.3fs",
        trajectory.points.size(), attached.size(),
        motion_response.planning_time);
    } catch (const std::exception & error) {
      motion_response.error_code.val =
        moveit_msgs::msg::MoveItErrorCodes::CRASH;
      motion_response.planning_time =
        std::chrono::duration<double>(Clock::now() - started).count();
      RCLCPP_ERROR(get_logger(), "OMPL 规划异常: %s", error.what());
    }
  }

  void apply_allowed_pairs()
  {
    auto & matrix = scene_->getAllowedCollisionMatrixNonConst();
    for (const auto & pair : allowed_pairs_) {
      matrix.setEntry(pair.first, pair.second, true);
    }
  }

  void check(const CheckState::Request & request, CheckState::Response & response) const
  {
    if (!request.group_name.empty() && !scene_->getRobotModel()->hasJointModelGroup(request.group_name)) {
      return;
    }
    auto probe = scene_->getCurrentState();
    if (!moveit::core::robotStateMsgToRobotState(scene_->getTransforms(), request.robot_state, probe) ||
      !probe.satisfiesBounds())
    {
      return;
    }
    collision_detection::CollisionRequest query;
    query.group_name = request.group_name;
    query.contacts = true;
    query.max_contacts = 8;
    collision_detection::CollisionResult collision;
    scene_->checkCollision(query, collision, probe);
    for (const auto & group : collision.contacts) {
      for (const auto & contact : group.second) {
        moveit_msgs::msg::ContactInformation message;
        collision_detection::contactToMsg(contact, message);
        message.header.frame_id = scene_->getPlanningFrame();
        response.contacts.push_back(message);
      }
    }
    response.valid = !collision.collision && scene_->isStateFeasible(probe) &&
      scene_->isStateConstrained(probe, request.constraints);
  }

  std::unique_ptr<planning_scene::PlanningScene> scene_;
  moveit::core::RobotModelConstPtr robot_model_;
  const moveit::core::JointModelGroup * planning_group_model_ = nullptr;
  std::string planning_group_;
  std::vector<std::string> joint_names_;
  std::vector<std::pair<double, double>> joint_bounds_;
  double ompl_validity_resolution_ = 0.002;
  double ompl_planner_range_ = 0.5;
  double default_planning_time_s_ = 2.0;
  std::vector<std::pair<std::string, std::string>> allowed_pairs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;
  rclcpp::Service<ApplyScene>::SharedPtr apply_;
  rclcpp::Service<GetScene>::SharedPtr get_;
  rclcpp::Service<CheckState>::SharedPtr check_;
  rclcpp::Service<GetMotionPlan>::SharedPtr plan_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BottleScene>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("fr_auto_stack_bottle_scene"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
