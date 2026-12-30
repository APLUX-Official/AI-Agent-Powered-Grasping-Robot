#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <openclaw_grasp_interfaces/srv/plan_arm_path.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace
{
using PlanArmPath = openclaw_grasp_interfaces::srv::PlanArmPath;
using State = moveit::core::RobotState;
using Trajectory = robot_trajectory::RobotTrajectory;

constexpr char ARM[] = "panthera_arm";
constexpr char TOOL[] = "tool_link";
constexpr char TABLE[] = "calibrated_table";
constexpr double LINE_TOLERANCE = 0.005;
constexpr double EXECUTED_LINE_TOLERANCE = 0.012;
constexpr double POSE_TOLERANCE = 0.005;
constexpr double ANGLE_TOLERANCE = 0.05236;  // 3 degrees
constexpr double COLLISION_STEP = 0.01;     // max joint delta between checks (rad)
constexpr double POINT_PERIOD = 0.05;
constexpr double HOME_EQUIVALENCE_RAD = 0.006;
// HOME recovery window per joint, in radians from HOME. The shoulder and the elbow may
// only deviate slightly so the arm stays clear of the table. The base and the wrist can be
// left much further away by an unpowered stop or by a zero shift after a power cycle:
// a parked arm was once measured at J1 0.086, J4 -0.025, J5 0.331 and J6 0.207 rad.
constexpr std::array<double, 6> HOME_RECOVERY_RAD = {0.35, 0.03, 0.03, 0.08, 0.35, 0.35};
constexpr double HOME_STEP_RAD = 0.001;
constexpr int HOME_MAX_SAMPLES = 150;
constexpr double HOME_CONTACT_DEPTH_M = 0.001;
// Modeled self-contact accepted while recovering a measured pose inside the HOME window.
// The parked meshes clear each other by only 0.05 mm at HOME, so a few encoder counts read as
// millimetres of overlap that the real arm does not have: a 3969-pose grid over the 0.03 rad
// envelope reaches 4.0 mm, and single-axis and wrist sweeps over the wider window stay below
// 3.4 mm with link2 / link5 as the only contact pair. Outside the window this is refused.
constexpr double HOME_RECOVERY_CONTACT_DEPTH_M = 0.006;
constexpr double CONTACT_DEPTH_EPSILON_M = 0.00005;
using ContactDepths = std::map<std::pair<std::string, std::string>, double>;

Eigen::Isometry3d pose_transform(const geometry_msgs::msg::Pose& pose)
{
  const Eigen::Vector3d xyz(pose.position.x, pose.position.y, pose.position.z);
  const Eigen::Quaterniond rotation(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  if (!xyz.allFinite() || !rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1.0) > 1e-3)
    throw std::runtime_error("Invalid base_link tool pose");
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = xyz;
  transform.linear() = rotation.normalized().toRotationMatrix();
  return transform;
}

double angle_error(const Eigen::Isometry3d& first, const Eigen::Isometry3d& second)
{
  return Eigen::AngleAxisd(first.linear().transpose() * second.linear()).angle();
}

class ArmPlanner
{
public:
  explicit ArmPlanner(const rclcpp::Node::SharedPtr& node)
    : logger_(node->get_logger()), loader_(node, "robot_description"), model_(loader_.getModel())
  {
    if (!model_ || model_->getModelFrame() != "base_link")
      throw std::runtime_error("Missing Panthera base_link robot model");
    group_ = model_->getJointModelGroup(ARM);
    tool_ = model_->getLinkModel(TOOL);
    if (!group_ || !tool_ || !group_->getSolverInstance() ||
        group_->getVariableNames() != std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"})
      throw std::runtime_error("Invalid Panthera planning group, tool or IK configuration");
    for (const auto* link : model_->getLinkModels())
      if (link->getShapes().empty())
        throw std::runtime_error("Collision mesh missing for " + link->getName());

    const auto lower = node->get_parameter("sdk_lower").as_double_array();
    const auto upper = node->get_parameter("sdk_upper").as_double_array();
    const auto velocity = node->get_parameter("motion_max_velocity_rad_s").as_double();
    const auto acceleration = node->get_parameter("motion_acceleration_rad_s2").as_double();
    const auto home = node->get_parameter("home_position").as_double_array();
    if (home.size() != home_.size())
      throw std::runtime_error("Expected six HOME joint positions");
    std::copy(home.begin(), home.end(), home_.begin());
    timeout_ = node->get_parameter("motion_timeout_sec").as_double();
    if (lower.size() != 6 || upper.size() != 6 || !std::isfinite(velocity) ||
        !std::isfinite(acceleration) || !std::isfinite(timeout_) ||
        velocity <= 0.0 || acceleration <= 0.0 || timeout_ <= 0.0)
      throw std::runtime_error("Invalid Panthera motion limits");
    for (std::size_t i = 0; i < lower.size(); ++i)
    {
      const auto& name = group_->getVariableNames()[i];
      auto* joint = model_->getJointModel(name);
      auto bounds = joint->getVariableBounds(name);
      bounds.min_position_ = std::max(bounds.min_position_, lower[i]);
      bounds.max_position_ = std::min(bounds.max_position_, upper[i]);
      if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || bounds.min_position_ > bounds.max_position_)
        throw std::runtime_error("Invalid bounds for " + name);
      bounds.max_velocity_ = std::min(bounds.max_velocity_, velocity);
      bounds.min_velocity_ = -bounds.max_velocity_;
      bounds.acceleration_bounded_ = true;
      bounds.max_acceleration_ = acceleration;
      bounds.min_acceleration_ = -acceleration;
      // Time parameterization receives these explicit limits below.
      velocity_limits_[name] = bounds.max_velocity_;
      acceleration_limits_[name] = acceleration;
      joint->setVariableBounds(name, bounds);
    }

    const auto table_height = node->get_parameter("table_height_robot").as_double();
    if (!std::isfinite(table_height))
      throw std::runtime_error("Missing table_height_robot from the active calibration");
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
    moveit_msgs::msg::CollisionObject table;
    table.header.frame_id = "base_link";
    table.id = TABLE;
    table.operation = table.ADD;
    // Conservative work surface over the full reach of the arm. Only the fixed base mounts through it.
    shape_msgs::msg::SolidPrimitive surface;
    surface.type = surface.BOX;
    surface.dimensions = {2.0, 2.0, 1.0};
    table.primitives.push_back(surface);
    geometry_msgs::msg::Pose table_pose;
    table_pose.orientation.w = 1.0;
    table_pose.position.z = table_height - 0.5;
    table.primitive_poses.push_back(table_pose);
    if (!scene_->processCollisionObjectMsg(table))
      throw std::runtime_error("Could not add the calibrated table to the planning scene");
    scene_->getAllowedCollisionMatrixNonConst().setEntry("base_link", TABLE, true);
    pipeline_ = std::make_unique<planning_pipeline::PlanningPipeline>(model_, node, "ompl");

    service_ = node->create_service<PlanArmPath>(
        "/arm/plan_path",
        [this](const PlanArmPath::Request::SharedPtr req, PlanArmPath::Response::SharedPtr res) {
          try
          {
            plan(*req, *res);
            res->success = true;
          }
          catch (const std::runtime_error& error)
          {
            res->message = error.what();
            RCLCPP_WARN(logger_, "%s", error.what());
          }
        });
    RCLCPP_INFO(logger_, "Panthera MoveIt planner ready (calibrated table z=%.6f m)", table_height);
  }

private:
  State joint_state(const std::array<double, 6>& joints) const
  {
    if (!std::all_of(joints.begin(), joints.end(), [](double value) { return std::isfinite(value); }))
      throw std::runtime_error("Non-finite joint position");
    State state(model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(group_, joints.data());
    state.update();
    return state;
  }

  void check_state(State& state, const std::string& label) const
  {
    if (!state.satisfiesBounds(group_))
      throw std::runtime_error(label + " exceeds joint limits");
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 1;
    collision_detection::CollisionResult result;
    scene_->checkCollision(request, result, state);
    if (result.collision)
    {
      if (result.contacts.empty())
        throw std::runtime_error(label + " is in collision");
      const auto& bodies = result.contacts.begin()->first;
      throw std::runtime_error(label + " collision: " + bodies.first + " / " + bodies.second);
    }
  }

  bool near_home(const State& state, double tolerance) const
  {
    const auto* joints = state.getVariablePositions();
    for (std::size_t i = 0; i < home_.size(); ++i)
      if (std::abs(joints[group_->getVariableIndexList()[i]] - home_[i]) > tolerance)
        return false;
    return true;
  }

  bool in_recovery_window(const State& state) const
  {
    const auto* joints = state.getVariablePositions();
    for (std::size_t i = 0; i < home_.size(); ++i)
      if (std::abs(joints[group_->getVariableIndexList()[i]] - home_[i]) > HOME_RECOVERY_RAD[i])
        return false;
    return true;
  }

  bool bounded_self_contacts(State& state, ContactDepths& depths, double depth_limit) const
  {
    if (!state.satisfiesBounds(group_))
      return false;
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 256;
    request.max_contacts_per_pair = 8;
    collision_detection::CollisionResult result;
    scene_->checkCollision(request, result, state);
    if (result.collision && result.contacts.empty())
      return false;
    for (const auto& [pair, contacts] : result.contacts)
    {
      double depth = 0.0;
      for (const auto& contact : contacts)
      {
        if (contact.body_type_1 != collision_detection::BodyTypes::ROBOT_LINK ||
            contact.body_type_2 != collision_detection::BodyTypes::ROBOT_LINK ||
            !std::isfinite(contact.depth) || std::abs(contact.depth) > depth_limit)
          return false;
        depth = std::max(depth, std::abs(contact.depth));
      }
      depths.emplace(pair, depth);
    }
    return true;
  }

  // Strict rule for a motion that moves an axis away from HOME: every contact pair must already
  // be known and may not get deeper.
  bool releasing_contacts(State& state, ContactDepths& previous, double depth_limit) const
  {
    if (previous.empty())
      return state.satisfiesBounds(group_) && !scene_->isStateColliding(state);
    ContactDepths current;
    if (!bounded_self_contacts(state, current, depth_limit))
      return false;
    for (auto& [pair, depth] : current)
    {
      const auto last = previous.find(pair);
      if (last == previous.end() || depth > last->second + CONTACT_DEPTH_EPSILON_M)
        return false;
      depth = std::min(depth, last->second);
    }
    previous = std::move(current);
    return true;
  }

  // A strict segment must release its contacts sample by sample. Every segment that ends at HOME
  // reduces the offset of all six joints, so the modeled depth may jump between mesh contact
  // points without the arm getting closer to itself; there every sample only has to stay inside
  // the window with bounded robot-link contacts.
  bool home_segment(const State& start, const State& end, ContactDepths& contacts, double depth_limit,
                    bool strict) const
  {
    const int steps = std::clamp(
        static_cast<int>(std::ceil(start.distance(end, group_) / HOME_STEP_RAD)), 1, HOME_MAX_SAMPLES);
    State sample(start);
    for (int i = 1; i <= steps; ++i)
    {
      start.interpolate(end, double(i) / steps, sample, group_);
      sample.update();
      if (!in_recovery_window(sample))
        return false;
      if (strict)
      {
        if (!releasing_contacts(sample, contacts, depth_limit))
          return false;
      }
      else
      {
        contacts.clear();
        if (!bounded_self_contacts(sample, contacts, depth_limit))
          return false;
      }
    }
    return true;
  }

  Trajectory home_recovery(const State& start, const State& home, const std::array<double, 6>& measured,
                           const ContactDepths& contacts, double depth_limit) const
  {
    const auto candidate = [&, this](const State* clear, Trajectory& path) {
      path.clear();
      path.addSuffixWayPoint(start, 0.0);
      if (clear)
        path.addSuffixWayPoint(*clear, 0.0);
      path.addSuffixWayPoint(home, 0.0);
      time_path(path);
      auto remaining = contacts;
      for (std::size_t i = 1; i < path.getWayPointCount(); ++i)
        // Only the detour to the release pose moves an axis away from HOME.
        if (!home_segment(path.getWayPoint(i - 1), path.getWayPoint(i), remaining, depth_limit,
                          clear && i == 1))
          return false;
      return remaining.empty();
    };

    Trajectory path(model_, ARM);
    if (candidate(nullptr, path))
      return path;

    // Look for a small release motion on any axis before returning to HOME.
    constexpr double RELEASE_STEP_RAD = 0.015;
    for (std::size_t axis = 0; axis < measured.size(); ++axis)
    {
      for (const double direction : {-1.0, 1.0})
      {
        auto joints = measured;
        joints[axis] += direction * RELEASE_STEP_RAD;
        State clear = joint_state(joints);
        if (in_recovery_window(clear) && clear.satisfiesBounds(group_) &&
            !scene_->isStateColliding(clear) && candidate(&clear, path))
        {
          RCLCPP_INFO(logger_, "Validated HOME correction with a joint %zu release motion", axis + 1);
          return path;
        }
      }
    }
    throw std::runtime_error("No checked small HOME correction releases the measured self contact");
  }

  Trajectory joint_path(const State& start, const State& goal) const
  {
    if (start.distance(goal, group_) < 1e-8)
    {
      Trajectory trajectory(model_, ARM);
      trajectory.addSuffixWayPoint(start, 0.0);
      return trajectory;
    }
    planning_interface::MotionPlanRequest request;
    request.group_name = ARM;
    request.allowed_planning_time = 1.5;
    request.num_planning_attempts = 1;
    moveit::core::robotStateToRobotStateMsg(start, request.start_state);
    request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal, group_, 1e-6));
    planning_interface::MotionPlanResponse response;
    if (!pipeline_->generatePlan(scene_, request, response) || !response.trajectory || response.trajectory->empty())
      throw std::runtime_error("OMPL could not find a complete joint path");
    if (response.trajectory->getLastWayPoint().distance(goal, group_) > 1e-4)
      throw std::runtime_error("OMPL path missed the joint goal");
    response.trajectory->addSuffixWayPoint(goal, 0.0);
    return *response.trajectory;
  }

  void time_path(Trajectory& trajectory) const
  {
    if (trajectory.getWayPointCount() == 1)
      return;
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.001, POINT_PERIOD, 1e-6);
    if (!timing.computeTimeStamps(trajectory, velocity_limits_, acceleration_limits_))
      throw std::runtime_error("Could not time-parameterize trajectory");

    // TOTG's numerical integration may slightly overshoot an axis limit at a blend.
    // Stretch time uniformly so the same geometric path obeys both limits.
    double stretch = 1.0;
    for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i)
    {
      const auto& point = trajectory.getWayPoint(i);
      for (const auto& name : group_->getVariableNames())
      {
        stretch = std::max(stretch, std::abs(point.getVariableVelocity(name)) / velocity_limits_.at(name));
        stretch = std::max(stretch, std::sqrt(std::abs(point.getVariableAcceleration(name)) / acceleration_limits_.at(name)));
      }
    }
    if (stretch > 1.0)
    {
      for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i)
      {
        auto& point = *trajectory.getWayPointPtr(i);
        for (const auto& name : group_->getVariableNames())
        {
          point.setVariableVelocity(name, point.getVariableVelocity(name) / stretch);
          point.setVariableAcceleration(name, point.getVariableAcceleration(name) / (stretch * stretch));
        }
        trajectory.setWayPointDurationFromPrevious(i, trajectory.getWayPointDurationFromPrevious(i) * stretch);
      }
    }
  }

  void check_command_path(const PlanArmPath::Request& req) const
  {
    const auto& nominal = req.nominal_path;
    const auto& command = req.command_path;
    if (nominal.joint_names != group_->getVariableNames() || command.joint_names != nominal.joint_names ||
        command.points.size() != nominal.points.size() || command.points.empty())
      throw std::runtime_error("Invalid joint trajectory pair");

    const auto from_point = [this](const trajectory_msgs::msg::JointTrajectoryPoint& point) {
      if (point.positions.size() != 6)
        throw std::runtime_error("Expected six joint positions");
      std::array<double, 6> values;
      std::copy(point.positions.begin(), point.positions.end(), values.begin());
      return joint_state(values);
    };
    State last_nominal = from_point(nominal.points.front());
    State last_command = from_point(command.points.front());
    State on_reference(last_nominal), on_command(last_command), sample(last_nominal);
    for (std::size_t i = 0; i < command.points.size(); ++i)
    {
      const State next_nominal = from_point(nominal.points[i]);
      const State next_command = from_point(command.points[i]);
      const auto steps = std::max(1, static_cast<int>(std::ceil(
          std::max(last_nominal.distance(next_nominal, group_), last_command.distance(next_command, group_)) /
          COLLISION_STEP)));
      const std::string label = "Compensated trajectory point " + std::to_string(i);
      for (int step = 1; step <= steps; ++step)
      {
        last_nominal.interpolate(next_nominal, double(step) / steps, on_reference, group_);
        last_command.interpolate(next_command, double(step) / steps, on_command, group_);

        // Include the strip between the planned positions and SDK setpoints.
        const auto width = std::max(1, static_cast<int>(std::ceil(
            on_reference.distance(on_command, group_) / COLLISION_STEP)));
        for (int offset = 0; offset <= width; ++offset)
        {
          on_reference.interpolate(on_command, double(offset) / width, sample, group_);
          sample.update();
          check_state(sample, label);
        }
      }
      last_nominal = next_nominal;
      last_command = next_command;
    }
  }

  void plan(const PlanArmPath::Request& req, PlanArmPath::Response& res) const
  {
    if (req.mode == req.CHECK_COMMAND)
    {
      check_command_path(req);
      return;
    }
    State start = joint_state(req.start);
    if (!start.satisfiesBounds(group_))
      throw std::runtime_error("Start exceeds joint limits");
    const bool home_request = req.mode == req.JOINT && req.joint_goal == home_;
    const bool colliding = scene_->isStateColliding(start);
    ContactDepths escape_contacts;
    if (colliding || (home_request && near_home(start, HOME_EQUIVALENCE_RAD)))
    {
      ContactDepths contacts;
      const bool close = near_home(start, HOME_EQUIVALENCE_RAD);
      const bool recoverable = home_request && in_recovery_window(start);
      // A measured pose inside the HOME window may sit deep in the parked meshes; recovering it
      // stays safe because every validated sample remains inside the window.
      const double depth_limit = recoverable ? HOME_RECOVERY_CONTACT_DEPTH_M : HOME_CONTACT_DEPTH_M;
      const bool can_release = (close || recoverable) && bounded_self_contacts(start, contacts, depth_limit);
      State parked = joint_state(home_);
      auto remaining = contacts;
      if (close && can_release &&
          home_segment(start, parked, remaining, depth_limit, false) && remaining.empty())
      {
        RCLCPP_INFO(logger_, "Validated six-axis near-HOME transition");
        start = parked;
      }
      else if (colliding)
      {
        if (!recoverable || !can_release || contacts.empty())
          check_state(start, "Start");
        escape_contacts = std::move(contacts);
      }
    }
    const bool recovering_home = !escape_contacts.empty();
    const bool rejoin = req.mode == req.REJOIN_VERTICAL;
    const bool vertical = req.mode == req.VERTICAL || rejoin;
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    Eigen::Vector3d line_start = Eigen::Vector3d::Zero();
    double permitted_line_error = LINE_TOLERANCE;
    const auto line_error = [&target, &line_start](const Eigen::Vector3d& point) {
      const auto low = std::min(line_start.z(), target.translation().z());
      const auto high = std::max(line_start.z(), target.translation().z());
      return (point - Eigen::Vector3d(line_start.x(), line_start.y(), std::clamp(point.z(), low, high))).norm();
    };
    if (req.mode != req.JOINT)
      target = pose_transform(req.pose_goal);

    Trajectory trajectory(model_, ARM);
    if (vertical)
    {
      line_start = Eigen::Vector3d(req.line_start.x, req.line_start.y, req.line_start.z);
      if (!line_start.allFinite() || (target.translation() - line_start).head<2>().norm() > 1e-5 ||
          std::abs(target.translation().z() - line_start.z()) < 1e-4)
        throw std::runtime_error("Expected a vertical base_link segment");
      if (rejoin)
      {
        const double measured_error = line_error(start.getGlobalLinkTransform(tool_).translation());
        if (measured_error > EXECUTED_LINE_TOLERANCE)
          throw std::runtime_error("Measured TCP outside the vertical execution tolerance");
        // The correction may begin at the measured offset but cannot make it worse.
        permitted_line_error = std::max(LINE_TOLERANCE, measured_error + 1e-6);
      }

      std::vector<moveit::core::RobotStatePtr> waypoints;
      State seed(start);
      const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
          &seed, group_, waypoints, tool_, target, true, moveit::core::MaxEEFStep(0.005),
          moveit::core::CartesianPrecision{}, {}, {}, {}, Eigen::Isometry3d::Identity());
      if (fraction < 1.0 || waypoints.empty())
        throw std::runtime_error("Cartesian IK did not complete the vertical segment");
      for (const auto& waypoint : waypoints)
        trajectory.addSuffixWayPoint(*waypoint, 0.0);
    }
    else if (req.mode == req.POSE)
    {
      State goal(start);
      if (!goal.setFromIK(group_, target, TOOL, 0.3))
        throw std::runtime_error("Pre-grasp pose is unreachable");
      goal.update();
      check_state(goal, "Pose goal");
      trajectory = joint_path(start, goal);
    }
    else if (req.mode == req.JOINT)
    {
      auto goal = joint_state(req.joint_goal);
      check_state(goal, "Joint goal");
      trajectory = recovering_home
                       ? home_recovery(start, goal, req.start, escape_contacts, HOME_RECOVERY_CONTACT_DEPTH_M)
                       : joint_path(start, goal);
    }
    else
      throw std::runtime_error("Unknown planning request");

    if (!recovering_home)
      time_path(trajectory);
    if (trajectory.getDuration() + POINT_PERIOD >= timeout_)
      throw std::runtime_error("Trajectory cannot finish within the configured motion timeout");

    // Check the retimed path and the linear interpolation used by the SDK executor.
    if (trajectory.getFirstWayPoint().distance(start, group_) > 1e-6)
      throw std::runtime_error("Time parameterization changed the start");
    State sampled(start);
    for (std::size_t i = 0; !recovering_home && i < trajectory.getWayPointCount(); ++i)
    {
      const State& previous = trajectory.getWayPoint(i == 0 ? i : i - 1);
      const State& next = trajectory.getWayPoint(i);
      const auto steps = std::max(1, static_cast<int>(std::ceil(previous.distance(next, group_) / COLLISION_STEP)));
      for (int step = 1; step <= steps; ++step)
      {
        previous.interpolate(next, double(step) / steps, sampled, group_);
        sampled.update();
        check_state(sampled, "Trajectory point " + std::to_string(i));
        if (vertical)
        {
          const auto& tcp = sampled.getGlobalLinkTransform(tool_);
          res.max_line_error_m = std::max(res.max_line_error_m, line_error(tcp.translation()));
          if (res.max_line_error_m > permitted_line_error || angle_error(tcp, target) > ANGLE_TOLERANCE)
            throw std::runtime_error("Vertical path exceeds the TCP line/orientation tolerance");
        }
      }
    }
    auto end = trajectory.getLastWayPoint();
    if (req.mode == req.JOINT)
    {
      if (end.distance(joint_state(req.joint_goal), group_) > 1e-4)
        throw std::runtime_error("Retimed trajectory missed the joint goal");
    }
    else if ((end.getGlobalLinkTransform(tool_).translation() - target.translation()).norm() > POSE_TOLERANCE ||
             angle_error(end.getGlobalLinkTransform(tool_), target) > ANGLE_TOLERANCE)
      throw std::runtime_error("Retimed trajectory missed the tool goal");

    moveit_msgs::msg::RobotTrajectory message;
    trajectory.getRobotTrajectoryMsg(message);
    res.trajectory = std::move(message.joint_trajectory);
  }

  rclcpp::Logger logger_;
  robot_model_loader::RobotModelLoader loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* group_;
  const moveit::core::LinkModel* tool_;
  planning_scene::PlanningScenePtr scene_;
  std::unique_ptr<planning_pipeline::PlanningPipeline> pipeline_;
  std::unordered_map<std::string, double> velocity_limits_;
  std::unordered_map<std::string, double> acceleration_limits_;
  double timeout_;
  std::array<double, 6> home_;
  rclcpp::Service<PlanArmPath>::SharedPtr service_;
};
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>(
      "trajectory_planner", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try
  {
    const ArmPlanner planner(node);
    rclcpp::spin(node);
  }
  catch (const std::exception& error)
  {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
