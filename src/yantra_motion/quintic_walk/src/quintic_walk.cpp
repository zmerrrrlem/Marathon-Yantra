#define M_TAU M_PI * 2

#include "quintic_walk/quintic_walk.hpp"
#include "controller_interface/helpers.hpp"
#include <stdexcept>
#include <algorithm>
#include <cmath> // For M_PI
#include <iostream>
#include <memory>
#include "geometry_msgs/msg/vector3.h"
using std::placeholders::_1;
using namespace std::chrono_literals;

namespace quintic_walk
{

  controller_interface::CallbackReturn QuinticWalk::on_init()
  {
    try
    {
      node_ = get_node();
      param_listener_ = std::make_shared<walking::ParamListener>(node_);
      config_ = param_listener_->get_params();
      walk_engine_ = std::make_shared<WalkEngine>(node_, config_.engine);
      stabilizer_ = std::make_shared<WalkStabilizer>(node_);
      ik_ = std::make_shared<WalkIK>(node_, config_.node.ik);
      visualizer_ = std::make_shared<WalkVisualizer>(node_, config_.node.tf);
      RCLCPP_INFO(node_->get_logger(), "on_init initialized successfully");
    }
    catch (const std::exception& e)
    {
      fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn QuinticWalk::on_configure(const rclcpp_lifecycle::State& previous_state)
  {
    std::cout << "=====================on_configure=====================" << std::endl;
    try
    {
      tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node_);

      auto moveit_node = std::make_shared<rclcpp::Node>("walking_moveit_node");
      // get all kinematics parameters from the move_group node if they are not set manually via constructor
      auto temp_node = std::make_shared<rclcpp::Node>("temporary_parameter_client_node");
      std::string check_kinematic_parameters;
      if (!moveit_node->get_parameter("robot_description_kinematics.LeftLeg.kinematics_solver", check_kinematic_parameters)) {
        auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(temp_node, "move_group");
        // Do not block configure forever when move_group is not running (e.g. sim-only launch).
        if (parameters_client->wait_for_service(std::chrono::seconds(2))) {
          rcl_interfaces::msg::ListParametersResult parameter_list = parameters_client->list_parameters({ "robot_description_kinematics" }, 10);
          auto copied_parameters = parameters_client->get_parameters(parameter_list.names);
          for (auto& parameter : copied_parameters) {
            moveit_node->declare_parameter(parameter.get_name(), parameter.get_type());
            moveit_node->set_parameter(parameter);
          }
        } else {
          RCLCPP_WARN(get_node()->get_logger(),
            "move_group not available; continuing without synced kinematics parameters.");
        }
      }

      // Load MoveIt! model
      robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(moveit_node, "robot_description");
      kinematic_model_ = robot_model_loader_->getModel();
      if (!kinematic_model_)
      {
        RCLCPP_FATAL(get_node()->get_logger(), "No robot model loaded, killing quintic walk.");
        return controller_interface::CallbackReturn::ERROR;
      }
      else {
        RCLCPP_INFO(node_->get_logger(), "Robot model loaded.");
      }

      // Process the parameters
      updateParams();

      /* init publisher and subscriber */
      pub_controller_command_ = node_->create_publisher<yantra_msgs::msg::JointCommand>("walking_motor_goals", 1);
      // pub_joint_states_ = node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);
      pub_odometry_ = node_->create_publisher<nav_msgs::msg::Odometry>("walk_engine_odometry", 1);
      pub_support_ = node_->create_publisher<biped_interfaces::msg::Phase>("walk_support_state", 1);
      pub_walk_status_ = node_->create_publisher<std_msgs::msg::Int32>("walk_status", 1);

      ik_->init(kinematic_model_);
      visualizer_->init(kinematic_model_);

      current_state_ = std::make_shared<moveit::core::RobotState>(kinematic_model_);
      current_state_->setToDefaultValues();

      walk_engine_->reset();


      // Publish the starting support state once, especially for odometry.
      // We always start with the same foot
      biped_interfaces::msg::Phase sup_state;
      sup_state.phase = biped_interfaces::msg::Phase::LEFT_STANCE;
      sup_state.header.stamp = get_node()->get_clock()->now();
      pub_support_->publish(sup_state);

      this->initializeEngine();

      // Initialize Joints
      joint_names_ = { "l_ank_roll", "l_ank_pitch", "l_knee", "l_hip_pitch", "l_hip_roll", "l_hip_yaw",
                        "r_ank_roll", "r_ank_pitch", "r_knee", "r_hip_pitch", "r_hip_roll", "r_hip_yaw",
                        "l_sho_pitch", "l_sho_roll", "l_el", "r_sho_pitch", "r_sho_roll", "r_el"
      };
      // "l_sho_pitch", "l_sho_roll", "l_el", "r_sho_pitch", "r_sho_roll", "r_el" 
      joint_size_ = joint_names_.size();
      // Map joint names to indices in unordered_map for easier access
      for (uint8_t i = 0; i < joint_size_; i++) { joint_map_[joint_names_[i]] = i; }

      init_position_ = true;
      init_started_ = false;
      init_elapsed_s_ = 0.0;
      init_duration_s_ = 1.5;
      init_start_pos_.assign(joint_size_, 0.0);
      init_target_pos_.assign(joint_size_, 0.0);
      getup_active_ = false;
      getup_start_pos_.assign(joint_size_, 0.0);

      // Subscribe LAST. The controller node is already being spun by the controller manager's
      // (multi-threaded) executor while on_configure runs, so a callback can fire the moment its
      // subscription exists. Creating them earlier let jointStateCb run before current_state_
      // was allocated -> null dereference (segfault in RobotState::setJointPositions).
      step_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>("step", 1, std::bind(&QuinticWalk::stepCb, this, _1));
      cmd_vel_sub_ =
        node_->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 1, std::bind(&QuinticWalk::cmdVelCb, this, _1));
      robot_state_sub_ = node_->create_subscription<yantra_msgs::msg::RobotControlState>(
        "robot_state", 1, std::bind(&QuinticWalk::robotStateCb, this, _1));
      imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>("imu_sensor_broadcaster/imu", 1, std::bind(&QuinticWalk::imuCb, this, _1));
      joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 1, std::bind(&QuinticWalk::jointStateCb, this, _1));
      kick_sub_ = node_->create_subscription<std_msgs::msg::Bool>("kick", 1, std::bind(&QuinticWalk::kickCb, this, _1));
    }
    catch (const std::exception& e)
    {
      fprintf(stderr, "Exception thrown during configure stage with message: %s \n", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  void QuinticWalk::updateParams()
  {
    config_ = param_listener_->get_params();
    // Pass params to other components
    ik_->setConfig(config_.node.ik);
    walk_engine_->setConfig(config_.engine);
    // Phase reset can only work if one phase resetting method is active and this might have changed due to parameter
    // changes, but they are in a separate struct, so we have to check them manually
    walk_engine_->setPhaseRest(config_.node.phase_reset.effort.active || config_.node.phase_reset.foot_pressure.active ||
      config_.node.phase_reset.imu.active);
    walk_engine_->setPauseDuration(config_.node.stability_stop.pause_duration);
  }

  void QuinticWalk::publish_debug() { visualizer_->publishDebug(current_response_, current_stabilized_response_, current_state_, motor_goals_, config_.node.rviz_visualization); }

  yantra_msgs::msg::JointCommand QuinticWalk::initial_position(double dt)
  {
    reset();
    current_response_ = walk_engine_->update(dt);

    current_response_.current_fused_roll = current_trunk_fused_roll_;
    current_response_.current_fused_pitch = current_trunk_fused_pitch_;

    yantra_msgs::msg::JointCommand command;
    motor_goals_ = ik_->calculate(current_response_);

    command.header.stamp = node_->get_clock()->now();
    /*
     * Since our JointGoals type is a vector of strings
     *  combined with a vector of numbers (motor name -> target position)
     *  and yantra_msgs::msg::JointCommand needs both vectors as well,
     *  we can just assign them
     */
    command.joint_names = motor_goals_.first;
    command.positions = motor_goals_.second;

    /* And because we are setting position goals and not movement goals, these vectors are set to -1.0*/
    std::vector<double> vels(motor_goals_.first.size(), -1.0);
    std::vector<double> accs(motor_goals_.first.size(), -1.0);
    std::vector<double> pwms(motor_goals_.first.size(), -1.0);
    command.velocities = vels;
    command.accelerations = accs;
    command.max_currents = pwms;
    return command;
  }


  yantra_msgs::msg::JointCommand QuinticWalk::step(double dt)
  {

    WalkRequest request(current_request_);

    // update walk engine response - always update goals so walkable_state is current
    // (got_new_goals_ only tracks new cmd_vel, but walkable_state changes from robot_state_)
    walk_engine_->setGoals(request);
    checkPhaseRestAndReset();
    current_response_ = walk_engine_->update(dt);


    // only calculate joint goals from this if the engine is not idle
    current_response_.current_fused_roll = current_trunk_fused_roll_;
    current_response_.current_fused_pitch = current_trunk_fused_pitch_;

    yantra_msgs::msg::JointCommand command;
    if (walk_engine_->getState() != WalkState::IDLE) {
      // get stabilized goals from stabilizer
      current_stabilized_response_ =
        stabilizer_->stabilize(current_response_, rclcpp::Duration::from_nanoseconds(1e9 * dt));

      // compute motor goals from IK
      motor_goals_ = ik_->calculate(current_stabilized_response_);

      command.header.stamp = node_->get_clock()->now();
      /*
       * Since our JointGoals type is a vector of strings
       *  combined with a vector of numbers (motor name -> target position)
       *  and yantra_msgs::msg::JointCommand needs both vectors as well,
       *  we can just assign them
       */
      command.joint_names = motor_goals_.first;
      command.positions = motor_goals_.second;

      /* And because we are setting position goals and not movement goals, these vectors are set to -1.0*/
      std::vector<double> vels(motor_goals_.first.size(), -1.0);
      std::vector<double> accs(motor_goals_.first.size(), -1.0);
      std::vector<double> pwms(motor_goals_.first.size(), -1.0);
      command.velocities = vels;
      command.accelerations = accs;
      command.max_currents = pwms;
    }

    return command;
  }

  yantra_msgs::msg::JointCommand QuinticWalk::step(double dt, const geometry_msgs::msg::Twist::SharedPtr cmdvel_msg,
    const sensor_msgs::msg::Imu::SharedPtr imu_msg,
    const sensor_msgs::msg::JointState::SharedPtr jointstate_msg) {
    // method for python interface. take all messages as parameters instead of using ROS
    cmdVelCb(cmdvel_msg);
    imuCb(imu_msg);
    jointStateCb(jointstate_msg);
    // we don't use external robot state
    current_request_.walkable_state = true;
    // update walk engine response
    yantra_msgs::msg::JointCommand joint_goals = step(dt);
    return joint_goals;
  }

  double QuinticWalk::getTimeDelta()
  {
    // compute time delta depended if we are currently in simulation or reality
    double dt;
    double current_ros_time = get_node()->get_clock()->now().seconds();
    dt = current_ros_time - last_ros_update_time_;
    last_ros_update_time_ = current_ros_time;

    // time is wrong when we run it for the first time
    if (first_run_)
    {
      first_run_ = false;
      dt = 0.0001;
    }
    return dt;
  }

  void QuinticWalk::reset()
  {
    walk_engine_->reset();
    stabilizer_->reset();
  }

  void QuinticWalk::reset(WalkState state, double phase, geometry_msgs::msg::Twist::SharedPtr cmd_vel,
    bool reset_odometry)
  {
    auto step = get_step_from_vel(cmd_vel);
    bool stop_walk = cmd_vel->angular.x < 0;
    walk_engine_->reset(state, phase, step, stop_walk, true, reset_odometry);
    stabilizer_->reset();
    cmdVelCb(cmd_vel);
  }

  geometry_msgs::msg::PoseArray QuinticWalk::step_open_loop(double dt,
    const geometry_msgs::msg::Twist::SharedPtr cmdvel_msg)
  {
    cmdVelCb(cmdvel_msg);
    // get cartesian goals from open loop engine
    WalkRequest request(current_request_);
    walk_engine_->setGoals(request);
    current_response_ = walk_engine_->update(dt);

    // change goals from support foot based coordinate system to trunk based coordinate system
    tf2::Transform trunk_to_support_foot_goal = current_response_.support_foot_to_trunk.inverse();
    tf2::Transform trunk_to_flying_foot_goal = trunk_to_support_foot_goal * current_response_.support_foot_to_flying_foot;
    geometry_msgs::msg::Pose left_foot_goal_msg;
    geometry_msgs::msg::Pose right_foot_goal_msg;
    // decide which foot is which
    if (current_response_.is_left_support_foot)
    {
      quintic_walk::tf_pose_to_msg(trunk_to_support_foot_goal, left_foot_goal_msg);
      quintic_walk::tf_pose_to_msg(trunk_to_flying_foot_goal, right_foot_goal_msg);
    }
    else
    {
      quintic_walk::tf_pose_to_msg(trunk_to_support_foot_goal, right_foot_goal_msg);
      quintic_walk::tf_pose_to_msg(trunk_to_flying_foot_goal, left_foot_goal_msg);
    }
    geometry_msgs::msg::PoseArray pose_array;
    pose_array.poses = { left_foot_goal_msg, right_foot_goal_msg };
    return pose_array;
  }

  geometry_msgs::msg::Pose QuinticWalk::get_left_foot_pose()
  {
    moveit::core::RobotStatePtr goal_state = ik_->get_goal_state();
    geometry_msgs::msg::Pose pose;
    tf2::convert(goal_state->getGlobalLinkTransform("l_sole"), pose);
    return pose;
  }

  geometry_msgs::msg::Pose QuinticWalk::get_right_foot_pose()
  {
    moveit::core::RobotStatePtr goal_state = ik_->get_goal_state();
    geometry_msgs::msg::Pose pose;
    tf2::convert(goal_state->getGlobalLinkTransform("r_sole"), pose);
    return pose;
  }

  std::array<double, 4> QuinticWalk::get_step_from_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // We have to compute by dividing by step frequency which is a double step
    // factor 2 since the order distance is only for a single step, not double step
    double factor = (1.0 / (walk_engine_->getFreq())) / 2.0;
    // the sidewards movement only does one step per double step, since the second foot only goes back to the initial
    // pose therefore we need to multiply it by 2 furthermore, the engine does not really reach the correct goal
    // speed, dependent on the parameters
    std::array<double, 4> step = { msg->linear.x * factor * config_.node.x_speed_multiplier + config_.node.x_bias,
                                   msg->linear.y * factor * 2 * config_.node.y_speed_multiplier + config_.node.y_bias,
                                   msg->linear.z * factor,
                                   msg->angular.z * factor * config_.node.yaw_speed_multiplier + config_.node.yaw_bias };

    std::array<double, 4> clamped_step = {
      // the orders should not extend beyond a maximal step size
      std::clamp(step[0], -config_.node.max_step_x, config_.node.max_step_x),
      std::clamp(step[1], -config_.node.max_step_y, config_.node.max_step_y),
      std::clamp(step[2], -config_.node.max_step_z, config_.node.max_step_z),
      std::max(std::min(step[3], config_.node.max_step_angular), config_.node.max_step_angular * -1)
    };

    // translational orders (x+y) should not exceed combined limit. scale if necessary
    if (config_.node.max_step_xy != 0)
    {
      double scaling_factor = sqrt(pow(clamped_step[0], 2) + pow(clamped_step[1], 2)) / config_.node.max_step_xy;
      for (int i = 0; i < 2; i++)
      {
        clamped_step[i] = clamped_step[i] / std::max(scaling_factor, 1.0);
      }
    }

    // warn user that speed was limited
    if (step != clamped_step)
    {
      RCLCPP_WARN(get_node()->get_logger(),
        "Commanded step 'x: %.2f y: %.2f z: %.2f angular: %.2f' exceeded limits, clamped to 'x: %.2f y: %.2f "
        "z: "
        "%.2f angular: %.2f'",
        step[0], step[1], step[2], step[3], clamped_step[0], clamped_step[1], clamped_step[2], clamped_step[3]);
    }

    return clamped_step;
  }

  void QuinticWalk::jointStateCb(const sensor_msgs::msg::JointState::SharedPtr msg) {
    // Can be called through step() (python wrapper) or before configure finished
    if (!msg || !current_state_) {
      return;
    }
    const std::vector<std::string>& names = msg->name;
    const std::vector<double>& goals = msg->position;
    // A JointState may carry fewer positions than names (e.g. effort-only messages)
    const size_t n = std::min(names.size(), goals.size());
    const auto& model = current_state_->getRobotModel();
    for (size_t i = 0; i < n; i++) {
      // Joints that are not in the MoveIt model (other robots, sensors) would dereference a null JointModel
      if (!model->hasJointModel(names[i])) {
        continue;
      }
      // besides its name, this method only changes a single joint position...
      current_state_->setJointPositions(names[i], &goals[i]);
    }

    // compute the effort that is currently on the flying leg to check if it has ground contact
    // only if we have the necessary data
    if (msg->effort.size() == msg->name.size()) {
      double effort_sum = 0;
      const std::vector<std::string>& fly_joint_names =
        (walk_engine_->isLeftSupport()) ? ik_->getRightLegJointNames() : ik_->getLeftLegJointNames();
      for (size_t i = 0; i < names.size(); i++) {
        // add effort on this joint to sum, if it is part of the flying leg
        if (std::find(fly_joint_names.begin(), fly_joint_names.end(), names[i]) != fly_joint_names.end()) {
          effort_sum = effort_sum + abs(msg->effort[i]);
        }
      }
      current_fly_effort_ = effort_sum;
    }
    else {
      RCLCPP_WARN_ONCE(node_->get_logger(),
        "Joint states have no effort information. Phase reset based on this will not work.");
    }
  }

  void QuinticWalk::imuCb(const sensor_msgs::msg::Imu::SharedPtr msg) {
    double roll, pitch, yaw;

    // the incoming geometry_msgs::msg::Quaternion is transformed to a tf2::Quaternion
    tf2::Quaternion quat;
    tf2::convert(msg->orientation, quat);
    // the tf2::Quaternion has a method to access roll pitch and yaw

    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

    Eigen::Quaterniond imu_orientation_eigen = Eigen::Quaterniond(quat.w(), quat.x(), quat.y(), quat.z());
    rot_conv::FusedAngles imu_fused = rot_conv::FusedFromQuat(imu_orientation_eigen);

    current_trunk_fused_pitch_ = imu_fused.fusedPitch;
    current_trunk_fused_roll_ = imu_fused.fusedRoll;

    // get angular velocities
    double roll_vel = msg->angular_velocity.x;
    double pitch_vel = msg->angular_velocity.y;

    // Calculate ema (exponential moving average) of y (sideways) acceleration in a time-independet manner
    if (last_imu_measurement_time_) {
      auto time_delta = rclcpp::Time(msg->header.stamp) - last_imu_measurement_time_.value();
      // Clamp time_delta to non-negative and tau > 0 to avoid division by zero / invalid alpha
      double tau = config_.node.imu_y_acc_tau;
      if (tau <= 0.0) {
        // skip EMA update when tau is zero or negative
        last_imu_measurement_time_ = rclcpp::Time(msg->header.stamp);
        return;
      }
      double exponent_in_s = -time_delta.nanoseconds() / (tau * 1e9);
      // Clamp exponent to reasonable range to avoid alpha becoming negative or inf
      if (exponent_in_s < -100.0) exponent_in_s = -100.0;
      if (exponent_in_s > 100.0) exponent_in_s = 100.0;
      double alpha = 1 - std::exp(exponent_in_s);

      imu_y_acc = msg->linear_acceleration.y * alpha + imu_y_acc * (1 - alpha);
    }
    else {
      imu_y_acc = msg->linear_acceleration.y;
    }

    if (config_.node.stability_stop.imu.active) {
      // compute the pitch offset to the currently wanted pitch of the engine
      double wanted_pitch = walk_engine_->getWantedTrunkPitch();

      // Get the sub struct of the imu stability stop config
      auto params = config_.node.stability_stop.imu;

      // Check if we have to stop the walk
      double pitch_delta = pitch - wanted_pitch;
      if (abs(roll) > params.roll.threshold or abs(pitch_delta) > params.pitch.threshold or
        abs(pitch_vel) > params.pitch.vel_threshold or abs(roll_vel) > params.roll.vel_threshold) {
        walk_engine_->requestPause();
        if (abs(roll) > params.roll.threshold) {
          RCLCPP_WARN(node_->get_logger(), "imu roll angle stop");
        }
        else if (abs(pitch_delta) > params.pitch.threshold) {
          RCLCPP_WARN(node_->get_logger(), "imu pitch angle stop");
        }
        else if (abs(pitch_vel) > params.pitch.vel_threshold) {
          RCLCPP_WARN(node_->get_logger(), "imu roll vel stop");
        }
        else {
          RCLCPP_WARN(node_->get_logger(), "imu pitch vel stop");
        }
      }
    }
    // Store the timestamp
    last_imu_measurement_time_ = msg->header.stamp;
  }

  void QuinticWalk::stepCb(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    current_request_.linear_orders = { msg->linear.x, msg->linear.y, msg->linear.z };
    current_request_.angular_z = msg->angular.z;
    current_request_.single_step = true;
    current_request_.stop_walk = true;
    got_new_goals_ = true;
  }

  void QuinticWalk::cmdVelCb(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    got_new_goals_ = true;
    current_request_.single_step = false;

    // we use only 3 values from the twist messages, as the robot is not capable of jumping or spinning around its
    // other axis.

    // the engine expects orders in [m] not [m/s]
    auto step = get_step_from_vel(msg);
    current_request_.linear_orders = { step[0], step[1], step[2] };
    current_request_.angular_z = step[3];

    // If the twist is effectively zero, treat as stop to prevent marching in place.
    // Otherwise respect the angular.x stop command for explicit stop signals.
    double lin_abs = std::max({std::abs(msg->linear.x), std::abs(msg->linear.y), std::abs(msg->linear.z)});
    double ang_abs = std::max({std::abs(msg->angular.x), std::abs(msg->angular.y), std::abs(msg->angular.z)});
    bool is_zero_twist = (lin_abs < 1e-3 && ang_abs < 1e-3);
    current_request_.stop_walk = is_zero_twist || (msg->angular.x != 0);
  }

  void QuinticWalk::checkPhaseRestAndReset()
  {
    /**
     * This method checks if the foot made contact to the ground and ends the step earlier by resetting the phase
     ("phase reset") or lets the robot rest until it makes ground contact ("phase rest").
     */
    double phase = walk_engine_->getPhase();
    // Check if we are in the correct point of the phase to do a phase reset
    // Phase has to be far enough (almost at end of step) so that the foot has already lifted from the ground
    // otherwise we will always do phase reset in the beginning of the step
    double min_phase_single_step = config_.node.phase_reset.min_phase / 2;
    if ((phase > min_phase_single_step and phase < 0.5) or (phase > 0.5 + min_phase_single_step))
    {
      // Check if one of our phase reset conditions is met
      if ((config_.node.phase_reset.foot_pressure.active and
        current_fly_pressure_ > config_.node.phase_reset.foot_pressure.ground_min_pressure) or
        (config_.node.phase_reset.effort.active and
          current_fly_effort_ > config_.node.phase_reset.effort.joint_min_effort) or
        (config_.node.phase_reset.imu.active and
          std::abs(imu_y_acc) < config_.node.phase_reset.imu.y_acceleration_threshold))
      {
        // Manually end the step
        // This may end a step earlier than the engine would do it
        // But it can also lengthen the step, as the engine will not end the step by itself if a phase reset is active
        walk_engine_->endStep();
      }
    }
  }

  void QuinticWalk::robotStateCb(const yantra_msgs::msg::RobotControlState::SharedPtr msg)
  {
    if (msg->state == yantra_msgs::msg::RobotControlState::WALKING_INIT &&
      robot_state_ != yantra_msgs::msg::RobotControlState::WALKING_INIT) {
      init_started_ = false;
      init_elapsed_s_ = 0.0;
      init_position_ = true;
      getup_active_ = false;
    } else if (msg->state == yantra_msgs::msg::RobotControlState::GETTING_UP &&
      robot_state_ != yantra_msgs::msg::RobotControlState::GETTING_UP) {
      getup_active_ = false;
    }
    robot_state_ = msg->state;
  }

  void QuinticWalk::kickCb(const std_msgs::msg::Bool::SharedPtr msg)
  {
    walk_engine_->requestKick(msg->data);
  }

  nav_msgs::msg::Odometry QuinticWalk::getOdometry()
  {
    // odometry to trunk is transform to support foot * transform from support to trunk
    tf2::Transform support_foot_tf;
    if (walk_engine_->isLeftSupport()) {
      support_foot_tf = walk_engine_->getLeft();
    }
    else {
      support_foot_tf = walk_engine_->getRight();
    }

    tf2::Transform odom_to_trunk = support_foot_tf * current_response_.support_foot_to_trunk;
    tf2::Vector3 pos = odom_to_trunk.getOrigin();
    geometry_msgs::msg::Quaternion quat_msg;
    tf2::Quaternion quat_normalized = odom_to_trunk.getRotation().normalize();
    quat_msg.x = quat_normalized.x();
    quat_msg.y = quat_normalized.y();
    quat_msg.z = quat_normalized.z();
    quat_msg.w = quat_normalized.w();

    rclcpp::Time current_time = node_->get_clock()->now();

    // send the odometry as message
    odom_msg_.header.stamp = current_time;
    odom_msg_.header.frame_id = config_.node.tf.odom_frame;
    odom_msg_.child_frame_id = config_.node.tf.base_link_frame;
    odom_msg_.pose.pose.position.x = pos[0];
    odom_msg_.pose.pose.position.y = pos[1];
    odom_msg_.pose.pose.position.z = pos[2];
    odom_msg_.pose.pose.orientation = quat_msg;

    geometry_msgs::msg::Twist twist;
    double x_multiplier = config_.node.x_speed_multiplier;
    double y_multiplier = config_.node.y_speed_multiplier;
    double yaw_multiplier = config_.node.yaw_speed_multiplier;
    // Guard against zero multipliers to avoid inf/NaN in odometry
    if (x_multiplier == 0.0) x_multiplier = 1.0;
    if (y_multiplier == 0.0) y_multiplier = 1.0;
    if (yaw_multiplier == 0.0) yaw_multiplier = 1.0;
    twist.linear.x = current_request_.linear_orders[0] * walk_engine_->getFreq() * 2 / x_multiplier;
    twist.linear.y = current_request_.linear_orders[1] * walk_engine_->getFreq() / y_multiplier;
    twist.linear.z = current_request_.linear_orders[2] * walk_engine_->getFreq() * 2;
    twist.angular.z = current_request_.angular_z * walk_engine_->getFreq() * 2 / yaw_multiplier;

    odom_msg_.twist.twist = twist;

    // Publish the debug odometry transform so that the odom frame exists (e.g. in Gazebo).
    // The child frame must be the root of the robot TF tree ("base_link"), not
    // config_.node.tf.base_link_frame: body_link is already a fixed child of base_link,
    // so using it here would give body_link two parents. Disabled by default so that an
    // odometry fuser (e.g. robot_localization in a_command_center) remains the single
    // publisher of odom -> base_link on the real robot.
    if (config_.node.publish_odom_tf) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = current_time;
      transform.header.frame_id = config_.node.tf.odom_frame;
      transform.child_frame_id = "base_link";
      transform.transform.translation.x = pos[0];
      transform.transform.translation.y = pos[1];
      transform.transform.translation.z = pos[2];
      transform.transform.rotation = quat_msg;

      tf_broadcaster->sendTransform(transform);
    }

    return odom_msg_;
  }

  void QuinticWalk::initializeEngine()
  {
    walk_engine_->reset();
  }

  WalkEngine* QuinticWalk::getEngine()
  {
    return walk_engine_.get();
  }

  WalkIK* QuinticWalk::getIk()
  {
    return ik_.get();
  }

  moveit::core::RobotModelPtr* QuinticWalk::get_kinematic_model()
  {
    return &kinematic_model_;
  }

  double QuinticWalk::getTimerFreq()
  {
    return config_.node.engine_freq;
  }


  bool QuinticWalk::readJointState(const std::string& joint_name, double& value) {
    auto it = joint_map_.find(joint_name);
    if (it == joint_map_.end() || it->second >= state_interfaces_.size()) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "No claimed state interface for joint '%s', skipping", joint_name.c_str());
      return false;
    }
    value = state_interfaces_[it->second].get_value();
    return std::isfinite(value);
  }

  bool QuinticWalk::writeJointCommand(const std::string& joint_name, double value) {
    if (!std::isfinite(value)) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "Non-finite command for joint '%s', skipping", joint_name.c_str());
      return false;
    }
    auto it = joint_map_.find(joint_name);
    if (it == joint_map_.end() || it->second >= command_interfaces_.size()) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "No claimed command interface for joint '%s' (IK/URDF name mismatch?), skipping", joint_name.c_str());
      return false;
    }
    (void)command_interfaces_[it->second].set_value(value);
    return true;
  }

  void QuinticWalk::move_smoother(double& buffer, double current, double target) {
    // Remaining steps approximated from remaining init duration; kept for backward-compatible API.
    const double rem_s = std::max(0.0, init_duration_s_ - init_elapsed_s_);
    const int remaining = static_cast<int>(std::round(rem_s * config_.node.engine_freq));
    if (remaining < 1) {
      buffer = target;
    }
    else {
      buffer += (target - current) / remaining;
    }
  }

  void QuinticWalk::startGetupSequence(bool prone)
  {
    getup_sequence_.clear();
    getup_idx_ = 0;
    getup_elapsed_s_ = 0.0;
    getup_active_ = true;
    getup_start_pos_.assign(joint_size_, 0.0);
    for (size_t i = 0; i < joint_size_; ++i) {
      double current = 0.0;
      if (readJointState(joint_names_[i], current)) {
        getup_start_pos_[i] = current;
      }
    }

    const double arm_el = config_.node.arm_swing_enabled ? (35.0 * M_PI / 180.0) : 0.0;
    auto stand_ready = GetupKeyframe{ 1.2, {
      {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
      {"l_hip_roll", -0.077}, {"r_hip_roll", 0.077},
      {"l_ank_roll", -0.077}, {"r_ank_roll", 0.077},
      {"l_hip_pitch", -0.335}, {"r_hip_pitch", 0.335},
      {"l_knee", 1.214}, {"r_knee", -1.214},
      {"l_ank_pitch", 0.959}, {"r_ank_pitch", -0.959},
      {"l_sho_pitch", 0.0}, {"r_sho_pitch", 0.0},
      {"l_sho_roll", 0.0}, {"r_sho_roll", 0.0},
      {"l_el", -arm_el}, {"r_el", arm_el},
    }};

    if (prone) {
      getup_sequence_.push_back({ 1.1, {
        {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
        {"l_hip_roll", -0.05}, {"r_hip_roll", 0.05},
        {"l_ank_roll", -0.05}, {"r_ank_roll", 0.05},
        {"l_hip_pitch", 0.0}, {"r_hip_pitch", 0.0},
        {"l_knee", 0.0}, {"r_knee", 0.0},
        {"l_ank_pitch", 0.0}, {"r_ank_pitch", 0.0},
        {"l_sho_pitch", -1.35}, {"r_sho_pitch", 1.35},
        {"l_sho_roll", -0.25}, {"r_sho_roll", -0.25},
        {"l_el", -0.30}, {"r_el", 0.30},
      }});
      getup_sequence_.push_back({ 1.2, {
        {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
        {"l_hip_roll", -0.10}, {"r_hip_roll", 0.10},
        {"l_ank_roll", -0.10}, {"r_ank_roll", 0.10},
        {"l_hip_pitch", -1.35}, {"r_hip_pitch", 1.35},
        {"l_knee", 2.10}, {"r_knee", -2.10},
        {"l_ank_pitch", 1.15}, {"r_ank_pitch", -1.15},
        {"l_sho_pitch", -0.75}, {"r_sho_pitch", 0.75},
        {"l_sho_roll", -0.25}, {"r_sho_roll", -0.25},
        {"l_el", -0.10}, {"r_el", 0.10},
      }});
      getup_sequence_.push_back({ 1.3, {
        {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
        {"l_hip_roll", -0.08}, {"r_hip_roll", 0.08},
        {"l_ank_roll", -0.08}, {"r_ank_roll", 0.08},
        {"l_hip_pitch", -1.15}, {"r_hip_pitch", 1.15},
        {"l_knee", 1.85}, {"r_knee", -1.85},
        {"l_ank_pitch", 1.10}, {"r_ank_pitch", -1.10},
        {"l_sho_pitch", -1.25}, {"r_sho_pitch", 1.25},
        {"l_sho_roll", -0.15}, {"r_sho_roll", -0.15},
        {"l_el", -arm_el}, {"r_el", arm_el},
      }});
    } else {
      getup_sequence_.push_back({ 1.1, {
        {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
        {"l_hip_roll", -0.08}, {"r_hip_roll", 0.08},
        {"l_ank_roll", -0.08}, {"r_ank_roll", 0.08},
        {"l_hip_pitch", -0.80}, {"r_hip_pitch", 0.80},
        {"l_knee", 1.60}, {"r_knee", -1.60},
        {"l_ank_pitch", 0.90}, {"r_ank_pitch", -0.90},
        {"l_sho_pitch", -1.40}, {"r_sho_pitch", 1.40},
        {"l_sho_roll", -0.25}, {"r_sho_roll", -0.25},
        {"l_el", -arm_el}, {"r_el", arm_el},
      }});
      getup_sequence_.push_back({ 1.2, {
        {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
        {"l_hip_roll", -0.10}, {"r_hip_roll", 0.10},
        {"l_ank_roll", -0.10}, {"r_ank_roll", 0.10},
        {"l_hip_pitch", -1.45}, {"r_hip_pitch", 1.45},
        {"l_knee", 2.05}, {"r_knee", -2.05},
        {"l_ank_pitch", 1.15}, {"r_ank_pitch", -1.15},
        {"l_sho_pitch", 0.85}, {"r_sho_pitch", -0.85},
        {"l_sho_roll", -0.25}, {"r_sho_roll", -0.25},
        {"l_el", -0.15}, {"r_el", 0.15},
      }});
      getup_sequence_.push_back({ 1.3, {
        {"l_hip_yaw", 0.0}, {"r_hip_yaw", 0.0},
        {"l_hip_roll", -0.08}, {"r_hip_roll", 0.08},
        {"l_ank_roll", -0.08}, {"r_ank_roll", 0.08},
        {"l_hip_pitch", -1.20}, {"r_hip_pitch", 1.20},
        {"l_knee", 1.85}, {"r_knee", -1.85},
        {"l_ank_pitch", 1.10}, {"r_ank_pitch", -1.10},
        {"l_sho_pitch", -1.35}, {"r_sho_pitch", 1.35},
        {"l_sho_roll", -0.15}, {"r_sho_roll", -0.15},
        {"l_el", -arm_el}, {"r_el", arm_el},
      }});
    }
    getup_sequence_.push_back(stand_ready);
    RCLCPP_INFO(node_->get_logger(), "Starting %s get-up sequence (%zu stages)",
      prone ? "prone" : "supine", getup_sequence_.size());
  }

  void QuinticWalk::stepGetupSequence(double dt)
  {
    if (!getup_active_) {
      startGetupSequence(current_trunk_fused_pitch_ >= 0.0);
    }
    if (getup_idx_ >= getup_sequence_.size()) {
      getup_active_ = false;
      init_started_ = false;
      init_elapsed_s_ = 0.0;
      init_position_ = true;
      robot_state_ = yantra_msgs::msg::RobotControlState::WALKING_INIT;
      return;
    }

    const auto& kf = getup_sequence_[getup_idx_];
    getup_elapsed_s_ += dt;
    const double dur = std::max(0.05, kf.duration_s);
    const double progress = std::min(1.0, getup_elapsed_s_ / dur);
    const double alpha = 0.5 * (1.0 - std::cos(M_PI * progress));

    for (size_t i = 0; i < joint_size_; ++i) {
      auto it = kf.targets.find(joint_names_[i]);
      const double target = (it != kf.targets.end()) ? it->second : getup_start_pos_[i];
      const double cmd = getup_start_pos_[i] + alpha * (target - getup_start_pos_[i]);
      writeJointCommand(joint_names_[i], cmd);
    }

    if (progress >= 1.0) {
      // Carry completed stage target into next stage start for C1 continuity
      for (size_t i = 0; i < joint_size_; ++i) {
        auto it = kf.targets.find(joint_names_[i]);
        if (it != kf.targets.end()) {
          getup_start_pos_[i] = it->second;
        }
      }
      ++getup_idx_;
      getup_elapsed_s_ = 0.0;
      if (getup_idx_ >= getup_sequence_.size()) {
        getup_active_ = false;
        init_started_ = false;
        init_elapsed_s_ = 0.0;
        init_position_ = true;
        robot_state_ = yantra_msgs::msg::RobotControlState::WALKING_INIT;
        RCLCPP_INFO(node_->get_logger(), "Get-up sequence finished; transitioning to WALKING_INIT");
      }
    }
  }

  controller_interface::CallbackReturn QuinticWalk::on_activate(const rclcpp_lifecycle::State& /*previous_state*/)
  {
    // Handle controller restarts and dynamic parameter updating
    walk_engine_->reset();
    stabilizer_->reset();
    first_run_ = true;

    // Seed every claimed command interface with current state so activation does not snap.
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      double current = 0.0;
      if (readJointState(joint_names_[i], current)) {
        writeJointCommand(joint_names_[i], current);
      }
    }

    init_duration_s_ = 1.5;
    init_elapsed_s_ = 0.0;
    init_started_ = false;
    init_start_pos_.assign(joint_size_, 0.0);
    init_target_pos_.assign(joint_size_, 0.0);
    init_position_ = true;
    getup_active_ = false;
    robot_state_ = yantra_msgs::msg::RobotControlState::WALKING_INIT;
    return CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn QuinticWalk::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/)
  {
    return CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn QuinticWalk::on_cleanup(const rclcpp_lifecycle::State& previous_state)
  {
    // Callback function for cleanup transition
    // ...
    return CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn QuinticWalk::on_shutdown(const rclcpp_lifecycle::State& previous_state)
  {
    // Callback function for shutdown transition
    // ...
    return CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn QuinticWalk::on_error(const rclcpp_lifecycle::State& previous_state)
  {
    // Callback function for erroneous transition
    // ...
    return CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration QuinticWalk::command_interface_configuration() const
  {
    // claim command interface only for the specified joints
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto& joint_name : joint_names_)
    {
      config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    }
    return config;
  }

  controller_interface::InterfaceConfiguration QuinticWalk::state_interface_configuration() const
  {
    // claim state interface only for the specified joints
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto& joint_name : joint_names_)
    {
      config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    }

    return config;
  }

  controller_interface::return_type QuinticWalk::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
    // Get up to date parameters
    updateParams();

    // std::cout << "=====================update=====================" << std::endl;

    double dt = getTimeDelta();
    const double dt_clamped = std::clamp(dt, 0.0, 0.05);
    // necessary as timer in simulation does not work correctly https://github.com/ros2/rclcpp/issues/465
    if (dt != 0.0) {

      if (robot_state_ == yantra_msgs::msg::RobotControlState::FALLING ||
        robot_state_ == yantra_msgs::msg::RobotControlState::FALLEN ||
        robot_state_ == yantra_msgs::msg::RobotControlState::HARDWARE_PROBLEM) {
        // Robot fell or hit hardware fault: reset walk engine cleanly and stop commanding new gait targets.
        walk_engine_->reset();
        stabilizer_->reset();
        getup_active_ = false;
      }
      else if (robot_state_ == yantra_msgs::msg::RobotControlState::GETTING_UP) {
        walk_engine_->reset();
        stabilizer_->reset();
        stepGetupSequence(dt_clamped);
      }
      else {
        // we don't want to walk, even if we have orders, if we are not in the right state
        /* Our robots will soon^TM be able to sit down and stand up autonomously, when sitting down the motors are
         * off but will turn on automatically which is why MOTOR_OFF is a valid walkable state. */
         // TODO Figure out a better way than having integration knowledge that HCM will play an animation to stand up
        current_request_.walkable_state = robot_state_ == yantra_msgs::msg::RobotControlState::CONTROLLABLE ||
          robot_state_ == yantra_msgs::msg::RobotControlState::WALKING ||
          robot_state_ == yantra_msgs::msg::RobotControlState::MOTOR_OFF;

        // reset when we start walking, otherwise PID controller will use old I value
        if ((last_request_.linear_orders[0] == 0 && last_request_.linear_orders[1] == 0 &&
          last_request_.angular_z == 0) &&
          (current_request_.linear_orders[0] != 0 || current_request_.linear_orders[1] != 0 ||
            current_request_.angular_z != 0)) {
          stabilizer_->reset();
        }
        last_request_ = current_request_;

        // perform all the actual calculations
        if (robot_state_ == yantra_msgs::msg::RobotControlState::WALKING_INIT) {
          // Time-based cosine blend from live joint states to standing pose (legs + ready arms),
          // consistent across 75 Hz, 125 Hz, and 200 Hz update rates.
          yantra_msgs::msg::JointCommand joint_goals = initial_position(dt);

          if (!init_started_) {
            init_started_ = true;
            init_elapsed_s_ = 0.0;
            init_start_pos_.assign(joint_size_, 0.0);
            init_target_pos_.assign(joint_size_, 0.0);
            for (size_t i = 0; i < joint_size_; ++i) {
              double current = 0.0;
              if (readJointState(joint_names_[i], current)) {
                init_start_pos_[i] = current;
                init_target_pos_[i] = current;
              }
            }
            const size_t n_init = std::min(joint_goals.joint_names.size(), joint_goals.positions.size());
            for (size_t i = 0; i < n_init; ++i) {
              auto it = joint_map_.find(joint_goals.joint_names[i]);
              if (it != joint_map_.end()) {
                init_target_pos_[it->second] = joint_goals.positions[i];
              }
            }
            auto set_arm_target = [&](const std::string& name, double val) {
              auto it = joint_map_.find(name);
              if (it != joint_map_.end()) {
                init_target_pos_[it->second] = val;
              }
            };
            const double arm_el = config_.node.arm_swing_enabled ? (35.0 * M_PI / 180.0) : 0.0;
            set_arm_target("r_sho_pitch", 0.0);
            set_arm_target("l_sho_pitch", 0.0);
            set_arm_target("r_sho_roll", 0.0);
            set_arm_target("l_sho_roll", 0.0);
            set_arm_target("r_el", arm_el);
            set_arm_target("l_el", -arm_el);
          }

          init_elapsed_s_ += dt_clamped;
          const double progress = std::min(1.0, init_elapsed_s_ / std::max(0.05, init_duration_s_));
          const double alpha = 0.5 * (1.0 - std::cos(M_PI * progress));
          for (size_t i = 0; i < joint_size_; ++i) {
            const double cmd = init_start_pos_[i] + alpha * (init_target_pos_[i] - init_start_pos_[i]);
            writeJointCommand(joint_names_[i], cmd);
          }

          pub_controller_command_->publish(joint_goals);
          if (progress >= 1.0) {
            init_position_ = false;
            init_started_ = false;
            robot_state_ = yantra_msgs::msg::RobotControlState::CONTROLLABLE;
          }
        }
        else {
          yantra_msgs::msg::JointCommand joint_goals = step(dt);

          if (walk_engine_->getState() != WalkState::IDLE) {
            pub_controller_command_->publish(joint_goals);
            init_position_ = false;

            // Pass the IK output (leg joints only) to the hardware interface, looked up by name.
            // Iterate over what IK actually returned so an empty/short result can never index out of bounds.
            const size_t n_goals = std::min(joint_goals.joint_names.size(), joint_goals.positions.size());
            for (size_t i = 0; i < n_goals; ++i) {
              writeJointCommand(joint_goals.joint_names[i], joint_goals.positions[i]);
            }
            // set command for the hands
            double r_sho_pitch;
            double l_sho_pitch;
            walk_engine_->computeArmAngle(r_sho_pitch, l_sho_pitch);
            if (config_.node.arm_swing_enabled) {
              // Arm swing cancels yaw torque at speed, which also eases heading hold.
              writeJointCommand("r_sho_pitch", r_sho_pitch);
              writeJointCommand("l_sho_pitch", l_sho_pitch);
              // Natural ~35 deg forward elbow bend (r_el axis 0 -1 0, l_el axis 0 1 0)
              writeJointCommand("r_el", 35.0 * M_PI / 180.0);
              writeJointCommand("l_el", -35.0 * M_PI / 180.0);
            }

            // RCLCPP_INFO(node_->get_logger(), "r_sho_pitch: %.2f, l_sho_pitch: %.2f", r_sho_pitch, l_sho_pitch);

            // publish current support state
            biped_interfaces::msg::Phase support_state;
            if (walk_engine_->isDoubleSupport()) {
              support_state.phase = biped_interfaces::msg::Phase::DOUBLE_STANCE;
            }
            else if (walk_engine_->isLeftSupport()) {
              support_state.phase = biped_interfaces::msg::Phase::LEFT_STANCE;
            }
            else {
              support_state.phase = biped_interfaces::msg::Phase::RIGHT_STANCE;
            }
            // publish if foot changed
            if (current_support_foot_ != support_state.phase) {
              support_state.header.stamp = node_->get_clock()->now();
              pub_support_->publish(support_state);
              current_support_foot_ = support_state.phase;
            }
          }
        }
      }
      // always publish odometry to not confuse odometry fuser
      // (also broadcasts odom -> base_link before the debug visualizer runs)
      pub_odometry_->publish(getOdometry());
      // engine state for external supervisors (heading hold / turning)
      std_msgs::msg::Int32 walk_status;
      walk_status.data = static_cast<int>(walk_engine_->getState());
      pub_walk_status_->publish(walk_status);
      // publish debug information
      if (config_.node.debug_active) {
        publish_debug();
      }
    }

    return controller_interface::return_type::OK;
  }

}  // namespace quintic_walk
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(quintic_walk::QuinticWalk, controller_interface::ControllerInterface)
