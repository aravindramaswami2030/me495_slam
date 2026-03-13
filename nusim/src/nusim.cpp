/// \file
/// \brief Sets up simulator for turtlebot3_burger robot.
///
/// @section PARAMETERS:
///   rate (double): Simulation update rate in Hz. Default is 100.0 Hz.
///   x0 (double): Initial x position of the robot in the world frame. Default is 0.0.
///   y0 (double): Initial y position of the robot in the world frame. Default is 0.0.
///   theta0 (double): Initial orientation of the robot in radians. Default is 0.0.
///   arena_x (double): Length of the arena in the x-direction. Default is 5.0.
///   arena_y (double): Length of the arena in the y-direction. Default is 5.0.
///   obstacles.x (std::vector<double>): x positions of circular obstacles in the world frame.
///   obstacles.y (std::vector<double>): y positions of circular obstacles in the world frame.
///   obstacles.r (double): Radius of circular obstacles (all must be the same).
///   motor_cmd_per_rad_sec (double): Conversion between motor command units and rad/s.
///       Default is 41.6666666667 mcu/rad/s.
///   encoder_ticks_per_rad (double): Conversion between encoder ticks and radians.
///       Default is 651.898646904 ticks/rad.
///   track_width (double): Distance between left and right wheels. Default is 0.033 m.
///   wheel_radius (double): Radius of the wheels. Default is 0.16 m.
///   input_noise (double): Variance of Gaussian noise applied to wheel velocity commands.
///   slip_fraction (double): Uniform slip fraction applied multiplicatively to wheel motion.
///   basic_sensor_variance (double): Variance of Gaussian noise applied to relative obstacle observations.
///   max_range (double): Maximum detection range for fake landmark sensor. 
///   collision_radius (double): Radius used for robot-obstacle collision detection. Default is 0.11m.
///   laser_min_range (double): Minimum valid laser scan range. Default is 0.12m.
///   laser_max_range (double): Maximum valid laser scan range. Default is 3.5m.
///   angle_increment (double): Angular increment between laser beams (radians). Default is 1 deg
///   laser_samples (int): Number of laser beams per scan. Default is 360
///   laser_resolution (double): Laser angular resolution scaling factor. Default is 1.0.
///   laser_noise (double): Variance of Gaussian noise added to laser range measurements.
///   draw_only (bool): Only draws the walls and obstacles if this parameter is set to true. Default is False. 
///
/// @section PUBLISHES:
///   ~/timestep (std_msgs::msg::UInt64): Current simulation timestep.
///   ~/real_walls (visualization_msgs::msg::MarkerArray): Visualization of arena walls.
///   ~/real_obstacles (visualization_msgs::msg::MarkerArray): Visualization of ground-truth obstacles.
///   /fake_sensor (visualization_msgs::msg::MarkerArray): Noisy relative landmark detections.
///   red/sensor_data (nuturtlebot_msgs::msg::SensorData): Simulated encoder sensor data.
///   lidar (sensor_msgs::msg::LaserScan): Simulated laser scan. 
///   /true_path (nav_msgs::msg::Path): True robot trajectory.
///   tf2 broadcaster (tf2_ros::TransformBroadcaster): Broadcasts transform between
///       nusim/world and red/base_footprint.
///
/// @section SUBSCRIBES:
///   red/wheel_cmd (nuturtlebot_msgs::msg::WheelCommands): Simulated wheel velocity commands.
///
/// @section SERVERS:
///   ~/reset (std_srvs::srv::Empty): Resets the simulator to its initial state.
///

#include <chrono>
#include <memory>
#include <string>
#include <format>
#include <vector>
#include <stdexcept>
#include <random>
#include <cmath>
#include <numbers>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_srvs/srv/empty.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "nuturtlebot_msgs/msg/sensor_data.hpp"
#include "turtlelib/diff_drive.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

class NuSimulator : public rclcpp::Node
{
public:
  /// \brief Constructs the NuSimulator node
  ///
  /// Initializes ROS parameters, publishers, services, timers, and TF broadcasters.
  /// Publishes the arena walls and obstacles upon startup.
  /// Sets the initial pose of the robot.
  /// Publishes fake relative sensor measurements and true robot path 
  NuSimulator()
  : Node("nusimulator"), timestep(0), dd_robot(0.0, 0.0)
  {
    // get all ros parameters
    rate = declare_parameter("rate", 100.0);
    x0 = declare_parameter("x0", 0.0);
    y0 = declare_parameter("y0", 0.0);
    theta0 = declare_parameter("theta0", 0.0);
    arena_x = declare_parameter("arena_x", 5.0);
    arena_y = declare_parameter("arena_y", 5.0);
    obstacle_x = declare_parameter<std::vector<double>>("obstacles.x", std::vector<double>{});
    obstacle_y = declare_parameter<std::vector<double>>("obstacles.y", std::vector<double>{});
    obstacle_r = declare_parameter<double>("obstacles.r", 0.0);
    motor_conv = declare_parameter("motor_cmd_per_rad_sec", 41.6666666667);
    encoder_conv = declare_parameter("encoder_ticks_per_rad", 651.898646904);
    track_width = declare_parameter<double>("track_width", 0.033);
    wheel_radius = declare_parameter<double>("wheel_radius", 0.16);
    input_noise = declare_parameter("input_noise", 0.05);
    slip_fraction = declare_parameter("slip_fraction", 0.5);
    basic_sensor_variance = declare_parameter("basic_sensor_variance", 0.01);
    max_range = declare_parameter("max_range", 0.5);
    collision_radius = declare_parameter("collision_radius", 0.11);
    min_laser_range = declare_parameter("laser_min_range", 0.120);
    max_laser_range = declare_parameter("laser_max_range", 3.5);
    angle_increment = declare_parameter("angle_increment", 0.0174533);
    laser_samples = declare_parameter("laser_samples", 360);
    laser_resolution = declare_parameter("laser_resolution", 1.0);
    noise_level = declare_parameter("laser_noise", 0.15);
    draw_only = declare_parameter("draw_only", "false");

    // set QoS profile to transient local
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.transient_local();
    qos.reliable();
    wall_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/real_walls", qos);
    obstacle_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/real_obstacles",
      qos);
    marker_obstacle_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("/fake_sensor", qos);
    robot_path_publisher_ = create_publisher<nav_msgs::msg::Path>("/true_path", 10);
    // ensure obstacle lists are valids
    if (obstacle_x.size() != obstacle_y.size()) {
      RCLCPP_ERROR_STREAM(get_logger(),
        "x and y lists for obstacle locations must be the same size");
      throw std::runtime_error("x and y lists for obstacle locations must be the same size");
    }
    // publish walls
    draw_walls();
    // publish obstacles
    draw_obstacles();
    if (draw_only == "false"){
      // setup true robot pose
      gt_pose.header.frame_id = "nusim/world";
      gt_pose.header.stamp = get_clock()->now();
      gt_pose.pose.position.x = x0;
      gt_pose.pose.position.y = y0;
      gt_pose.pose.position.z = 0;
      tf2::Quaternion q;
      q.setRPY(0, 0, theta0);
      gt_pose.pose.orientation = tf2::toMsg(q);
      // timer, publisher, reset service
      publisher_ = create_publisher<std_msgs::msg::UInt64>("~/timestep", 10);
      laser_publisher_ = create_publisher<sensor_msgs::msg::LaserScan>("lidar", 10);
      timer_ = create_timer(1.0s / rate, std::bind(&NuSimulator::timer_callback, this));
      marker_timer_ = create_timer(1.0s / 5, std::bind(&NuSimulator::marker_timer_callback, this));
      reset_service_ = create_service<std_srvs::srv::Empty>("~/reset",
          std::bind(&NuSimulator::reset_callback, this, std::placeholders::_1,
        std::placeholders::_2));
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      wheel_subscription_ = create_subscription<nuturtlebot_msgs::msg::WheelCommands>("red/wheel_cmd",
        10, std::bind(&NuSimulator::wheel_callback, this, std::placeholders::_1));
      sensor_publisher_ = create_publisher<nuturtlebot_msgs::msg::SensorData>("red/sensor_data", 10);
      dd_robot = turtlelib::DiffDrive(track_width, wheel_radius, turtlelib::WheelPosition(),
        turtlelib::RobotConfiguration(0.0, 0.0, 0.0));
      odom_wheel_pos = turtlelib::WheelPosition();
      //setup generators
      g_distribution = std::normal_distribution<double> (0.0, std::sqrt(input_noise));
      m_distribution = std::normal_distribution<double> (0.0, std::sqrt(basic_sensor_variance));
      u_distribution = std::uniform_real_distribution<double> (-slip_fraction, slip_fraction);
      l_distribution = std::normal_distribution<double> (0.0, std::sqrt(noise_level));
    }
  }

private:
  double timestep;
  double rate;
  double x0;
  double y0;
  double theta0;
  double arena_x;
  double arena_y;
  std::vector<double> obstacle_x;
  std::vector<double> obstacle_y;
  double obstacle_r;
  double motor_conv;
  double encoder_conv;
  double track_width;
  double wheel_radius;
  double left_wheel_speed = 0.0;
  double right_wheel_speed = 0.0;
  double input_noise;
  double slip_fraction;
  double basic_sensor_variance;
  double max_range;
  double collision_radius;
  double min_laser_range;
  double max_laser_range;
  double angle_increment;
  double laser_samples;
  double laser_resolution;
  double noise_level;
  std::string draw_only;
  // initialize random number generators
  unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
  std::mt19937 generator = std::mt19937(seed);
  std::normal_distribution<double> g_distribution;
  std::normal_distribution<double> m_distribution;
  std::uniform_real_distribution<double> u_distribution; 
  std::normal_distribution<double> l_distribution; 
  turtlelib::DiffDrive dd_robot;
  turtlelib::WheelPosition odom_wheel_pos;
  geometry_msgs::msg::PoseStamped gt_pose;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_service_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nuturtlebot_msgs::msg::WheelCommands>::SharedPtr wheel_subscription_;
  rclcpp::Publisher<nuturtlebot_msgs::msg::SensorData>::SharedPtr sensor_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr wall_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacle_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_obstacle_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr robot_path_publisher_;
  nuturtlebot_msgs::msg::WheelCommands current_wheel_cmd;
  std::vector<geometry_msgs::msg::PoseStamped> robot_path;


  /// \brief Publishes visualization markers for all obstacles in the arena
  ///
  /// Creates a MarkerArray consisting of cylindrical markers representing
  /// circular obstacles and publishes it on the ~/real_obstacles topic.
  void draw_obstacles()
  {
    auto obs_vec = std::vector<visualization_msgs::msg::Marker>();
    for(std::size_t i = 0; i < obstacle_x.size(); i++) {
      obs_vec.push_back(draw_cylinder(i + 4, obstacle_r, obstacle_x.at(i), obstacle_y.at(i), "nusim/world", std::vector<double> {1.0, 0.0, 0.0}, false, 0));
    }
    auto obs_marray = visualization_msgs::msg::MarkerArray();
    obs_marray.markers = obs_vec;
    obstacle_publisher_->publish(obs_marray);
  }

  /// \brief Publishes visualization markers for the arena walls
  ///
  /// Constructs four rectangular wall markers that bound the arena based on
  /// arena dimensions. The walls are centered around the origin
  /// and published once on the ~/real_walls topic.
  void draw_walls()
  {
    constexpr double wall_thickness = 0.125;
    auto coords1 = std::vector<double> {-arena_x / 2.0 - wall_thickness / 2.0, 0.0}; //left wall
    auto coords2 = std::vector<double> {arena_x / 2.0 + wall_thickness / 2.0, 0.0}; // right wall
    auto coords3 = std::vector<double> {0.0, arena_y / 2.0 + wall_thickness / 2.0}; // top wall
    auto coords4 = std::vector<double> {0.0, -arena_y / 2.0 - wall_thickness / 2.0}; // bottom wall
    auto w1 = draw_wall(0, wall_thickness, arena_y, coords1);
    auto w2 = draw_wall(1, wall_thickness, arena_y, coords2);
    auto w3 = draw_wall(2, arena_x + 2.0 * wall_thickness, wall_thickness, coords3);
    auto w4 = draw_wall(3, arena_x + 2.0 * wall_thickness, wall_thickness, coords4);
    auto wall_vec = std::vector<visualization_msgs::msg::Marker> {w1, w2, w3, w4};
    auto walls = visualization_msgs::msg::MarkerArray();
    walls.markers = wall_vec;
    wall_publisher_->publish(walls);
  }
  /// \brief Creates a visualization marker representing a single wall
  /// \param m_id Unique marker ID (no two markers in same ns can be same id)
  /// \param x_len x length of the wall
  /// \param y_len y length of the wall
  /// \param coords center of the wall in world frame
  /// \return A visualization_msgs::msg::Marker representing the wall
  visualization_msgs::msg::Marker draw_wall(
    int m_id, double x_len, double y_len,
    const std::vector<double> & coords)
  {
    auto m1 = visualization_msgs::msg::Marker();
    m1.header.frame_id = "nusim/world";
    m1.header.stamp = get_clock()->now();
    m1.id = m_id;
    m1.ns = "red";
    m1.type = visualization_msgs::msg::Marker::CUBE;
    m1.action = visualization_msgs::msg::Marker::ADD;
    m1.scale.x = x_len;
    m1.scale.y = y_len;
    m1.scale.z = 0.25;
    m1.pose.position.x = coords.at(0);
    m1.pose.position.y = coords.at(1);
    m1.pose.position.z = 0.125;
    m1.pose.orientation.x = 0.0;
    m1.pose.orientation.y = 0.0;
    m1.pose.orientation.z = 0.0;
    m1.pose.orientation.w = 1.0;
    m1.color.r = 1.0;
    m1.color.g = 0.0;
    m1.color.b = 0.0;
    m1.color.a = 1.0;
    return m1;
  }
  /// \brief Creates a visualization marker representing a cylindrical obstacle
  /// \param m_id Unique marker ID (no two markers in same ns can be same id)
  /// \param radius Radius of the cylindrical obstacle
  /// \param x x position of the obstacle center in the world frame
  /// \param y y position of the obstacle center in the world frame
  /// \return A visualization_msgs::msg::Marker representing the obstacle
  visualization_msgs::msg::Marker draw_cylinder(int m_id, double radius, double x, double y, std::string frame_id, std::vector<double> rgb, bool frame_lock, int marker_action)
  {
    auto c1 = visualization_msgs::msg::Marker();
    c1.header.frame_id = frame_id;
    c1.header.stamp = get_clock()->now();
    c1.id = m_id;
    c1.ns = "red";
    c1.type = visualization_msgs::msg::Marker::CYLINDER;
    c1.action = visualization_msgs::msg::Marker::ADD;
    c1.scale.x = radius * 2.0;
    c1.scale.y = radius * 2.0;
    c1.scale.z = 0.25;
    c1.pose.position.x = x;
    c1.pose.position.y = y;
    c1.pose.position.z = 0.125;
    c1.pose.orientation.x = 0.0;
    c1.pose.orientation.y = 0.0;
    c1.pose.orientation.z = 0.0;
    c1.pose.orientation.w = 1.0;
    c1.color.r = rgb.at(0);
    c1.color.g = rgb.at(1);
    c1.color.b = rgb.at(2);
    c1.color.a = 1.0;
    c1.frame_locked = frame_lock;
    c1.action = marker_action;
    return c1;
  }
  /// \brief Resets the simulator to its initial state
  void reset_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>)
  {

    timestep = 0.0;
    gt_pose.pose.position.x = x0;
    gt_pose.pose.position.y = y0;
    tf2::Quaternion q;
    q.setRPY(0, 0, theta0);
    gt_pose.pose.orientation = tf2::toMsg(q);
  }

  /// process wheel callbackj
  void wheel_callback(const nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg)
  {
    // no noise added if wheel is commanded to stop 
    if (std::abs(msg -> left_velocity) <= 1e-9) {
      left_wheel_speed = ((msg->left_velocity) / motor_conv);
    }
    // add gaussian noise to actual wheel speed that was commanded
    else {
      left_wheel_speed = ((msg->left_velocity) / motor_conv) + g_distribution(generator);
    }
    // no noise added if wheel is commanded to stop 
    if (std::abs(msg -> right_velocity) <= 1e-9) {
      right_wheel_speed = ((msg->right_velocity) / motor_conv);
    }
    // add gaussian noise to actual wheel speed that was commanded
    else {
      right_wheel_speed = ((msg->right_velocity) / motor_conv) + g_distribution(generator);
    }
  }

  /// \brief Advances the simulation and publishes state, time, tf information
  void timer_callback()
  {
    auto message = std_msgs::msg::UInt64();
    message.data = timestep;
    // RCLCPP_INFO_STREAM(get_logger(), std::format("{}", message.data));
    publisher_->publish(message);
    timestep += 1.0 / rate;
    // update true wheel position
    auto nphi_l = dd_robot.wheel_position().phi_l + left_wheel_speed * (1 + u_distribution(generator)) * 1.0 / rate;
    auto nphi_r = dd_robot.wheel_position().phi_r + right_wheel_speed * (1 + u_distribution(generator)) * 1.0 / rate;
    // update odom wheel position (without noise from slipping)
    odom_wheel_pos.phi_l += left_wheel_speed * 1.0/rate;
    odom_wheel_pos.phi_r += right_wheel_speed * 1.0/rate;
    dd_robot.forward_kinematics(turtlelib::WheelPosition(nphi_l, nphi_r));
    detect_collision();
    gt_pose.pose.position.x = dd_robot.robot_configuration().x;
    gt_pose.pose.position.y = dd_robot.robot_configuration().y;
    tf2::Quaternion q;
    q.setRPY(0, 0, dd_robot.robot_configuration().theta);
    gt_pose.pose.orientation = tf2::toMsg(q);
    gt_pose.header.stamp = get_clock()->now();
    gt_pose.header.frame_id = "nusim/world";
    auto sens_msg = nuturtlebot_msgs::msg::SensorData();
    sens_msg.stamp = gt_pose.header.stamp;
    sens_msg.left_encoder = odom_wheel_pos.phi_l * encoder_conv;
    sens_msg.right_encoder = odom_wheel_pos.phi_r * encoder_conv;
    sensor_publisher_->publish(sens_msg);
    // publish true robot position
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = gt_pose.header.stamp;
    t.header.frame_id = "nusim/world";
    t.child_frame_id = "red/base_footprint";
    t.transform.translation.x = gt_pose.pose.position.x;
    t.transform.translation.y = gt_pose.pose.position.y;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = gt_pose.pose.orientation.x;
    t.transform.rotation.y = gt_pose.pose.orientation.y;
    t.transform.rotation.z = gt_pose.pose.orientation.z;
    t.transform.rotation.w = gt_pose.pose.orientation.w;
    tf_broadcaster_->sendTransform(t);
    // publish path message
    robot_path.push_back(gt_pose);
    auto robot_path_msg = nav_msgs::msg::Path();
    robot_path_msg.header.frame_id = "nusim/world";
    robot_path_msg.header.stamp = get_clock() -> now();
    robot_path_msg.poses = robot_path;
    robot_path_publisher_ -> publish(robot_path_msg);
  }
  // publish relative markers
  void marker_timer_callback(){
    // scan lidar
    simulate_lidar();
    // pulish relative markers
    auto obs_vec = std::vector<visualization_msgs::msg::Marker>();
    for(std::size_t i = 0; i < obstacle_x.size(); i++) {
      try {
        auto input_pose = geometry_msgs::msg::PointStamped();
        input_pose.header.frame_id = "nusim/world";
        input_pose.header.stamp = rclcpp::Time(0);
        input_pose.point.x = obstacle_x.at(i);
        input_pose.point.y = obstacle_y.at(i);
        auto output_pose = tf_buffer_->transform(input_pose, "red/base_footprint");
        auto rel_x = output_pose.point.x + m_distribution(generator);
        auto rel_y = output_pose.point.y + m_distribution(generator);
        auto action = 0;
        if (std::sqrt((rel_x * rel_x + rel_y * rel_y)) > max_range) {
          action = 2;
        }
        obs_vec.push_back(draw_cylinder(i + obstacle_x.size(), obstacle_r, rel_x, rel_y, "red/base_footprint", std::vector<double> {1.0, 1.0, 0.0}, false, action));
      }
      catch (tf2::TransformException & ex){
          return;
      }
    }
    auto obs_marray = visualization_msgs::msg::MarkerArray();
    obs_marray.markers = obs_vec;
    marker_obstacle_publisher_->publish(obs_marray);
  }
  // Detects a collision between the robot and an obstacle
  // If a collision is detected, the robot is pushed radially back until its collision radius 
  // is tangent to the obstacle.  
  void detect_collision(){
    auto robot_start = turtlelib::Vector2D(dd_robot.robot_configuration().x, dd_robot.robot_configuration().y);
      for(std::size_t i = 0; i < obstacle_x.size(); i++){
        auto dx = dd_robot.robot_configuration().x - obstacle_x.at(i);
        auto dy = dd_robot.robot_configuration().y - obstacle_y.at(i);
        auto dist = std::sqrt((dx * dx) + (dy*dy));
        if (dist - (obstacle_r + collision_radius) <= 0.0) {
          // collision has occured
          auto dir = turtlelib::Vector2D(dx, dy);
          auto robot_end = robot_start + turtlelib::normalize(dir)*(obstacle_r + collision_radius - dist);
          dd_robot.reset_robot_configuration(turtlelib::RobotConfiguration(robot_end.x, robot_end.y, dd_robot.robot_configuration().theta));
          break;
        }
      } 
  }
  // simulate one lidar scan
  void simulate_lidar(){
    auto scan_dists = std::vector<float>();
    auto curr_angle = 0.0;
    auto robot_config = dd_robot.robot_configuration();
    // get the lidar position (not the same as the robot position)
    auto transform = geometry_msgs::msg::TransformStamped();
    try {
        transform = tf_buffer_->lookupTransform(
            "nusim/world",       
            "red/base_scan",
            tf2::TimePointZero 
        );
    }
    catch (tf2::TransformException & ex) {
        RCLCPP_WARN(this->get_logger(), "Transform failed: %s", ex.what());
        return;
    }
    auto x1 = transform.transform.translation.x;
    auto y1 = transform.transform.translation.y;
    for (int i = 0; i < laser_samples; i++){
        auto x2 = x1 + max_laser_range*std::cos(robot_config.theta + curr_angle);
        auto y2 = y1 + max_laser_range*std::sin(robot_config.theta + curr_angle);
        auto laser_distance = 2.0*max_laser_range; // value larger than maximum range
        // check for intersection with obstacles
        for (std::size_t j = 0; j < obstacle_x.size(); j++){
            auto x_c = obstacle_x.at(j);
            auto y_c = obstacle_y.at(j);
            // shift everything so circle is at the center
            auto x1s = x1 - x_c;
            auto y1s = y1 - y_c;
            auto x2s = x2 - x_c;
            auto y2s = y2 - y_c;
            // check for intersection 
            auto dx = x2s - x1s;
            auto dy = y2s - y1s;
            auto dr = std::sqrt(dx*dx + dy*dy);
            auto D = x1s*y2s - x2s*y1s;
            auto delta = std::pow(obstacle_r*dr, 2) - D*D;
            // no intersection
            if (delta < 0){
              continue;
            } 
            // single intersection
            else if (delta == 0){
              auto x_i = D*dy/(dr*dr) + x_c;
              auto y_i = -D*dx/(dr*dr) + y_c;
              // ensure intersection is in front of the robot
              if ((x_i - x1)*std::cos(robot_config.theta + curr_angle) + (y_i - y1)*std::sin(robot_config.theta + curr_angle) > 0){
                auto temp_laser_dist = std::sqrt((x_i - x1)*(x_i - x1) + (y_i - y1)*(y_i - y1));
                laser_distance = std::min(temp_laser_dist, laser_distance);
              }
            }
            // double intersection
            else {
              auto sgn = 1;
              if (dy < 0 ){
                sgn = -1;
              }
              // 1st intersection
              auto x_i1 = (D*dy + sgn*dx*std::sqrt(delta))/(dr*dr) + x_c;
              auto y_i1 = (-D*dx + std::abs(dy)*std::sqrt(delta))/(dr*dr) + y_c;
              auto laser_dist1 = std::sqrt((x_i1 - x1)*(x_i1 - x1) + (y_i1 - y1)*(y_i1 - y1));
              // 2nd intersection
              auto x_i2 = (D*dy - sgn*dx*std::sqrt(delta))/(dr*dr) + x_c;
              auto y_i2 = (-D*dx - std::abs(dy)*std::sqrt(delta))/(dr*dr) + y_c;
              auto laser_dist2 = std::sqrt((x_i2 - x1)*(x_i2 - x1) + (y_i2 - y1)*(y_i2 - y1));
              auto temp_laser_dist = std::min(laser_dist1, laser_dist2);
              // ensure intersection is in front of the lidar
              if ((x_i1 - x1)*std::cos(robot_config.theta + curr_angle) + (y_i1 - y1)*std::sin(robot_config.theta + curr_angle) > 0
                  && (x_i2 - x1)*std::cos(robot_config.theta + curr_angle) + (y_i2 - y1)*std::sin(robot_config.theta + curr_angle) > 0){
                laser_distance = std::min(temp_laser_dist, laser_distance);
              }
            }
        }
        // check for hitting the wall if we didn't hit an obstacle
        auto t_x = max_laser_range;
        auto t_y = max_laser_range;
        if (std::abs(std::cos(robot_config.theta + curr_angle)) < 1e-12) {
          t_x = std::numeric_limits<double>::infinity();
        }
        else {
          if (std::cos(robot_config.theta + curr_angle) > 0){
            t_x = (arena_x/2 - x1)/std::cos(robot_config.theta + curr_angle);
          }
          else{
            t_x = (-arena_x/2 - x1)/std::cos(robot_config.theta + curr_angle);
          }
        }
        if (std::abs(std::sin(robot_config.theta + curr_angle)) < 1e-12){
          t_y = std::numeric_limits<double>::infinity();
        }
        else {
          if (std::sin(robot_config.theta + curr_angle) > 0){
            t_y = (arena_y/2 - y1)/std::sin(robot_config.theta + curr_angle);
          }
          else { 
            t_y = (-arena_y/2 - y1)/std::sin(robot_config.theta + curr_angle);
          }
        }
        auto temp_laser_distance = std::min(t_x, t_y);
        laser_distance = std::min(temp_laser_distance, laser_distance);
        scan_dists.push_back(laser_distance + l_distribution(generator));
        curr_angle += angle_increment;
    }
    // publish lidar scan message
    auto lidar_msg = sensor_msgs::msg::LaserScan();
    lidar_msg.header.frame_id = "red/base_scan";
    lidar_msg.header.stamp = get_clock() -> now();
    lidar_msg.angle_min = 0.0;
    lidar_msg.angle_max = 2.0*std::numbers::pi;
    lidar_msg.time_increment = 0.0; 
    lidar_msg.scan_time = 0.2; // 5hz
    lidar_msg.range_max = max_laser_range;
    lidar_msg.range_min = min_laser_range;
    lidar_msg.ranges = scan_dists;
    lidar_msg.angle_increment = angle_increment;
    laser_publisher_ -> publish(lidar_msg);
  }

  
};

/// \brief Entry point for the NuSimulator ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NuSimulator>());
  rclcpp::shutdown();
  return 0;
}
