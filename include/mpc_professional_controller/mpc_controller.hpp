#ifndef MPC_PROFESSIONAL_CONTROLLER__MPC_CONTROLLER_HPP_
#define MPC_PROFESSIONAL_CONTROLLER__MPC_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <Eigen/Dense>
#include <vector>
#include <deque>
#include <memory>
#include <fstream>

namespace mpc_professional
{

/**
 * @class MPCController
 * @brief Professional Model Predictive Controller for differential drive robots
 * 
 * Implements a real-time MPC with configurable horizon, constraints,
 * and multiple solver options. Includes performance monitoring and logging.
 */
class MPCController : public rclcpp::Node
{
public:
  /**
   * @brief Constructor with parameter initialization
   */
  explicit MPCController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  
  /**
   * @brief Destructor - ensures proper logging and cleanup
   */
  ~MPCController();

private:
  // ==================== Callbacks ====================
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void targetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void controlTimerCallback();
  
  // ==================== Core MPC Functions ====================
  /**
   * @brief Main MPC optimization routine
   * @return Optimal velocity command
   */
  geometry_msgs::msg::Twist computeOptimalControl();
  
  /**
   * @brief Predict future states using kinematic model
   * @param v Linear velocity
   * @param w Angular velocity
   * @param steps Number of prediction steps
   * @return Predicted states
   */
  std::vector<Eigen::Vector3d> predictStates(double v, double w, int steps);
  
  /**
   * @brief Calculate cost for a control sequence
   * @param v Linear velocity
   * @param w Angular velocity
   * @return Total cost
   */
  double calculateCost(double v, double w);
  
  /**
   * @brief Grid search solver for MPC optimization
   * @return Optimal (v, w) pair
   */
  std::pair<double, double> solveGridSearch();
  
  /**
   * @brief Gradient-based solver for MPC optimization
   * @return Optimal (v, w) pair
   */
  std::pair<double, double> solveGradientDescent();
  
  // ==================== Helper Functions ====================
  void loadParameters();
  void initializeLogging();
  void publishVisualization(const Eigen::Vector3d& target, double cost);
  void logPerformanceData(double computation_time, double cost, double error);
  double normalizeAngle(double angle);
  
  // ==================== State Variables ====================
  // Robot state
  double x_{0.0}, y_{0.0}, theta_{0.0};
  double v_{0.0}, w_{0.0};
  double roll_{0.0}, pitch_{0.0}, yaw_{0.0};
  
  // Target state
  double target_x_{2.0}, target_y_{2.0}, target_theta_{0.0};
  
  // MPC parameters
  int prediction_horizon_{20};
  int control_horizon_{10};
  double dt_{0.1};
  
  // Cost weights
  Eigen::Vector2d Q_pos_{10.0, 10.0};
  double Q_theta_{5.0};
  double R_v_{0.1}, R_w_{0.1};
  
  // Constraints
  double max_v_{0.5}, min_v_{-0.3};
  double max_w_{1.0}, min_w_{-1.0};
  
  // ==================== ROS Interfaces ====================
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  
  rclcpp::TimerBase::SharedPtr control_timer_;
  
  // ==================== Performance Monitoring ====================
  struct PerformanceData {
    double computation_time;
    double cost;
    double position_error;
    double orientation_error;
    rclcpp::Time timestamp;
  };
  
  std::deque<PerformanceData> performance_history_;
  std::ofstream log_file_;
  bool logging_enabled_{true};
  
  // ==================== Flags ====================
  bool odom_received_{false};
  bool target_received_{false};
  bool imu_received_{false};
};

}  // namespace mpc_professional

#endif  // MPC_PROFESSIONAL_CONTROLLER__MPC_CONTROLLER_HPP_
