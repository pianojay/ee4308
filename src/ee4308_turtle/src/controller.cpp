/* Controller Source File.
Define the functions here. Modifications will require re-building.
*/

#include "ee4308_turtle/controller.hpp"

namespace ee4308::turtle
{
    void Controller::cleanup() { RCLCPP_INFO_STREAM(node_->get_logger(), "Cleaning up plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::activate() { RCLCPP_INFO_STREAM(node_->get_logger(), "Activating plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::deactivate() { RCLCPP_INFO_STREAM(node_->get_logger(), "Deactivating plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::setSpeedLimit(const double &speed_limit, const bool &percentage)
    {
        (void)speed_limit;
        (void)percentage;
    }

    void Controller::setPlan(const nav_msgs::msg::Path &path) { global_plan_ = path; }

    // ====================================== LAB 1, PROJ 1 ====================================================

    void Controller::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
        std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
    {
        (void)costmap_ros;

        // initialize states / variables
        node_ = parent.lock(); // this class is not a node_. It is instantiated as part of a node_ `parent`.
        tf_ = tf;
        plugin_name_ = name;

        // initialize parameters
        // The following input parameters are accessible by the function.
        // Some are ROS2 parameters that can be tuned from the parameter file,
        // except for fixed parameters that must not be adjusted.
        initParam(node_, plugin_name_ + ".desired_linear_vel", desired_linear_vel_, 0.2); // Tune
        initParam(node_, plugin_name_ + ".desired_lookahead_dist", desired_lookahead_dist_, 0.4); // Tune
        initParam(node_, plugin_name_ + ".max_angular_vel", max_angular_vel_, 1.0); // bot spec
        initParam(node_, plugin_name_ + ".max_linear_vel", max_linear_vel_, 0.22); // bot spec
        initParam(node_, plugin_name_ + ".xy_goal_thres", xy_goal_thres_, 0.05); // bot spec
        initParam(node_, plugin_name_ + ".yaw_goal_thres", yaw_goal_thres_, 0.25); // bot spec
        // Custom parameters (modify in proj1.yaml)
        initParam(node_, plugin_name_ + ".min_angular_vel", min_angular_vel_, 0.1);
        initParam(node_, plugin_name_ + ".min_linear_vel", min_linear_vel_, 0.05);
        initParam(node_, plugin_name_ + ".curvature threshold", curv_h_, 10.0);
        initParam(node_, plugin_name_ + ".proximity threshold", dprox_, 0.5);
        initParam(node_, plugin_name_ + ".lookahead gain", look_gain_, 2.0);

        // initialize once
        lookahead_dist = desired_lookahead_dist_;

        // initialize topics
        // Subscriber:
        sub_scan_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
            // Listen to topic "/scan"
            "/scan", rclcpp::SensorDataQoS(), // with QoS
            // Run message processor (scan_callback) when recieved a message.
            std::bind(&Controller::scan_callback, this, std::placeholders::_1)
            // Pass `this` as its first argument
        );
    }

    // Message Processor
    // https://docs.ros.org/en/ros2_packages/humble/api/sensor_msgs/interfaces/msg/LaserScan.html
    void Controller::scan_callback(sensor_msgs::msg::LaserScan::SharedPtr msg) {
        d0 = INFINITY; // distance to the closest obstacle
        for (float range : msg->ranges) {
            if (msg->range_min <= range && range <= msg->range_max) {  // Preprocessing
                d0 = std::min(d0, range);
            }
        }
        return;
    }

    double l2_distance(
        const geometry_msgs::msg::PoseStamped &p_a,
        const geometry_msgs::msg::PoseStamped &p_b)
        {
            double delx = p_a.pose.position.x - p_b.pose.position.x;
            double dely = p_a.pose.position.y - p_b.pose.position.y;
            return std::sqrt(delx*delx + dely*dely);
        }

    double yaw_subtract(
        const geometry_msgs::msg::PoseStamped &p_a,
        const geometry_msgs::msg::PoseStamped &p_b)
        {
            double yaw_a = getYawFromQuaternion(p_a.pose.orientation);
            double yaw_b = getYawFromQuaternion(p_b.pose.orientation);
            return ee4308::limitAngle(yaw_a - yaw_b);
        }

    std::pair<double, double> ref_transform(
        const geometry_msgs::msg::PoseStamped &p_l,
        const geometry_msgs::msg::PoseStamped &p_r)
        {
            double delx = p_l.pose.position.x - p_r.pose.position.x;
            double dely = p_l.pose.position.y - p_r.pose.position.y;
            double phir = getYawFromQuaternion(p_r.pose.orientation);
            double xx = delx * std::cos(phir) + dely * std::sin(phir);
            double yy = dely * std::cos(phir) - delx * std::sin(phir);
            return std::make_pair(xx, yy);
        }

    std::pair<double, double> ref_transform2( // unused
        const geometry_msgs::msg::PoseStamped &p_l,
        const geometry_msgs::msg::PoseStamped &p_r)
        {
            double delx = p_l.pose.position.x - p_r.pose.position.x;
            double dely = p_l.pose.position.y - p_r.pose.position.y;
            double phir = getYawFromQuaternion(p_r.pose.orientation);
            double theta = std::atan2(dely, delx) - phir;
            double d = std::sqrt(delx*delx + dely*dely);
            double xx = d * std::cos(theta);
            double yy = d * std::sin(theta);
            return std::make_pair(xx, yy);
        }

    geometry_msgs::msg::TwistStamped Controller::computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped &pose,
        const geometry_msgs::msg::Twist &velocity,
        nav2_core::GoalChecker *goal_checker)
    {
        (void)velocity;     // not used
        (void)goal_checker; // not used

        // pose (robots current pose in world frame.)
        // global_plan_ (C++ vector?)
        // Contains the poses of the points along the global path,
        // between a start pose (robot's position) and a goal pose.

        // std::cout << global_plan_.poses.size() << std::endl;

        // Check if path exists
        if (global_plan_.poses.empty()) { // If there is no path to persuit,
            RCLCPP_WARN_STREAM(node_->get_logger(), "Global plan is empty!");
            return writeCmdVel(0, 0); // Just stay still.
        }

        // The path exists!
        // get goal pose (contains the "clicked" goal rotation and position)
        // Of course, it is at the end of the global_plan_
        geometry_msgs::msg::PoseStamped goal_pose = global_plan_.poses.back();

        // If close to the goal pose,
        if (l2_distance(goal_pose, pose) < xy_goal_thres_)
        {
            // If the orientation is off, rotate until otherwise
            double yawdiff = yaw_subtract(goal_pose, pose);
            if (std::abs(yawdiff) > yaw_goal_thres_) {
                // P control
                double angular_vel = std::clamp(yawdiff * 0.75, -max_angular_vel_, max_angular_vel_);
                // ensure minimum velocity for convergence
                if (std::abs(angular_vel) < min_angular_vel_) {
                    angular_vel = std::copysign(min_angular_vel_, angular_vel);
                }
                return writeCmdVel(0, angular_vel);
            }
            return writeCmdVel(0, 0); // Just stay still. (you have arrived!)
        }

        // Now, the main body of pure pursuit.

        // 1. get closest pose index, while calculating distances
        std::vector<double> distances;
        distances.reserve(global_plan_.poses.size());  // Preallocate memory
        // Comment: We only ever use 'distances[lookahead_i]', so we could just store that rather than the whole vector.
        // No, we need to check for minimum value too, which requires distances[] anyways.

        size_t i = 0;
        int closest_i = 0;
        int lookahead_i = global_plan_.poses.size() - 1;
        double min_dist = std::numeric_limits<double>::max();

        for (; i < global_plan_.poses.size(); i++) {
            double dist = l2_distance(global_plan_.poses[i], pose);
            distances.push_back(dist);
            if (dist < min_dist) {
                min_dist = dist; closest_i = i;
            }
        }

        // 2. get lookahed_pose value, search starting with closest_pose
        // lookahead_dist is retained from previous call.
        for (i = closest_i; i < global_plan_.poses.size(); i++) {
            if (distances[i] > lookahead_dist) {
                lookahead_i = i; break;
            }
        }
        double d = distances[lookahead_i];

        // Assign lookahead pose
        geometry_msgs::msg::PoseStamped lookahead_pose = global_plan_.poses[lookahead_i];

        // 3. transformation, curvature
        auto [xx, yy] = ref_transform(lookahead_pose, pose);

        // if the lookahead position is behind (xx<0) the robot
        // rotate until otherwise
        if (xx <= 0) {
            return writeCmdVel(0, (yy>0?max_angular_vel_:-max_angular_vel_));
        }

        double c;
        if (std::abs(d) < 1e-6) {
            c = 0;  // Avoid division by zero
        } else {
            c = 2 * yy / (d * d);
        }

        // 4. Attenuate linear velocity for heuristics
        // Refer the custom initParams: curv_h_, dprox_, look_gain_
        double linear_vel = desired_linear_vel_;
        // Curvature heuristic: For large curvature, inverse proportion
        if (std::abs(c)>curv_h_) {linear_vel *= curv_h_/std::abs(c);}
        // Proximity heuristic: For close distance, proportionate
        if (d0<dprox_) {linear_vel *= (d0)/dprox_;}
        // clamp for safety measure
        linear_vel = std::clamp(linear_vel, min_linear_vel_, max_linear_vel_);

        // 5. get angular velocity
        double angular_vel = linear_vel*c;
        // clamp; if it exceeds to be clamped then rewrite linear velocity.
        if (std::abs(angular_vel)>max_angular_vel_) {
            angular_vel = std::clamp(angular_vel, -max_angular_vel_, max_angular_vel_);
            linear_vel = std::clamp(angular_vel/c, min_linear_vel_, max_linear_vel_);
        }

        // Set new lookahed distance for next loop
        lookahead_dist = linear_vel * look_gain_; // Vary lookahed
        // Maybe look_gain_ should be a direct function of curvature to properly regularize

        // RCLCPP_INFO_STREAM(node_->get_logger(), "v = " << linear_vel << ", c = " << c);
        return writeCmdVel(linear_vel, angular_vel);
    }

    geometry_msgs::msg::TwistStamped Controller::writeCmdVel(double linear_vel, double angular_vel)
    {
        geometry_msgs::msg::TwistStamped cmd_vel;
        cmd_vel.twist.linear.x = linear_vel;
        cmd_vel.twist.angular.z = angular_vel;
        return cmd_vel;
    }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Controller, nav2_core::Controller)