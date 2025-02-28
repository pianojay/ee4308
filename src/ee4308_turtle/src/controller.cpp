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
        initParam(node_, plugin_name_ + ".curvature threshold", c_thresh_, 10.0);
        initParam(node_, plugin_name_ + ".proximity threshold", prox_thresh_, 0.5);
        initParam(node_, plugin_name_ + ".lookahead gain", lookdist_gain_, 2.0);

        // initialize once for start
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
        prox_0 = INFINITY; // distance to the closest obstacle
        for (float range : msg->ranges) {
            // Fetch minimum obstacle proximity with data filter
            if (msg->range_min <= range && range <= msg->range_max) {
                prox_0 = std::min(prox_0, range);
            }
        }
        return;
    }

    // Three custom helper functions.
    // l2 distance between two pose
    double l2_distance(
        const geometry_msgs::msg::PoseStamped &p_a,
        const geometry_msgs::msg::PoseStamped &p_b)
        {
            double delx = p_a.pose.position.x - p_b.pose.position.x;
            double dely = p_a.pose.position.y - p_b.pose.position.y;
            return std::sqrt(delx*delx + dely*dely);
        }

    // (orientation) yaw subtraction between two pose
    double yaw_subtract(
        const geometry_msgs::msg::PoseStamped &p_a,
        const geometry_msgs::msg::PoseStamped &p_b)
        {
            double yaw_a = getYawFromQuaternion(p_a.pose.orientation);
            double yaw_b = getYawFromQuaternion(p_b.pose.orientation);
            return ee4308::limitAngle(yaw_a - yaw_b);
        }

    // world coordinate (p_l) to robot coordinate (p_r) transformation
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
    // End of custom helper functions.

    geometry_msgs::msg::TwistStamped Controller::computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped &pose,
        const geometry_msgs::msg::Twist &velocity,
        nav2_core::GoalChecker *goal_checker)
    {
        (void)velocity;     // not used
        (void)goal_checker; // not used

        // `pose`
        // robots current pose in world frame.

        // `global_plan_`
        // Contains the poses of the points along the global path,
        // between a start pose (robot's position) and a goal pose.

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
            // If the orientation is off,
            // rotate toward goal_pose until otherwise
            double yawdiff = yaw_subtract(goal_pose, pose);
            if (std::abs(yawdiff) > yaw_goal_thres_) {
                // Closed-loop P control for smooth turn
                double angular_vel = std::clamp(
                    yawdiff * 0.75, -max_angular_vel_, max_angular_vel_);
                // ensure minimum velocity for convergence
                if (std::abs(angular_vel) < min_angular_vel_) {
                    angular_vel = std::copysign(min_angular_vel_, angular_vel);
                }
                return writeCmdVel(0, angular_vel);
            }
            return writeCmdVel(0, 0); // Just stay still. (you have arrived!)
        }

        
        // Now, the main body of pure pursuit:

        // 1. get closest pose index, while calculating distances
        std::vector<double> distances;
        distances.reserve(global_plan_.poses.size());  // Preallocate memory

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
        // Assign distance to the lookahead point:
        double d = distances[lookahead_i];

        // Assign lookahead pose
        geometry_msgs::msg::PoseStamped lookahead_pose =
            global_plan_.poses[lookahead_i];


        // 3. Transformation, Curvature
        // Transformation from world coordinate to robot coordinate (xx, yy)
        auto [xx, yy] = ref_transform(lookahead_pose, pose);

        // Special exit case: if the lookahead position is behind (xx<=0),
        // rotate until otherwise
        if (xx<=0) {
            return writeCmdVel(0, (yy>0?max_angular_vel_:-max_angular_vel_));
        }

        // Get target curvature from equation
        double c = 2 * yy / (d * d);


        // 4. Attenuate linear velocity following the heuristics
        // Refer custom parameters: c_thresh_, prox_thresh_, lookdist_gain_
        double linear_vel = desired_linear_vel_;

        // Curvature heuristic: For large curvature, inverse proportion
        if (std::abs(c)>c_thresh_) {linear_vel *= c_thresh_/std::abs(c);}

        // Proximity heuristic: For close distance, proportionate
        if (prox_0<prox_thresh_) {linear_vel *= (prox_0)/prox_thresh_;}
        
        // clamp for safety measure
        linear_vel = std::clamp(linear_vel, min_linear_vel_, max_linear_vel_);


        // 5. Calculate angular velocity from equation
        double angular_vel = linear_vel * c;
        // clamp for safety measure
        // If the angular velocity must be clamped, also rewrite linear velocity
        if (std::abs(angular_vel)>max_angular_vel_) {
            angular_vel = std::clamp(angular_vel, -max_angular_vel_, max_angular_vel_);
            linear_vel = std::clamp(angular_vel/c, min_linear_vel_, max_linear_vel_);
        }
        // This is done to ensure consistency toward target curvature.


        // 6. Set new lookahed distance for next loop, following the heuristic
        // Vary lookahed: Moving faster, see further (proportion coefficient)
        lookahead_dist = linear_vel * lookdist_gain_;

        return writeCmdVel(linear_vel, angular_vel);
    }

    geometry_msgs::msg::TwistStamped Controller::writeCmdVel(
        double linear_vel, double angular_vel)
    {
        geometry_msgs::msg::TwistStamped cmd_vel;
        cmd_vel.twist.linear.x = linear_vel;
        cmd_vel.twist.angular.z = angular_vel;
        return cmd_vel;
    }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Controller, nav2_core::Controller)