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

        // initialize topics
        // sub_scan_ = node_->create_subscription<some msg type>(
        //     "some topic", rclcpp::SensorDataQoS(),
        //     std::bind(&Controller::some_callback, this, std::placeholders::_1));
    }

    double l2d(
        const geometry_msgs::msg::PoseStamped &p_a,
        const geometry_msgs::msg::PoseStamped &p_b)
        {
            double delx = p_a.pose.position.x - p_b.pose.position.x;
            double dely = p_a.pose.position.y - p_b.pose.position.y;
            return delx*delx + dely*dely;
        }

    std::pair<double, double> rptf(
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
        if (global_plan_.poses.empty()) // If there is no path to persuit,
        {
            RCLCPP_WARN_STREAM(node_->get_logger(), "Global plan is empty!");
            return writeCmdVel(0, 0); // Just stay still.
        }

        // The path exists!
        // get goal pose (contains the "clicked" goal rotation and position)
        // Of course, it is at the end of the global_plan_
        geometry_msgs::msg::PoseStamped goal_pose = global_plan_.poses.back();

        // If close to the goal pose,
        if (l2d(goal_pose, pose) < xy_goal_thres_)
        {
            // RCLCPP_WARN_STREAM(node_->get_logger(), "You have arrived!");
            return writeCmdVel(0, 0); // Just stay still. (you have arrived!)
        }

        // Now, the main body of pure pursuit.

        // 1. get closest_pose index, while creating distances
        std::vector<double> distances;
        distances.reserve(global_plan_.poses.size());  // Preallocate memory
        
        size_t i = 0;
        int closest_i = 0;
        int lookahead_i = global_plan_.poses.size() - 1;
        double min_dist = std::numeric_limits<double>::max();
        
        for (; i < global_plan_.poses.size(); i++) {
            double dist = l2d(global_plan_.poses[i], pose);
            distances.push_back(dist);
            if (dist < min_dist) {
                min_dist = dist;
                closest_i = i;
            }
        }
        
        // 2. get lookahed_pose value, search starting with closest_pose
        for (i = closest_i; i < global_plan_.poses.size(); i++) {
            if (distances[i] > desired_lookahead_dist_) {
                lookahead_i = i;
                break;
            }
        }
        
        // Assign lookahead pose
        geometry_msgs::msg::PoseStamped lookahead_pose = global_plan_.poses[lookahead_i];
        

        // 3. transformation, curvature

        auto [xx, yy] = rptf(lookahead_pose, pose);
        double c = 2*yy / (xx*xx+yy*yy);
        double linear_vel = desired_linear_vel_;
        double angular_vel = std::clamp(linear_vel*c, -max_angular_vel_, max_angular_vel_);

        RCLCPP_INFO_STREAM(node_->get_logger(),
           "Publishing: linear = " << linear_vel << ", angular = " << angular_vel);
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