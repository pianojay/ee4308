#include "ee4308_drone/controller.hpp"
// By LG
namespace ee4308::drone
{
    Controller::Controller(const std::string &name = "controller_ee4308") : Node(name)
    {
        initParam(this, "frequency", frequency_, 10.0);
        initParam(this, "use_ground_truth", use_ground_truth_, true);
        initParam(this, "enable", enable_, true);
        initParam(this, "lookahead_distance", lookahead_distance_, 1.0);
        initParam(this, "max_xy_vel", max_xy_vel_, 1.0);
        initParam(this, "max_z_vel", max_z_vel_, 0.5);
        initParam(this, "yaw_vel", yaw_vel_, -0.3);
        initParam(this, "kp_xy", kp_xy_, 1.0);
        initParam(this, "kp_z", kp_z_, 1.0);

        pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "cmd_vel", rclcpp::ServicesQoS());
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            (use_ground_truth_ ? "odom" : "est_odom"), rclcpp::SensorDataQoS(),
            std::bind(&Controller::cbOdom, this, std::placeholders::_1));
        sub_plan_ = this->create_subscription<nav_msgs::msg::Path>(
            "plan", rclcpp::SensorDataQoS(),
            std::bind(&Controller::cbPlan, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(1s / frequency_, std::bind(&Controller::cbTimer, this));
    }

    void Controller::cbOdom(const nav_msgs::msg::Odometry msg)
    {
        odom_ = msg;
    }

    void Controller::cbPlan(const nav_msgs::msg::Path msg)
    {
        plan_ = msg;
    }

    void Controller::cbTimer()
    {
        if (!enable_)
            return;

        if (plan_.poses.empty())
        {
            RCLCPP_WARN_STREAM(this->get_logger(), "No path published");
            publishCmdVel(0, 0, 0, 0);
            return;
        }
        // ==== make use of ====
        // plan_.poses
        // odom_
        // ee4308::getYawFromQuaternion()
        // std::hypot()
        // std::clamp()
        // std::cos(), std::sin() 
        // lookahead_distance_
        // kp_xy_
        // kp_z_
        // max_xy_vel_
        // max_z_vel_
        // yaw_vel_
        // publishCmdVel()
        // ==== ====

        // getting distances from robot for all path points
        std::vector<double> distances;
        for (auto pose_path : plan_.poses)
        {
            double del_x_path_to_robot = pose_path.pose.position.x - odom_.pose.pose.position.x; // path - drone
            double del_y_path_to_robot = pose_path.pose.position.y - odom_.pose.pose.position.y; // path - robot
            double del_z_path_to_robot = pose_path.pose.position.z - odom_.pose.pose.position.z; // path - drone
            
            distances.push_back(std::hypot(del_x_path_to_robot, del_y_path_to_robot, del_z_path_to_robot));
        }

        // finding the index for minimum distance
        auto min_it = std::min_element(distances.begin(), distances.end());
        size_t min_index = std::distance(distances.begin(), min_it);

        // getting lookahead point
        std::vector<geometry_msgs::msg::PoseStamped>::size_type i = min_index; // start from the closest point to go forward
        while (i < plan_.poses.size()) 
        {
            auto pose_i = plan_.poses[i];
            double del_x_path = pose_i.pose.position.x - odom_.pose.pose.position.x; // path - robot
            double del_y_path = pose_i.pose.position.y - odom_.pose.pose.position.y; // path - robot
            double del_z_path = pose_i.pose.position.z - odom_.pose.pose.position.z; // path - robot
            if (std::hypot(del_x_path, del_y_path, del_z_path) > lookahead_distance_)
            {
                break;
            }
        i++;
        }

        // defining lookahead point using defined index
        auto lookahead_point = plan_.poses[i];

        // calculating the error
        double del_x = lookahead_point.pose.position.x - odom_.pose.pose.position.x; // lookahead - drone
        double del_y = lookahead_point.pose.position.y - odom_.pose.pose.position.y; // lookahead - drone
        double del_z = lookahead_point.pose.position.z - odom_.pose.pose.position.z; // lookahead - drone
        double distance = std::hypot(del_x, del_y);
        // calculating the desired yaw
        double global_yaw = std::atan2(del_y, del_x);   
        double drone_yaw = ee4308::getYawFromQuaternion(odom_.pose.pose.orientation);
        double local_yaw = global_yaw - drone_yaw;

        // limiting the yaw
        // local_yaw = std::clamp(local_yaw, -M_PI, M_PI);

        // tranforming the speeds to local frame
        double x_local = distance * std::cos(local_yaw);
        double y_local = distance * std::sin(local_yaw);

        // calculating the desired velocities
        double x_vel = kp_xy_ * x_local;
        double y_vel = kp_xy_ * y_local;
        double z_vel = kp_z_ * del_z;
        std::cout << "x_vel: " << x_vel << " y_vel: " << y_vel << " z_vel: " << z_vel << std::endl;
        // limiting the velocities
        x_vel = std::clamp(x_vel, -max_xy_vel_, max_xy_vel_);
        y_vel = std::clamp(y_vel, -max_xy_vel_, max_xy_vel_);
        z_vel = std::clamp(z_vel, -max_z_vel_, max_z_vel_);

        // publish
        publishCmdVel(x_vel, y_vel, z_vel, -yaw_vel_);
    }

    // ================================  PUBLISHING ========================================
    void Controller::publishCmdVel(double x_vel, double y_vel, double z_vel, double yaw_vel)
    {
        geometry_msgs::msg::Twist cmd_vel;
        cmd_vel.linear.x = x_vel;
        cmd_vel.linear.y = y_vel;
        cmd_vel.linear.z = z_vel;
        cmd_vel.angular.z = yaw_vel;
        pub_cmd_vel_->publish(cmd_vel);
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<ee4308::drone::Controller>());
    rclcpp::shutdown();
    return 0;
}