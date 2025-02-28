
#include <string>
#include <vector>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "eigen3/Eigen/Dense"

#include "ee4308_core/core.hpp"
#include "ee4308_core/raytracer.hpp"

#pragma once

namespace ee4308::turtle
{
    // ======== Planner Node ========
    struct PlannerNode
    {
        // use scaled unsigned instead of double for computational efficinency
        // Initialized as largest unsigned integer
        unsigned int f = -1U; // total cost (heuristic + prior)
        unsigned int g = -1U; // prior cost
        PlannerNode *parent = nullptr;
        // Position in PlannerNodes:
        int mx = -1;
        int my = -1;

        PlannerNode(int mx, int my);
    };

    // ======== Open List ========
    struct OpenListComparator
    {
        bool operator()(PlannerNode *l, PlannerNode *r) const;
    };

    class OpenList
    {
    private:
        std::priority_queue<PlannerNode *, std::deque<PlannerNode *>, OpenListComparator> pq;

    public:
        void queue(PlannerNode *node);
        PlannerNode *pop();
        bool empty() const;
    };

    // ======== Nodes ========
    class PlannerNodes
    {
    private:
        std::vector<PlannerNode> nodes;
        int size_mx, size_my;

    public:
        PlannerNodes(int num_cells_x, int num_cells_y);
        PlannerNode *getNode(int mx, int my);
    };

    // ======== Nav2 Planner Plugin ========
    class Planner : public nav2_core::GlobalPlanner
    {
    public:
        Planner() = default;
        ~Planner() override = default;

        void configure(
            const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
            std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
            const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
        void cleanup() override;
        void activate() override;
        void deactivate() override;

        nav_msgs::msg::Path createPlan(
            const geometry_msgs::msg::PoseStamped &start,
            const geometry_msgs::msg::PoseStamped &goal) override;

    protected:
        std::shared_ptr<tf2_ros::Buffer> tf_;
        std::string plugin_name_;
        rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
        nav2_costmap_2d::Costmap2D *costmap_; // global costmap
        std::string global_frame_id_;

        // parameters
        int max_access_cost_;
        double interpolation_distance_;
        int sg_half_window_;
        int sg_order_;

        // Savitzky-Golay Smoothing kernal; Calculated in configure
        Eigen::VectorXd kernel;

        // member variable: store fail-safe backup path
        // used by createPlan and writeToPath
        std::vector<std::array<int, 2>> coords;

        // pass only `goal` as an argument
        nav_msgs::msg::Path writeToPath(geometry_msgs::msg::PoseStamped goal);
    
        // ======== Savitzky-Golay Smoothing ========
        void SGsmooth(std::vector<std::array<double, 2>>& coords);
    };

    // ======== Heuristic Function ========
    // Octile distance heuristic
    unsigned int get_h(PlannerNode *state, int goal_mx, int goal_my);
}