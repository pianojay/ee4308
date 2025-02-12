#include "ee4308_turtle/planner.hpp"

namespace ee4308::turtle
{

    // ======================== Nav2 Planner Plugin ===============================
    void Planner::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
        std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
    {
        // initialize states / variables
        node_ = parent.lock(); // this class is not a node. It is instantiated as part of a node `parent`.
        tf_ = tf;
        plugin_name_ = name;
        costmap_ = costmap_ros->getCostmap();
        global_frame_id_ = costmap_ros->getGlobalFrameID();

        // initialize parameters
        initParam(node_, plugin_name_ + ".max_access_cost", max_access_cost_, 255); // The threshold to treat a cell as inaccessible and no paths should pass through the cell.
        initParam(node_, plugin_name_ + ".interpolation_distance", interpolation_distance_, 0.05);
        initParam(node_, plugin_name_ + ".sg_half_window", sg_half_window_, 5);
        initParam(node_, plugin_name_ + ".sg_order", sg_order_, 3);
    }

    nav_msgs::msg::Path Planner::createPlan(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal)
    {
        // initializations
        PlannerNodes nodes(costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY()); // init nodes in grid shape
        OpenList open_list; // Frontier
        RayTracer ray_tracer; // for theta star...
        // unsigned char test_occupancy = costmap_->getCost(1, 1); // retrieve occupancy
        int start_mx, start_my, goal_mx, goal_my; // init position, goal position
        costmap_->worldToMapEnforceBounds(
            start.pose.position.x, start.pose.position.y,
            start_mx, start_my);
        costmap_->worldToMapEnforceBounds(
            goal.pose.position.x, goal.pose.position.y,
            goal_mx, goal_my);

        PlannerNode *init_state = nodes.getNode(start_mx, start_my);
        init_state->g = 0;
        init_state->f = init_state->g + get_h(init_state, goal_mx, goal_my);
        init_state->parent = nullptr; // Explicitly, the starting node has no parent
        open_list.queue(init_state);

        // Octile navigation
        std::vector<std::pair<int, int>> cardinals = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        std::vector<std::pair<int, int>> diagonals = {{1, 1}, {-1, 1}, {1, -1}, {-1, -1}};

        PlannerNode *current = nullptr;
        while (!open_list.empty()) {
            current = open_list.pop();
            if (current->mx == goal_mx && current->my == goal_my) break; // isgoal
            for (const auto& [dx, dy]: cardinals) {
                auto successor = nodes.getNode(current->mx + dx, current->my + dy);
                if (successor && costmap_->getCost(successor->mx, successor->my) < max_access_cost_) { // out of bounds
                    if (current->g + 1 < successor->g) {
                        successor->g = current->g + 1;
                        successor->f = successor->g + get_h(successor, goal_mx, goal_my);
                        successor->parent = current;
                        open_list.queue(successor);
                    }
                }
            }
            for (const auto& [dx, dy]: diagonals) {
                auto successor = nodes.getNode(current->mx + dx, current->my + dy);
                if (successor && costmap_->getCost(successor->mx, successor->my) < max_access_cost_) { // out of bounds
                    if (current->g + std::sqrt(2) < successor->g) {
                        successor->g = current->g + std::sqrt(2);
                        successor->f = successor->g + get_h(successor, goal_mx, goal_my);
                        successor->parent = current;
                        open_list.queue(successor);
                    }
                }
            }
        }

        // If the while was exited by not breaking:
        if (current->mx != goal_mx || current->my != goal_my) {
            RCLCPP_WARN(node_->get_logger(), "No valid path found!");
            return nav_msgs::msg::Path();  // Return an empty path instead of fake data
        }        

        std::vector<std::array<int, 2>> coords;
        while (current) { // Go backwards until nullptr
            coords.push_back({current->mx, current->my});
            current = current->parent;
        }

/*         // draws a straight line from goal to start on the grid
        // mimics how a vector is typically filled when iterating from the goal node to start node.
        ray_tracer.init(goal_mx, goal_my, start_mx, start_my);
        // std::vector<std::array<int, 2>> coords;
        while (rclcpp::ok())
        {
            std::array<int, 2> coord = ray_tracer.frontCell();
            coords.push_back(coord);
            if (ray_tracer.reached())
                break; // check reached here so 
            ray_tracer.next();
        } */

        // reverse the coordinates because the convention for filling nav_msgs::msg::Path is from start to goal.
        std::reverse(coords.begin(), coords.end());

        return writeToPath(coords, goal);
    }

    nav_msgs::msg::Path Planner::writeToPath(
        std::vector<std::array<int, 2>> coords,
        geometry_msgs::msg::PoseStamped goal)
    {
        nav_msgs::msg::Path path;
        path.poses.clear();
        path.header.frame_id = global_frame_id_;
        path.header.stamp = node_->now();

        for (const auto &coord : coords)
        { 
            // convert map coordinates to world coordiantes
            double wx, wy;
            costmap_->mapToWorld(coord[0], coord[1], wx, wy);
            
            // push the pose into the messages.
            geometry_msgs::msg::PoseStamped pose; // do not fill the header with timestamp or frame information. 
            pose.pose.position.x = wx;
            pose.pose.position.y = wy;
            pose.pose.orientation.w = 1; // normalized quaternion
            path.poses.push_back(pose);
        }
        
        // push the goal
        goal.header.frame_id = "";  // remove frame id to prevent incorrect transformations.
        goal.header.stamp = rclcpp::Time();  // remove timestamp from header, otherwise there will be time extrapolation issues.
        path.poses.push_back(goal);

        // return path;
        return path;
    }


    void Planner::cleanup()
    {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Cleaning up plugin " << plugin_name_ << " of type ee4308::turtle::Planner");
    }

    void Planner::activate()
    {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Activating plugin " << plugin_name_ << " of type ee4308::turtle::Planner");
    }

    void Planner::deactivate()
    {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Deactivating plugin " << plugin_name_ << " of type ee4308::turtle::Planner");
    }


    // ====================== Planner Node =================== // state representation->(mx, my, f, g, h, parent, expanded)  
    PlannerNode::PlannerNode(int mx, int my) : mx(mx), my(my) {} // init with position

    // ======================= Open List Implemetations =========== // Frontier (priority queue, pq)
    bool OpenListComparator::operator()(PlannerNode *l, PlannerNode *r) const { return l->f > r->f; }

    void OpenList::queue(PlannerNode *node) { pq.push(node); }

    PlannerNode *OpenList::pop()
    {
        if (pq.empty())
            return nullptr;
        PlannerNode *cheapest_node = pq.top();
        pq.pop();
        return cheapest_node;
    }

    bool OpenList::empty() const { return pq.empty(); }

    // ======================== Nodes =============================== // Storing pointers of state in grid
    PlannerNodes::PlannerNodes(int num_cells_x, int num_cells_y)
    {
        size_mx = num_cells_x;
        size_my = num_cells_y;

        nodes.reserve(num_cells_x * num_cells_y); // Intitialization
        for (int mx = 0; mx < size_mx; ++mx)
            for (int my = 0; my < size_my; ++my)
                nodes[mx * size_my + my] = PlannerNode(mx, my); // every cell in grid is all stored
    }

    PlannerNode *PlannerNodes::getNode(int mx, int my)
    {
        if (mx < 0 || my < 0 || mx >= size_mx || my >= size_my) // No obstacle check.
            return nullptr;
        return &nodes[mx * size_my + my];
    }

    // ======================== Heuristic Function ==================
    double get_h(PlannerNode *state, int goal_mx, int goal_my) // It has to be O(1) bla bla consistency bla bla
    {
        int delx = std::abs(state->mx - goal_mx);
        int dely = std::abs(state->my - goal_my);
        
        return 0*delx + 0*dely; // UCS
        // return delx + dely; // l1 norm distance
        // return std::max(delx, dely) + std::min(delx, dely) * (std::sqrt(2)-1); // Octile distance
    }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Planner, nav2_core::GlobalPlanner)