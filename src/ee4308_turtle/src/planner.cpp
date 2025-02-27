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

        max_access_cost_U_ = static_cast<unsigned int>(max_access_cost_);

        // Preparation for Savitzky-Golay smoothing
        // initialize Vandermonde matrix J
        // did not care about efficiency since it runs only once... (readability)
        J.resize(2*sg_half_window_+1, sg_order_+1);
        for (int r=0; r<2*sg_half_window_+1; r++) {
            for (int c=0; c<sg_order_+1; c++) {
                J(r, c) = std::pow(-sg_half_window_+r, c); // BEWARE THE INDEX
            }
        }
        // Calculate A = inv(J'J)J'
        A = (J.transpose() * J).inverse() * J.transpose(); // efficiency is dead now
        // Obtain first row of A as kernel
        kernel = A.row(0);
    }

    nav_msgs::msg::Path Planner::createPlan(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal)
    {
        // Changes for lazy theta star: PlannerNode->f, g to double, get_h, cost function, parent check, parent updating
        // A star
        // initializations
        PlannerNodes nodes(costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY()); // init nodes in grid shape
        OpenList open_list; // Frontier (given the consistency, there will be no re-expanding.)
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
        std::vector<std::pair<int, int>> directions = {{1, 0}, {-1, 0}, {0, 1}, {0, -1},
                                                       {1, 1}, {-1, 1}, {1, -1}, {-1, -1}};

        PlannerNode *current = nullptr; // for compiler
        while (!open_list.empty()) {
            current = open_list.pop();
            if (current->mx == goal_mx && current->my == goal_my) break; // isgoal
            for (const auto& [dx, dy]: directions) {
                auto successor = nodes.getNode(current->mx + dx, current->my + dy);
                if (successor) { // within grid
                    unsigned cost = costmap_->getCost(successor->mx, successor->my);
                    unsigned threshold = max_access_cost_U_;
                    if (cost <= threshold) { // not an obstacle or decreasing
                        if (current->g + (cost+1)*(dx!=0&&dy!=0?1414:1000) < successor->g) {
                            successor->g = current->g + (cost+1)*(dx!=0&&dy!=0?1414:1000);
                            successor->f = successor->g + get_h(successor, goal_mx, goal_my);
                            successor->parent = current;
                            open_list.queue(successor);
                        }
                    }
                }
            }
        }
        // A star done.

        // The path from A star will be stored in member variable `coords`.
        // It is accessed in createPlan and writeToPath.

        // If the while was exited by not breaking (failsafe mechanism)
        // Only works if the path does generate correctly
        if (current->mx != goal_mx || current->my != goal_my) { // negated condition
            RCLCPP_WARN(node_->get_logger(), "No valid path found!");
            return writeToPath(goal);  // Return previously valid path to continue...
        }

        if (coords.capacity() < 256) {
            coords.reserve(256); // preallocation, perhaps obsolete...
        }
        coords.clear();

        while (current) { // Go backwards until nullptr
            coords.push_back({current->mx, current->my});
            current = current->parent;
        }

        // reverse the coordinates because the convention for filling nav_msgs::msg::Path is from start to goal.
        std::reverse(coords.begin(), coords.end());

        return writeToPath(goal);
    }

    nav_msgs::msg::Path Planner::writeToPath(geometry_msgs::msg::PoseStamped goal)
    {
        std::vector<std::array<double, 2>> wcoords;
        wcoords.reserve(coords.size());
        double wx, wy;

        // convert map coordinates to world coordiantes
        for (const auto &coord : coords) {
            costmap_->mapToWorld(coord[0], coord[1], wx, wy);
            wcoords.push_back({wx, wy});
        }

        // perform Savitzky-Golay smoothing on world coordinates
        SGsmooth(wcoords);

        // path to return
        nav_msgs::msg::Path path;
        path.poses.clear();
        path.header.frame_id = global_frame_id_;
        path.header.stamp = node_->now();

        // push the pose into the message in correct form.
        for (const auto &wcoord : wcoords)
        {
            geometry_msgs::msg::PoseStamped pose; // do not fill the header with timestamp or frame information.
            pose.pose.position.x = wcoord[0];
            pose.pose.position.y = wcoord[1];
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

    // ===================== Savitzky-Golay Smoothing ==================
    void Planner::SGsmooth(std::vector<std::array<double, 2>>& coords) {
        // Assumed that inputs are regularly spaced.
        std::vector<std::array<double, 2>> smoothed;
        smoothed.reserve(coords.size());
        int n = coords.size();
        int i;

        // 1. Padding for original coordinates
        for (i = 0; i < sg_half_window_; i++) {
            coords.insert(coords.begin(), coords.front());
            coords.push_back(coords.back());
        }

        // 2. Convert to Eigen matrix
        Eigen::MatrixXd matrix(coords.size(), 2);
        for (unsigned i = 0; i < coords.size(); ++i) {
            matrix(i, 0) = coords[i][0];
            matrix(i, 1) = coords[i][1];
        }

        // 3. Convolution
        for (i = 0; i < n ; i++) {
            Eigen::MatrixXd window = matrix.block(i, 0, 2*sg_half_window_+1, 2);
            Eigen::MatrixXd conv = kernel.transpose() * window; // Curse you Eigen.
            smoothed.push_back({conv(0, 0), conv(0, 1)});
        }
        coords = std::move(smoothed);
        return;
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
    bool OpenListComparator::operator()(PlannerNode *l, PlannerNode *r) const {
        // consistent tie-breaker to prevent excessive fluctuation
        if (l->f == r->f) return l->g>r->g;
        return l->f > r->f;
    }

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
        if ((unsigned)mx >= (unsigned)size_mx || (unsigned)my >= (unsigned)size_my) // No obstacle check. (unsigned -> handle negatives at the same time)
            return nullptr;
        return &nodes[mx * size_my + my];
    }

    // ======================== Heuristic Function ==================
    unsigned int get_h(PlannerNode *state, int goal_mx, int goal_my) {
        // It has to be O(1) bla bla consistency bla bla
        int delx = std::abs(state->mx - goal_mx);
        int dely = std::abs(state->my - goal_my);

        // return 0*delx + 0*dely; // UCS
        // return delx + dely; // l1 norm distance
        return std::max(delx, dely) * 1000 + std::min(delx, dely) * 414; // Octile distance
    }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Planner, nav2_core::GlobalPlanner)