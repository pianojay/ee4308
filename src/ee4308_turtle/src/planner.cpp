#include "ee4308_turtle/planner.hpp"

namespace ee4308::turtle
{
    // ======== Nav2 Planner Plugin ========
    void Planner::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
        std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
    {
        // initialize states and variables
        node_ = parent.lock();
        tf_ = tf;
        plugin_name_ = name;
        costmap_ = costmap_ros->getCostmap();
        global_frame_id_ = costmap_ros->getGlobalFrameID();

        // initialize parameters
        initParam(node_, plugin_name_ + ".max_access_cost", max_access_cost_, 252);
        initParam(node_, plugin_name_ + ".interpolation_distance", interpolation_distance_, 0.05);
        initParam(node_, plugin_name_ + ".sg_half_window", sg_half_window_, 10);
        initParam(node_, plugin_name_ + ".sg_order", sg_order_, 3);

        // Preparation for Savitzky-Golay smoothing
        Eigen::MatrixXd J, A;
        
        // initialize Vandermonde matrix J
        J.resize(2*sg_half_window_+1, sg_order_+1);
        for (int r=0; r<2*sg_half_window_+1; r++) {
            for (int c=0; c<sg_order_+1; c++) {
                J(r, c) = std::pow(-sg_half_window_+r, c); // BEWARE THE INDEX
            }
        }

        // Calculate A = inv(J'J)J'
        A = (J.transpose() * J).inverse() * J.transpose();

        // Obtain first row of A as kernel
        kernel = A.row(0);
    }

    nav_msgs::msg::Path Planner::createPlan(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal)
    {
        // ==== A star ====
        
        // initialization
        // init nodes in grid shape
        PlannerNodes nodes(costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY());

        // Frontier (no revisiting given consistency of heuristic)
        OpenList open_list;

        // initial position, goal position
        int start_mx, start_my, goal_mx, goal_my;
        costmap_->worldToMapEnforceBounds(
            start.pose.position.x, start.pose.position.y,
            start_mx, start_my);
        costmap_->worldToMapEnforceBounds(
            goal.pose.position.x, goal.pose.position.y,
            goal_mx, goal_my);

        // initial state for frontier
        PlannerNode *init_state = nodes.getNode(start_mx, start_my);
        init_state->g = 0;
        init_state->f = init_state->g + get_h(init_state, goal_mx, goal_my);
        // Explicitly, the starting node has no parent.
        init_state->parent = nullptr;
        open_list.queue(init_state);

        // Octile navigation
        std::vector<std::pair<int, int>> directions =
            {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}};

        // Graph search loop
        PlannerNode *current = nullptr;
        while (!open_list.empty()) {
            current = open_list.pop();
            // If arrived at goal, break
            if (current->mx == goal_mx && current->my == goal_my) {break;}
            for (const auto& [dx, dy]: directions) {
                // For each octile directions:
                // Fetch successor by adding direction to current
                auto succ = nodes.getNode(current->mx + dx, current->my + dy);
                if (succ) {
                    // If it is inbound
                    // set cost as occupancy (check accessability)
                    unsigned cost = costmap_->getCost(succ->mx, succ->my);
                    if (cost <= static_cast<unsigned>(max_access_cost_)) {
                        // If it is not an obstacle
                        // set cost as occupancy multiplied by distance
                        cost = (cost+1)*(dx!=0&&dy!=0?1414:1000);
                        // use scaled unsigned instead of double
                        if (current->g + cost < succ->g) {
                            // If cheaper prior cost
                            // update successor and push to frontier
                            succ->g = current->g + cost;
                            succ->f = succ->g + get_h(succ, goal_mx, goal_my);
                            succ->parent = current;
                            open_list.queue(succ);
                        }
                    }
                }
            }
        }
        // ==== End of A star ====
        
        
        // Fail-safe catcher in case of planning failure:
        // If the while was exited by NOT breaking, use previous path.
        if (current->mx != goal_mx || current->my != goal_my) {
            RCLCPP_WARN(node_->get_logger(), "No valid path found!");
            return writeToPath(goal);
        }
        // Only works as intended if the path has been written at least once


        // Reset coords and write new path by going backwards
        coords.clear();
        while (current) {
            // While current is not nullptr
            coords.push_back({current->mx, current->my});
            current = current->parent;
        }

        // reverse the coordinates following the start-to-goal convention
        std::reverse(coords.begin(), coords.end());

        return writeToPath(goal);
    }

    nav_msgs::msg::Path Planner::writeToPath(geometry_msgs::msg::PoseStamped goal)
    {
        // world coordinate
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
        for (const auto &wcoord : wcoords) {
            // do not fill the header with timestamp or frame information.
            geometry_msgs::msg::PoseStamped pose;
            pose.pose.position.x = wcoord[0];
            pose.pose.position.y = wcoord[1];
            pose.pose.orientation.w = 1; // normalized quaternion
            path.poses.push_back(pose);
        }

        // push the goal
        // remove frame id to prevent incorrect transformations.
        goal.header.frame_id = "";
        // remove timestamp from header, otherwise there will be time extrapolation issues.
        goal.header.stamp = rclcpp::Time();
        path.poses.push_back(goal);

        // return path;
        return path;
    }

    // ======== Savitzky-Golay Smoothing ========
    void Planner::SGsmooth(std::vector<std::array<double, 2>>& coords) {
        // Assumed that inputs are regularly-spaced world coordinates.
        // new vector to store smoothed result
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
            Eigen::MatrixXd conv = kernel.transpose() * window;
            smoothed.push_back({conv(0, 0), conv(0, 1)});
        }

        // now change the referenced for in-place modification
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


    // ======== Planner Node ========
    // state representation: (mx, my, f, g, parent)
    // init with position
    PlannerNode::PlannerNode(int mx, int my) : mx(mx), my(my) {}

    // ======== Open List Implemetations ========
    // Frontier (priority queue, pq)
    bool OpenListComparator::operator()(PlannerNode *l, PlannerNode *r) const {
        // A star path fluctuate excessively due to nodes with same total cost
        // Solution: consistent tie-breaker with prior cost
        if (l->f == r->f) {return l->g>r->g;}
        return l->f > r->f;
    }

    void OpenList::queue(PlannerNode *node) {pq.push(node);}

    PlannerNode *OpenList::pop() {
        if (pq.empty())
            return nullptr;
        PlannerNode *cheapest_node = pq.top();
        pq.pop();
        return cheapest_node;
    }

    bool OpenList::empty() const {return pq.empty();}

    // ======== Nodes ========
    // Storing pointers of state in grid
    PlannerNodes::PlannerNodes(int num_cells_x, int num_cells_y) {
        size_mx = num_cells_x;
        size_my = num_cells_y;

        // Intitialization
        nodes.reserve(num_cells_x * num_cells_y); 
        for (int mx = 0; mx < size_mx; ++mx)
            for (int my = 0; my < size_my; ++my)
                nodes[mx * size_my + my] = PlannerNode(mx, my);
                // every cell in grid is all stored
    }

    PlannerNode *PlannerNodes::getNode(int mx, int my) {
        // If it is inbound (inside map), return node; Else return nullptr
        // using unsigned to handle negative values at the same time
        if ((unsigned)mx >= (unsigned)size_mx || (unsigned)my >= (unsigned)size_my) {
            return nullptr;
        }
        return &nodes[mx * size_my + my];
    }

    // ======== Heuristic Function ========
    unsigned int get_h(PlannerNode *state, int goal_mx, int goal_my) {
        // heuristic has to be O(1) for efficient operation.
        // heuristic should be consistent for correctness.
        // We use octile distance, as we use octile directions:
        int delx = std::abs(state->mx - goal_mx);
        int dely = std::abs(state->my - goal_my);
        return std::max(delx, dely) * 1000 + std::min(delx, dely) * 414;
        // use scaled unsigned instead of double
    }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Planner, nav2_core::GlobalPlanner)