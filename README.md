EE4308 Lab1 and Project 1 (team 05)
===
[Lab 1 Manual](docs/lab1.md) &nbsp;&nbsp;&nbsp; [Lab 1 Answer Sheet](docs/lab1_answers.md) &nbsp;&nbsp;&nbsp;
[Project 1 Manual](docs/proj1.md) &nbsp;&nbsp;&nbsp; [Tips](docs/tips.md)
### ✅ To Do:

- [ ] **1. Improve the controller for corner cases**
  - [ ] **(i) Regulated Pure Pursuit**
    - **Curvature Heuristic:** Adjust linear velocity to accommodate inside-circle situations. `curvature_threshold`
    - **Proximity Heuristic:** Reduce velocity as proximity decreases. `proximity_threshold`
    - **Variable Lookahead:** Increase lookahead distance when moving faster. `lookahead_gain`
  - [ ] **(ii) Rotating to User-Defined Goal Orientation**
    - Additional requirement for final orientation.
  - [ ] **Obstacle Heuristic Implementation**
    - A **subscriber** to the laser scan topic is required.

- [ ] **2. Planner (A* or Theta*)**
  - You can improve it using **post-processing** or **Theta* algorithm**.

- [ ] **3. Smoother (Savitzky-Golay)**
  - **???** _(Specify smoothing goals)_

- [ ] **4. Physical Experiments (after implementation)**
  - 📅 **Create an appointment!!!**

---
