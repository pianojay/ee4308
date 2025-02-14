
What are problem(s) that could occur, when...

### 1. The lookahead distance is too large?

Increasing the lookahed distance brings similar effect to smoothing, ignoring features in proximity. As the plan path loses precision, this can wrongly ignore surrounding obstacles.

### 2. The lookahead distance is too small?

The robot's path will get closer to the plan path. This could result discontinuous and noisy robot path. Also, as there is a delay between robot's position and command, this may cause unnecessary overshoots, causing the robot to oscillate inefficiently.

### 3. The linear velocity is too large?

For fixed linear velocity $v$ and clamped angular velocity $-\Omega \leq \omega \leq \Omega$, the path radius is decided as $r = v/\omega$, where the possible values are $|r|>v/\Omega$. Increasing the velocity increases minumum magnitude of radius. So, the robot may struggle sharp turns with large curvature.

### 4. The lookahead point is to the left or right of the robot, such that $x' \approx 0$?

The path radius can be rewritten as $r = d^2/2y'$, where $d$ the distance from robot to lookahed point. In this case, $d=y'$ as $x \approx 0$, which results the required path radius $r \approx y/2$. If this required path radius length is smaller than the allowed radius ($|y/2| < v/\Omega$), the robot will never reach the point and circle around it indefinitely until the lookahed point gets updated otherwise.

### 5. The lookahead point is behind the robot, such that $x' < 0$?

If the point is right behind the robot ($y=0$), the path radius reaches infinity from the equation (= the curvature is zero). Since time is positive, the robot will never reach the point behind it as it can only move forward.

In summary, with the minimum path radius $|r|>v/\Omega$ defined, the robot will never reach the following locus of points:
1. inside the minimum radius circle (due to clamped angular velocity)

and

2. the points on $-x'$ axis,

with current implementation.