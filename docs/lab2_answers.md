1. Determine the expression for $a_{z,k}$.

Empirically, the following allowed better estimation for drone's trajectory:

$a_{z,k} = u_{z,k} -\texttt{GRAVITY}$

Reasoning: If the drone free-falls, the sensor reads no acceleration.
Consider keeping the drone's z-acceleration constant on Earth; This is equivalent to constant upward acceleration in drone's frame of reference. As we consider this state to be the neutral state for world frame, we subtract the gravitational acceleration from the sensor reading.


2. What are the matrix / vector sizes for $\mathbf{H}$, the innovation, the innovation covariance, and $\mathbf{K}$?

$\mathbf{H}$: 1x2 row vector
innovation: scalar (1x1)
innovation covariance: scalar (1x1)
$\mathbf{K}$: 2x1 vector


3. In order to determine $\sigma_{snr,z}^2$, one way is to make the drone stationary and collect about 100 samples from the sonar sensor and determine the variance from the samples. 
However, the drone may slowly drift upwards. 
In this situation, concisely describe your process of determining $\sigma_{snr,z}^2$ by using a best fit line and further tuning. An essay is **not** expected for this answer.

Let's assume there is no input, $a_{z,k}=0$, and the drone's real z-velocity $v$ from drifting remains constant throughout the sampling. The noize will be assumed to follow zero-mean Gaussian distribution with zero autocovariance.

Then, the data from sonar is expected to follow a linear trend $z=wt+b$. The maximum likelihood estimation for gaussian noise can be done by least squares fit (linear regression). This will give a line estimating 'true' position of the drone for each moment.

Given that the line is fit, we can now calculate deviation between estimated true position for each sampled data, and calculate $\sigma_{snr,z}^2$.

In similar fashion, `imu_var_z` can also be calculated, assuming constant acceleration in this case.