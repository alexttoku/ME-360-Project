# Forward Kinematics of a Planar Stewart Platform

**Winry Cigna**<br>
Department of Mechanical Engineering<br>
University of Hawaii at Manoa<br>
Honolulu, US<br>
<winryc@hawaii.edu>

**Brytnee Farley**<br>
Department of Mechanical Engineering<br>
University of Hawaii at Manoa<br>
Honolulu, US<br>
<bfarley8@hawaii.edu>

**Kate Kaneshiro**<br>
Department of Mechanical Engineering<br>
University of Hawaii at Manoa<br>
Honolulu, US<br>
<kate24@hawaii.edu>

**Taylor Todd**<br>
Department of Mechanical Engineering<br>
University of Hawaii at Manoa<br>
Honolulu, US<br>
<ttodd3@hawaii.edu>

**Alex Tokunaga**<br>
Department of Mechanical Engineering<br>
University of Hawaii at Manoa<br>
Honolulu, US<br>
<alextok@hawaii.edu>

**Abstract**—A single set of strut lengths can give multiple possible poses for a planar Stewart platform. This makes determining the platform’s pose using forward kinematics more difficult. We reduced the three strut-length constraints to one nonlinear equation in the platform’s angle. We used a Python solver to identify roots based on sign changes and refined them using the bisection method. The resulting poses were then verified using inverse kinematics. Our solver reproduced Sauer’s two-, four- and six-pose examples. We conducted four parameter sweeps over strut length, anchor position, platform size and strut motion. In varying the anchor position, we found a case where two different positions of the platform had the same angle. In following a prescribed motion, choosing the pose closest to the previous pose caused the solver to switch assembly modes after 6.94 s. Using the previous two poses to predict the next pose kept the angular error below $10^{-12}$ rad throughout the cycle.

**Keywords**—Stewart platform, parallel manipulator, forward kinematics, root finding

## I. INTRODUCTION AND MOTIVATION

Stewart introduced a six-degree-of-freedom platform that used variable-length struts and was originally developed as a base for flight simulators [1]. Since then, parallel manipulators of this type have been used in a variety of applications, including motion simulators, machine tools, telescopes, and precision positioning stages [2]. These systems offer high stiffness and accuracy, but their kinematics can be more challenging than those of serial robotic arms. While inverse kinematics, which involves determining the required strut lengths for a desired platform position and orientation, is relatively straightforward, forward kinematics is much more complex because it requires determining the platform’s pose from a given set of strut lengths [2], [3].

This complexity creates challenges in practical applications. Both control systems and calibration processes require accurate knowledge of the platform’s actual pose. Additionally, a single set of strut lengths can correspond to multiple valid platform configurations, known as assembly modes. This makes it important for a controller to identify which configuration the platform is currently in. Singular configurations, where multiple assembly modes merge, can also affect the platform’s controllability and positioning accuracy [4].

In this study, we examine the planar Stewart platform described by Sauer [3]. The system consists of a triangular platform with side lengths $L_1$, $L_2$, and $L_3$, and an angle $\gamma$. The platform is connected to three fixed anchors through struts with lengths $p_1$, $p_2$, and $p_3$. These anchors are located at $(0, 0)$, $(x_1, 0)$, and $(x_2, y_2)$. Our goal with this project is to build a forward kinematics solver and explore how changing the strut length, anchor position, and platform size influences the number of possible poses. We also look at how to determine which of these poses the platform is in as the strut lengths change.

![Planar Stewart platform geometry and anchor positions](figures/fig-01-platform.jpg)

**Fig. 1.** Diagram of the planar Stewart platform, adapted from Sauer [3], showing anchors, struts $p_1$ to $p_3$, triangle sides $L_1$ to $L_3$, angle $\gamma$, and pose $(x, y, \theta)$.

## II. METHOD

### A. Problem Formulation

The platform pose is defined by $(x, y, \theta)$, with one of the platform’s corners at $(x, y)$, which we will refer to as the base vertex from now on. The other two corners lie at $(x + L_3 \cos\theta, y + L_3 \sin\theta)$ and $(x + L_2 \cos(\theta + \gamma), y + L_2 \sin(\theta + \gamma))$. Writing the three strut-length constraints and eliminating $x$ and $y$ leaves one equation in $\theta$ [3].

$$
f(\theta) = N_1^2 + N_2^2 - p_1^2 D^2 = 0\tag{1}
$$

$$
x = \frac{N_1}{D}, \qquad y = \frac{N_2}{D}\tag{2}
$$

We calculate the terms in (1) and (2) using the following auxiliary quantities [3].

$$
A_2 = L_3 \cos\theta - x_1, \qquad B_2 = L_3 \sin\theta\tag{3}
$$

$$
A_3 = L_2 \cos(\theta + \gamma) - x_2, \qquad B_3 = L_2 \sin(\theta + \gamma) - y_2\tag{4}
$$

$$
\begin{aligned}
N_1 &= B_3(p_2^2 - p_1^2 - A_2^2 - B_2^2) \\
    &\quad - B_2(p_3^2 - p_1^2 - A_3^2 - B_3^2)
\end{aligned}\tag{5}
$$

$$
\begin{aligned}
N_2 &= -A_3(p_2^2 - p_1^2 - A_2^2 - B_2^2) \\
    &\quad + A_2(p_3^2 - p_1^2 - A_3^2 - B_3^2)
\end{aligned}\tag{6}
$$

$$
D = 2(A_2 B_3 - B_2 A_3)\tag{7}
$$

For a given set of strut lengths and anchor positions, $f(\theta)$ repeats every $2\pi$ radians. Evaluating $f(\theta)$ across $[-\pi, \pi]$ covers one full rotation of the platform [3]. Since $-\pi$ and $\pi$ give the same orientation, we only count this orientation once.

### B. Root Bracketing

To find the roots and their associated poses, we evaluate $f(\theta)$ at 20,001 equally spaced angles over $[-\pi, \pi]$. This gives us a spacing of approximately $0.000314$ rad. We keep any angle where the function equals zero. If the sign of the function changes between two consecutive evaluations, there is at least one root in that interval.

Each of these intervals is then narrowed down using the bisection method. The midpoint is evaluated, and the half that still has a sign change is kept. If the midpoint is a root, we stop. For an initial interval $[a,b]$ containing a root $\theta^*$, the error in the midpoint $\theta_n$ after $n$ halvings is bounded by [3]

$$
\left|\theta_n - \theta^*\right| \leq \frac{b-a}{2^{n+1}}\tag{8}
$$

This means the upper bound on the error is halved every step [3]. Once the half-width of the interval is at most $10^{-12}$ rad, we stop. This normally took 28 iterations per root. The final $\theta$ is then used to find $x$ and $y$ from (2). When $|D| < 10^{-10}$, we skip the division and record the case for further investigation.

### C. Verification

Every pose produced by our forward kinematics calculations is verified using the inverse kinematics of the same platform position. We compare the input strut lengths $(p_1, p_2, p_3)$ with the three strut lengths calculated from the resulting pose and record the largest absolute difference.

When $D$ is small, a small error in $\theta$ can result in a much larger error in $x$ and $y$. If the difference in any of the strut lengths exceeds $10^{-10}$, we repeat the bisection with a tolerance of $10^{-16}$ rad or until the midpoint can no longer be distinguished from an endpoint. The program stops if the resulting error is nonfinite or exceeds $10^{-8}$ in the length units used for the platform. In addition to verifying the strut lengths, we compared our calculated number of possible poses with the two-, four- and six-pose examples from Sauer’s Stewart Platform Reality Check [3].

### D. Implementation

Our forward kinematics solver utilizes Python 3.14.7 with NumPy 2.5.5 for the numerical calculations and Matplotlib 3.11.2 for the plots and animations. We used Git for version control and Astral’s uv to manage the virtual environment and dependencies. The dependencies are listed in `pyproject.toml`. Running `run_all.py` reproduces the textbook checks and the four parameter sweeps.

For Sweeps 1 through 3, we compared the number of poses at consecutive values of the parameter being changed. If the counts differed, we used bisection again, this time on the parameter being varied. We kept the half where the count changed until the interval was at most $10^{-6}$ wide. The resulting transition values are estimates. To check the effect of the spacing between angles, we repeated selected calculations with 400,001 angles.

## III. RESULTS

### A. Solver Validation

Our forward kinematics solver produced the results in Figures 2 and 3 using the same anchor positions, strut lengths and platform dimensions as the two-pose example from Sauer’s Stewart Platform Reality Check [3]. The roots in Figure 2 are $\theta = -\pi/4$ and $\theta = \pi/4$. Using (2), we found the corresponding base vertices to be $(1,2)$ and $(2,1)$, respectively.

![Forward kinematics equation with both roots marked](figures/fig-02-roots.png)

**Fig. 2.** Roots of the forward kinematics equation for Sauer’s two-pose example [3].

![Two poses calculated from the roots in Figure 2](figures/fig-03-solver-poses.png)

**Fig. 3.** Poses calculated by our forward kinematics solver for the two-pose example [3].

![Two platform poses from the textbook](figures/fig-04-textbook-poses.png)

**Fig. 4.** Resulting poses provided in Sauer’s two-pose example [3].

We can see by comparing Figures 3 and 4 that our forward kinematics solver produced the same two poses as the textbook. We also ran the solver for the four- and six-pose examples. Table I shows the largest difference between the input and calculated strut lengths over all poses for each example.

**TABLE I. VERIFICATION OF SAUER’S EXAMPLES**

| Strut lengths $(p_1,p_2,p_3)$ | Expected poses | Poses found | Maximum strut-length error |
| --- | ---: | ---: | ---: |
| $(\sqrt{5},\sqrt{5},\sqrt{5})$ | 2 | 2 | $5.24 \times 10^{-13}$ |
| $(5,5,3)$ | 4 | 4 | $3.23 \times 10^{-12}$ |
| $(5,7,3)$ | 6 | 6 | $8.07 \times 10^{-12}$ |

For the parameter sweeps, we started with Sauer’s four-pose example. The anchors were located at $(0,0)$, $(5,0)$ and $(0,6)$, with $L_1 = L_3 = 3$, $L_2 = 3\sqrt{2}$ and $\gamma = \pi/4$. The strut lengths were $(5,5,3)$.

### B. Sweep 1: Strut Length $p_2$

$p_2$ was changed from 0.5 to 12 in steps of 0.01 and every other parameter was held constant at Sauer’s four-pose values ($p_1 = 5$, $p_3 = 3$). At each of the 1,151 values of $p_2$, the solver counted the poses that satisfied the three strut lengths. Figure 5 shows that as $p_2$ increases, the pose count goes up from 0 to 6 and then back down again to 0. The count changes by two at approximately 3.711, 4.864, 6.967, 7.022, 7.849 and 9.262.

The range of $p_2$ that gives six poses is only about 0.055 wide. Sauer’s six-pose example with $p_2 = 7$ falls inside that range. To check both ends of the range, we found four poses at $p_2 = 6.967$ and six at $p_2 = 6.968$. At the other end, we found six poses at $p_2 = 7.022$ and four at $p_2 = 7.023$. Both angular grids gave the same counts at these values.

![Number of platform poses versus second strut length](figures/fig-05-pose-count.png)

**Fig. 5.** Number of poses for each value of $p_2$ with $p_1 = 5$ and $p_3 = 3$.

### C. Sweep 2: Anchor Position $x_1$

In Sweep 2, we varied the position of anchor 2 along the x-axis while keeping anchor 3 fixed at $(0,6)$. We tested 976 positions by changing $x_1$ from 0.25 to 10 in steps of 0.01 while holding the platform dimensions and strut lengths constant. This allowed us to see how moving just one anchor affected the number of possible poses.

As shown in Figure 6, the pose count increased from two to four at approximately $x_1 = 1.0040$ and from four to six at $x_1 = 2.9713$. The count then decreased to four at 3.0265, two at 5.1863 and zero at 8.6920. With Sauer’s original anchor position of $x_1 = 5$, moving anchor 2 to the right by just over 0.1863 length units reduced the number of poses from four to two.

![Pose count as anchor 2 moves, with separate markers for the scan and circle calculation at x1 equal to 3](figures/fig-06-anchor-position.png)

**Fig. 6.** Number of poses as anchor 2 moves along the x-axis. At $x_1 = 3$, the red mark shows the four poses found using (2) and the green mark includes two additional poses found from the strut-length constraints.

One result that stood out to us was the drop from six poses to four right in the middle of the six-pose range. At $x_1 = 2.9999$ and $3.0001$, increasing the number of angles from 20,001 to 400,001 increased the number of poses found from four to six. At exactly $x_1 = 3$, both grids still gave us four poses.

Looking back at (3), when $x_1 = L_3 = 3$ and $\theta = 0$, both $A_2$ and $B_2$ are zero. This makes $D = 0$, so we cannot use (2) to find the base vertex. At this angle the first two struts give the same constraint. The remaining two equations are $x^2 + y^2 = 25$ and $(x+3)^2 + (y-3)^2 = 9$. Subtracting the first from the second gives us $y = x + 17/3$.

Substituting back into the first equation gave us two base vertices, approximately $(-4.9481,0.7186)$ and $(-0.7186,4.9481)$. Using the unrounded positions, all three calculated strut lengths agreed with the input lengths to within $9 \times 10^{-16}$. This brought the total back to six poses. In this case, two different poses had the same platform angle.

### D. Sweep 3: Platform Size

To change the size of the platform while keeping its shape the same, we multiplied all three side lengths by a scale factor $s$ from 0.2 to 2.0 in steps of 0.005. We held $\gamma$ at $\pi/4$ and kept the anchors and struts at Sauer’s four-pose values. A scale factor of 1 gives us the original platform.

Figure 7 shows that increasing the size of the platform did not always increase the number of possible poses. We started with two poses and found a small range of four poses between approximately $s = 0.3001$ and $0.3131$. The count went back down to two, then increased to four at 0.6596 and six at 1.5496. At 1.8353, the count decreased to four and stayed at four up to $s = 2$.

![Number of poses versus the uniform scale factor](figures/fig-07-platform-size.png)

**Fig. 7.** Number of poses as all three sides of the platform are scaled by $s$ with $\gamma = \pi/4$.

Of the 361 sizes we tested, only $s = 0.305$ and $0.310$ fell inside the first four-pose range. Had we changed $s$ in steps of 0.02, we would have gone from 0.300 to 0.320 and missed this range completely. We checked the count again at $s = 0.300$, 0.301, 0.305, 0.313 and 0.314. Both angular grids gave us two, four, four, four and two poses, respectively.

### E. Sweep 4: Simultaneous Strut Actuation

Sweeps one to three changed one parameter at a time with the platform held still. In the first part of Sweep 4, all three struts change length at the same time, so the platform moves continuously. From one instant to the next, the solver has to decide which of the possible poses the platform is in. In the second part, we looked at whether we could return the struts to their original lengths and end up in a different pose.

**1) Prescribed motion and pose tracking**

We used Sauer’s four-pose geometry and numbered the poses from 1 to 4 in order of increasing $\theta$. We started at pose 2, where $(x_0,y_0,\theta_0)$ was approximately $(-0.9147,4.9156,-0.3310)$.

For the prescribed path, we did not choose the strut histories directly. Instead, we prescribed a smooth closed motion of the platform and used inverse kinematics to find the strut lengths that produce it. Over one cycle the base vertex traces an ellipse while the platform rocks through an angle of plus or minus 20 degrees about its starting orientation. We set the period to 10 s, giving us $\omega = 2\pi/10$ rad/s.

$$
\begin{aligned}
x(t) &= x_0 + 0.8\sin(\omega t), \\
y(t) &= y_0 + 0.5(1 - \cos(\omega t)), \\
\theta(t) &= \theta_0 + (\pi/9)\sin(\omega t)
\end{aligned}\tag{9}
$$

$$
p_i(t) = \left\|c_i(t) - a_i\right\|, \qquad i = 1, 2, 3\tag{10}
$$

In (10), $c_i(t)$ is the position of corner $i$ and $a_i$ is the position of its fixed anchor. Because the pose is prescribed, the correct answer is known at every instant, so the forward kinematics solver can be checked against it. Figure 8 shows the three strut lengths needed to produce this motion. Even though $p_1$ and $p_2$ both start and end at 5, $p_2$ reaches its maximum length at 3.49 s, about 2 s before $p_1$ reaches its maximum.

![Lengths of the three struts over one ten-second cycle](figures/fig-08-strut-lengths.png)

**Fig. 8.** Strut lengths calculated using inverse kinematics for the prescribed motion in (9).

For root tracking, the cycle was divided into 720 intervals of 0.5 degrees of phase, giving us 721 samples including the start and end of the cycle. At each sample the strut lengths from (10) were passed to the forward kinematics solver. The solver found four poses at every sample, so we had to decide which pose continued the previous motion.

We tried two ways of making this decision. The first was to choose the pose closest to the previous pose. The second was to choose the pose closest to a linear prediction from the previous two steps. For the angle, the prediction at step $k$ was

$$
\theta_{\mathrm{pred}} = 2\theta_{k-1} - \theta_{k-2}\tag{11}
$$

We used the same calculation for $x$ and $y$. Both methods started at the known pose and used the previous pose for the first step. To determine which pose was closest, we added the distance between the two base vertices to the absolute value of the smaller angular difference in radians. We gave both terms equal numerical weight in the units used for this problem.

Figure 9 shows the resulting corner trajectories using the prediction method. As expected, corner 1 traced the prescribed ellipse. Corner 2 followed a longer, tilted path and corner 3 traced a narrow loop as the platform rotated back and forth. All three corners returned to their starting positions.

![Paths of the three corners and the platform at the start of the cycle](figures/fig-09-corner-paths.png)

**Fig. 9.** Corner trajectories for the prescribed motion in Sweep 4. The triangle shows the platform at $t = 0$.

The two methods appeared to follow the same motion until about 6.94 s. At this point, the pose closest to the previous pose belonged to a different assembly mode. We can see in Figure 10 that the angle for this method started increasing while the prescribed angle was still decreasing. By the end of the cycle the solver had selected pose 1 instead of returning to pose 2.

![Prescribed angle and the angles selected by both tracking methods](figures/fig-10-angle-tracking.png)

**Fig. 10.** Prescribed and calculated platform angles over one cycle. The angle selected using the prediction method overlaps the prescribed angle.

Using the previous two poses to predict the next pose, we matched the prescribed angle to within $10^{-12}$ rad at every step. Table II gives the largest error in the position of the base vertex and the largest angular error for each method.

**TABLE II. MAXIMUM TRACKING ERRORS OVER ONE CYCLE**

| Tracking method | Position error (length units) | Angular error (rad) |
| --- | ---: | ---: |
| Closest to previous pose | 0.47639 | 0.38984 |
| Closest to predicted pose | $6.72 \times 10^{-12}$ | $5.84 \times 10^{-13}$ |

**2) Switching between assembly modes**

In the first part of Sweep 4, we wanted the platform to return to the same pose. For the second part, we wanted to see if we could start and end with the same three strut lengths but follow a path to a different pose. We started from each of the four poses for $(p_1,p_2,p_3) = (5,5,3)$ and increased $p_2$ while keeping $p_1$ and $p_3$ constant.

At each step we followed the pose closest to the previous one. If the solver found no poses or the closest pose differed in angle by more than 0.2 rad, we went back to the last successful value of $p_2$. At that value, we selected the closest other pose and reversed the direction in which we were changing $p_2$. We repeated this process until $p_2$ returned to 5. We ran the calculation first with a step size of 0.002 and then with a step size of 0.001.

![Platform angle versus second strut length showing the two pairs of switching paths](figures/fig-11-switching-paths.png)

**Fig. 11.** Platform angle as $p_2$ changes. The gray points show the calculated solutions. The colored curves show the paths followed between poses 1 and 2 and between poses 3 and 4.

Figure 11 shows why the starting pose made a difference. Starting in pose 3, we increased $p_2$ to 9.262 and then followed the other branch back to pose 4. Starting in pose 1, we had to reverse direction three times to reach pose 2 using the same procedure. Table III lists the values of $p_2$ in the order we reached them.

**TABLE III. ESTIMATED REVERSAL POINTS AND RESULTING POSES**

| Starting pose | $p_2$ at reversal, step 0.002 | $p_2$ at reversal, step 0.001 | Ending pose |
| ---: | --- | --- | ---: |
| 1 | 7.022, 6.968, 7.848 | 7.022, 6.968, 7.849 | 2 |
| 2 | 7.848, 6.968, 7.022 | 7.849, 6.968, 7.022 | 1 |
| 3 | 9.262 | 9.262 | 4 |
| 4 | 9.262 | 9.262 | 3 |

Both step sizes gave the same ending poses. The largest difference between a reversal point and the nearest transition from Sweep 1 decreased from 0.001087 to 0.000656 when we cut the step size in half. At the end of all eight runs, the largest difference between a calculated strut length and its original length was $3.23 \times 10^{-12}$.

### F. Engineering Implications

Understanding how the number of possible poses changes with the platform dimensions and strut extensions gives engineers and designers a way to identify where motion planning may become difficult. For example, in Sweep 2 we reduced the number of possible poses from four to two by moving one anchor while keeping all three strut lengths the same.

For a controller, knowing the strut lengths alone still leaves the question of which pose the platform is in. At the end of the prescribed motion in Sweep 4, both tracking methods gave us the correct strut lengths. However, the base vertex for one of the methods was 0.476 length units away from where it was supposed to be. A measurement of the base vertex position could help identify the starting pose and provide a check on the calculated position during motion. This would be especially useful in the case we found in Sweep 2 where even the platform angle was the same for two different poses.

## IV. DISCUSSION

Our solver produced the same number of poses as the textbook examples of forward kinematics. Over the 2,488 input values in Sweeps 1 through 3 and the corresponding searches for changes in pose count, the largest strut-length error was $9.90 \times 10^{-11}$. This occurred in Sweep 2 at $x_1 = 2.91$. Checking the strut lengths tells us how well a calculated pose satisfies the constraints. A pose that the solver missed would never go through this check.

We identified a few places where our solver could break down and miss possible poses. If $f(\theta)$ has a root that touches the x-axis without crossing it, similar to a parabola with its vertex on the x-axis, our sign-change method will miss that root unless we happen to evaluate the function at the root. Another instance where root bracketing can fail is when two roots fall between consecutive evaluations of $f(\theta)$. The function can have the same sign at both ends of the interval.

In Sweep 2, evaluating the function at more angles helped just to either side of $x_1 = 3$. At exactly 3, the problem was in calculating the base vertex from (2). Decreasing the angular spacing could not correct the division by zero. Going back to the original strut-length constraints allowed us to find both positions at $\theta = 0$.

Sweep 3 showed a separate limitation. Even if we had found every pose at each size we tested, we could still have missed the small four-pose range by taking too large of a step in platform size. Bisection on the scale factor only starts when the counts at the two ends of a step differ.

When two assembly modes merge, the corresponding roots can meet at a double root. The changes by two in Sweep 1 and the reversal points in Sweep 4 are consistent with this behavior. However, we used the same solver for both sweeps and explicitly selected another branch at each reversal. The agreement shows that the reversals occurred close to the changes in pose count detected in Sweep 1. To determine whether the platform can move continuously through these points, we would need to check that the positions and angles on both branches approach the same pose as the step size decreases.

The prediction method worked well for the smooth motion we prescribed. We knew the initial pose and calculated the strut lengths directly from that motion. In an actual system, errors in the measured strut lengths and the time between measurements could affect which pose the controller selects. The relative weight given to position and angle would also need to be adjusted if the length units were changed.

## V. CONCLUSION

We built a forward kinematics solver for a planar Stewart platform and reproduced Sauer’s two-, four- and six-pose examples. Changing the strut length, anchor position, or platform size changed how many poses were possible. In varying the anchor position, we found that two different positions of the platform could have the same angle and the same three strut lengths.

Following the prescribed motion worked best when the solver predicted the next pose using the previous two poses. This kept the angular error below $10^{-12}$ rad throughout the cycle. When we deliberately followed another branch, we returned to the original strut lengths in a different pose for each of the four starting poses. Future work could include checking the motion near the estimated reversal points, adding actual strut travel limits, and extending the solver to a full 3D Stewart platform.

## ACKNOWLEDGMENT

Winry Cigna developed the core forward kinematics solver and validated it against Sauer’s examples. Brytnee Farley carried out Sweep 1, Kate Kaneshiro carried out Sweep 2, Taylor Todd carried out Sweep 3, and Alex Tokunaga carried out Sweep 4.

We used Anthropic’s Claude to assist with the original Python code and OpenAI’s Codex to help revise the code, verify the numerical results, prepare the figures and tables, and draft and edit portions of this report.

## REFERENCES

[1] D. Stewart, “A platform with six degrees of freedom,” Proc. Inst. Mech. Eng., vol. 180, no. 1, pp. 371–386, 1965.

[2] J.-P. Merlet, Parallel Robots, 2nd ed. Dordrecht, Netherlands: Springer, 2006.

[3] T. Sauer, Numerical Analysis, 3rd ed. Hoboken, NJ: Pearson, 2018, ch. 1, Reality Check 1.

[4] C. Gosselin and J. Angeles, “Singularity analysis of closed-loop kinematic chains,” IEEE Trans. Robot. Autom., vol. 6, no. 3, pp. 281–290, 1990.
