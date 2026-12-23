# Dynamics of Machinery: Mini Project

This project is the design of a plate cam with an in-line roller follower, whose follower center must follow a prescribed motion consisting of a dwell, a half-rise with simple harmonic motion, a half-rise with cycloidal motion, a second dwell, a half-return with cycloidal motion, and a half-return with simple harmonic motion. The cam has a total lift of 5 in and rotates at a constant angular velocity of 1 rad/s.

<p align="center">
  <img src="Images/Follower_Motion_Diagram.png" width="450" alt="Follower center motion diagram">
</p>

| Segment | Rise and fall (in) | Output motion |
|---------|--------------------|---------------|
| β1 | 0 | Dwell |
| β2 | L2 | Half-rise simple harmonic |
| β3 | L3 | Half-rise cycloidal |
| β4 | 0 | Dwell |
| β5 | L5 | Half-return cycloidal |
| β6 | L6 | Half-return simple harmonic |

The task is to plot the first- and second-order kinematic coefficients of the follower motion and to determine the unknown rise and fall values L2, L3, L5 and L6 in the table. The design is then checked for undercutting and pressure angle, with the cam curve, the pitch curve and the pressure angle plotted as a function of cam angle. The project also asks why the motion is split into two rise and two return stages instead of a single full rise and a single full return.

`MATLAB/Cam_Roller_Follower.m` contains the MATLAB program for the follower motion, the cam and pitch profiles, the radius of curvature, and the pressure angle.