# Dynamics of Machinery: Project 2

This project extends the Stephenson II six-bar mechanism of Project 1 with a plate cam and roller follower. The follower is link 6 of the mechanism, so the angular motion of the follower becomes the input of the linkage. The cam rotates at a constant angular velocity of 1 rad/s.

<p align="center">
  <img src="Images/Stephenson_Mechanism_with_Cam.png" width="450" alt="Stephenson II mechanism with cam">
</p>

The first part asks for the design of a cam and roller follower that reproduces a given follower angle variation, for which the displacement function is not specified and only a data set is given. The cam curve and pitch curve are to be obtained along with the follower motion considerations and the displacement function. In the second part, the follower motion computed in the first part is applied as the input of the mechanism, and the angular variation of link 2 is calculated and plotted. The cam pin coordinates must be chosen so that the mechanism moves fully and continuously, and the motion is animated in ADAMS. In the third part, the cam and the complete mechanism are modeled in ADAMS, and the results are compared with the MATLAB analysis, with any differences explained.

<p align="center">
  <img src="Images/Follower_Angle_Profile.png" width="450" alt="Follower angle variation">
</p>

The pin coordinates of the mechanism are A (0, 0), B (0, 25), C (35, 0), D (220, -40), E (210, 100), F (280, 60) and G (280, -20). The linear density is 1 kg/m, the surface density 1 kg/m², the force P is 200 N, and the cam angular velocity is 1 rad/s.

`MATLAB/part1.m` contains the cam design and the follower motion, and saves the displacement, velocity and acceleration data (`x1.mat`, `v1.mat`, `a1.mat`) that `MATLAB/part2.m` uses for the kinematic analysis of the mechanism. `MATLAB/Cam_Design_Data.xlsx` holds the follower angle data of the given graph. The ADAMS model is in `ADAMS/MODEL_1.bin` and `ADAMS/MODEL_1.biq`, and `ADAMS/Data.xlsx` and `ADAMS/Data.txt` hold the ADAMS results used for comparison.