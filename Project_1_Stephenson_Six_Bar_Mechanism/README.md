# Dynamics of Machinery: Project 1

This project studies the kinematic and dynamic behavior of a Stephenson II six-bar mechanism, which is derived from the crank-rocker four-bar linkage. The link lengths and angles are chosen so that the input link rotates fully and continuously, and the motion is verified in the SAM and ADAMS simulation software.

<p align="center">
  <img src="Images/Stephenson_II_Mechanism.png" width="450" alt="Stephenson II six-bar mechanism">
</p>

The kinematic part asks for a program that, for given link lengths and input angular velocity, computes the angular velocities and accelerations of links 3, 4 and 5 over 10 seconds using vector loop equations, and animates the mechanism. The dynamic part asks for the joint forces at D, E and F and the input torque over one full cycle, together with the complete force matrix. All results are then compared with the simulation software, and the sources of error are discussed.

The loading and parameters are: linear density 1 kg/m, surface density 1 kg/m², forces P = 200 N, torque T = 20 N·m, and an input angular velocity of 1 rad/s for link 2.

`MATLAB/Stephenson_Six_Bar.m` contains the MATLAB analysis of the mechanism. `SAM/Stephenson_Six_Bar.sam` is the SAM model, and `ADAMS/Stephenson_Six_Bar.bin` and `ADAMS/Stephenson_Six_Bar.biq` are the ADAMS model files, both used for verification.