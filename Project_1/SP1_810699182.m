clc,clear,close

%% Data in SI units:

lambda = 1; %(Kg/m)
sigma = 1; %(Kg/m^2)
T = 20; %(N.m)
P = 200; %(N)
omega2 = 1; %(rad/s)

% Length (mm)
L2 = sqrt(46.72526^2+16.66849^2);
L3 = sqrt((240.69940-1.67665)^2+(40.53413-36.10778)^2);
L4 = sqrt((259.88024-46.72526)^2+(16.66849+61.27186)^2);
L5 = sqrt((290.12695-259.88024)^2+(58.97725+61.27186)^2);
L6 = sqrt((290.12695-280)^2+(58.97725+20)^2);
L7 = sqrt(1.67665^2+40.53413^2);
L8 = sqrt((290.12695-240.69940)^2+(58.97725-36.10778)^2);
BC = sqrt((46.72526-1.67665)^2+(40.53413-16.66849)^2);
DE = sqrt((259.88024-240.69940)^2+(36.10778+61.27186)^2);

% Angle (rad)
alpha = acos((L2^2+L7^2-BC^2)/(2*L2*L7));
beta = 2*pi - acos((L5^2+L8^2-DE^2)/(2*L5*L8));
theta2_0 = acos(46.72526/L2); %(rad)

% Perimeter (mm)
P2 = L2 + L7 + sqrt((46.72526-1.67665)^2+(40.53413-16.66849)^2);
P5 = L5 + L8 + sqrt((259.88024-240.69940)^2+(36.10778+61.27186)^2);

% Area (mm^2)
A2 = sqrt(P2/2*(P2/2-L2)*(P2/2-L7)*(P2/2-BC));
A5 = sqrt(P5/2*(P5/2-L5)*(P5/2-L8)*(P5/2-DE));

% Mass (Kg)
m2 = sigma * A2 / (10^6);
m3 = lambda * L3 / 1000;
m4 = lambda * L4 / 1000;
m5 = sigma * A5 / (10^6);
m6 = lambda * L6 / 1000;
 
% Mass moment of Inertia (Kg.mm^2)
I2 = 0.1658960034;
I3 = 1.9665888075 / 1000;
I4 = 1.8681743778 / 1000;
I5 = 0.4690107128;
I6 = 6.704556301 / 10000;


%% Kinematics

syms theta3 omega3 alpha3 theta4 omega4 alpha4 theta5 omega5 alpha5 theta6 omega6 alpha6

steps = 0.01;
time = 10;
t = 0 : steps : time;

% Loop 1 & 2:
Theta3 = [];
Omega3 = [];
Alpha3 = [];
Theta4 = [];
Omega4 = [];
Alpha4 = [];
Theta5 = [];
Omega5 = [];
Alpha5 = [];
Theta6 = [];
Omega6 = [];
Alpha6 = [];

% Loop 1:   r0 + r1 + r2 + r4 + r5 + r6 = 0
% Loop 2:   r0 + r1 + r3 + r6 + r7 + r8 = 0

for t =0 : steps : time

    theta2 = theta2_0 + t;
    i = floor((t/steps + 1));

    % Loop 1 position:
        % Real:      r0*cos(theta0) + r1*cos(theta1) + r2*cos(theta2) + r4*cos(theta4) + r5*cos(theta5) + r6*cos(theta6) = 0
        % Imaginary: r0*sin(theta0) + r1*sin(theta1) + r2*sin(theta2) + r4*sin(theta4) + r5*sin(theta5) + r6*sin(theta6) = 0

    loop_1_pos_R = 280*cos(pi) + 20*cos(pi/2) + L2*cos(theta2) + L4*cos(theta4) + L5*cos(theta5) + L6*cos(theta6) == 0;
    loop_1_pos_I = 280*sin(pi) + 20*sin(pi/2) + L2*sin(theta2) + L4*sin(theta4) + L5*sin(theta5) + L6*sin(theta6) == 0;

    % Loop 2 position:
        % Real:      r0*cos(theta0) + r1*cos(theta1) + r3*cos(theta3) + r6*cos(theta6) + r7*cos(theta7) + r8*cos(theta8) = 0
        % Imaginary: r0*sin(theta0) + r1*sin(theta1) + r3*sin(theta3) + r6*sin(theta6) + r7*sin(theta7) + r8*sin(theta8) = 0

    loop_2_pos_R = 280*cos(pi) + 20*cos(pi/2) + L3*cos(theta3) + L6*cos(theta6) + L7*cos(theta2 + alpha) + L8*cos(theta5 + beta) == 0;  
    loop_2_pos_I = 280*sin(pi) + 20*sin(pi/2) + L3*sin(theta3) + L6*sin(theta6) + L7*sin(theta2 + alpha) + L8*sin(theta5 + beta) == 0;

    Ans1 = vpasolve([loop_1_pos_R,loop_1_pos_I,loop_2_pos_R,loop_2_pos_I],[theta3,theta4,theta5,theta6],[-0.0185,-0.3505,1.4371,4.6678]);
    Theta3 = [Theta3;double(vpa(Ans1.theta3))];
    Theta4 = [Theta4;double(vpa(Ans1.theta4))];
    Theta5 = [Theta5;double(vpa(Ans1.theta5))];
    Theta6 = [Theta6;double(vpa(Ans1.theta6))];
    
end


for t = 0 : steps : time

    theta2 = theta2_0+t;
    i=floor((t/steps+1));

    % Loop 1 velocity:
        % Real:     -r2*omega2*sin(theta2) - r4*omega4*sin(theta4) - r5*omega5*sin(theta5) - r6*omega6*sin(theta6) == 0
        % Imaginary: r2*omega2*cos(theta2) + r4*omega4*cos(theta4) + r5*omega5*cos(theta5) + r6*omega6*cos(theta6) == 0

    loop_1_vel_R = -L2*omega2*sin(theta2) - L4*omega4*sin(Theta4(i)) - L5*omega5*sin(Theta5(i)) - L6*omega6*sin(Theta6(i)) == 0;
    loop_1_vel_I =  L2*omega2*cos(theta2) + L4*omega4*cos(Theta4(i)) + L5*omega5*cos(Theta5(i)) + L6*omega6*cos(Theta6(i)) == 0;

    % Loop 2 velocity:
        % Real:     -r3*omega3*sin(theta3) - r6*omega6*sin(theta6) - r7*omega7*sin(theta7) - r8*omega8*sin(theta8) == 0
        % Imaginary: r3*omega3*cos(theta3) + r6*omega6*cos(theta6) + r7*omega7*cos(theta7) + r8*omega8*cos(theta8) == 0
    
    loop_2_vel_R = -L3*omega3*sin(Theta3(i)) - L6*omega6*sin(Theta6(i)) - L7*omega2*sin(theta2 + alpha) - L8*omega5*sin(Theta5(i) + beta) == 0;
    loop_2_vel_I =  L3*omega3*cos(Theta3(i)) + L6*omega6*cos(Theta6(i)) + L7*omega2*cos(theta2 + alpha) + L8*omega5*cos(Theta5(i) + beta) == 0;

    Ans2 = vpasolve([loop_1_vel_R,loop_1_vel_I,loop_2_vel_R,loop_2_vel_I],[omega3,omega4,omega5,omega6],[0,0,0,0]);
    Omega3 = [Omega3;double(vpa(Ans2.omega3))];
    Omega4 = [Omega4;double(vpa(Ans2.omega4))];
    Omega5 = [Omega5;double(vpa(Ans2.omega5))];
    Omega6 = [Omega6;double(vpa(Ans2.omega6))];

end


for t = 0 : steps : time

    theta2 = theta2_0+t;
    i=floor((t/steps+1));

    % Loop 1 acceleration:
        % Real:      -r2*omega2^2*cos(theta2) - r4*alpha4*sin(theta4) - r4*omega4^2*cos(theta4) - r5*alpha5*sin(theta5) - r5*omega5^2*cos(theta5) - r6*alpha6*sin(theta6) - r6*omega6^2*cos(theta6) == 0
        % Imaginary: -r2*omega2^2*sin(theta2) + r4*alpha4*cos(theta4) - r4*omega4^2*sin(theta4) + r5*alpha5*cos(theta5) - r5*omega5^2*sin(theta5) + r6*alpha6*cos(theta6) - r6*omega6^2*sin(theta6) == 0

    loop_1_acc_R = -L2*(omega2^2)*cos(theta2) - L4*alpha4*sin(Theta4(i)) - L4*(Omega4(i)^2)*cos(Theta4(i)) - L5*alpha5*sin(Theta5(i)) - L5*(Omega5(i)^2)*cos(Theta5(i)) - L6*alpha6*sin(Theta6(i)) - L6*(Omega6(i)^2)*cos(Theta6(i)) == 0;
    loop_1_acc_I = -L2*(omega2^2)*sin(theta2) + L4*alpha4*cos(Theta4(i)) - L4*(Omega4(i)^2)*sin(Theta4(i)) + L5*alpha5*cos(Theta5(i)) - L5*(Omega5(i)^2)*sin(Theta5(i)) + L6*alpha6*cos(Theta6(i)) - L6*(Omega6(i)^2)*sin(Theta6(i)) == 0;
    
    % Loop 2 acceleration:
        % Real:      -r7*omega7^2*cos(theta7) - r3*alpha3*sin(theta3) - r3*omega3^2*cos(theta3) - r6*alpha6*sin(theta6) - r6*omega6^2*cos(theta6) - r8*alpha8*sin(theta8) - r8*omega8^2*cos(theta8) == 0
        % Imaginary: -r7*omega7^2*sin(theta7) + r3*alpha3*cos(theta3) - r3*omega3^2*sin(theta3) + r6*alpha6*cos(theta6) - r6*omega6^2*sin(theta6) + r8*alpha8*cos(theta8) - r8*omega8^2*sin(theta8) == 0

    loop_2_acc_R = -L7*(omega2^2)*cos(theta2 + alpha) - L3*alpha3*sin(Theta3(i)) - L3*(Omega3(i)^2)*cos(Theta3(i)) - L6*alpha6*sin(Theta6(i)) - L6*(Omega6(i)^2)*cos(Theta6(i)) - L8*alpha5*sin(Theta5(i) + beta) - L8*(Omega5(i)^2)*cos(Theta5(i) + beta) == 0;
    loop_2_acc_I = -L7*(omega2^2)*sin(theta2 + alpha) + L3*alpha3*cos(Theta3(i)) - L3*(Omega3(i)^2)*sin(Theta3(i)) + L6*alpha6*cos(Theta6(i)) - L6*(Omega6(i)^2)*sin(Theta6(i)) + L8*alpha5*cos(Theta5(i) + beta) - L8*(Omega5(i)^2)*sin(Theta5(i) + beta) == 0;
    
    Ans3 = vpasolve([loop_1_acc_R,loop_1_acc_I,loop_2_acc_R,loop_2_acc_I],[alpha3,alpha4,alpha5,alpha6],[0,0,0,0]);

    Alpha3 = [Alpha3;double(vpa(Ans3.alpha3))];
    Alpha4 = [Alpha4;double(vpa(Ans3.alpha4))];
    Alpha5 = [Alpha5;double(vpa(Ans3.alpha5))];
    Alpha6 = [Alpha6;double(vpa(Ans3.alpha6))];

end


%% Kinetics

syms f21x f21y f23x f23y f34x f34y f41x f41y f45x f45y f56x f56y f61x f61y torque

tplot = 0 : steps : time;
theta2 = theta2_0 + omega2*tplot;

Torque2=[];
F35x=[];
F35y=[];
F45x=[];
F45y=[];
F56x=[];
F56y=[];


%% Animation

% Coordinations of A, B, C, D, E, F, & G:
A = [0,0];
G = [280,-20];


%% Plots

figure(2)
plot(tplot,Omega3)
title('Velocity of Link 3')
xlabel('time (s)')
ylabel('velocity (m/s)')
grid on

figure(3)
plot(tplot,Alpha3)
title('Acceleration of Link 3')
xlabel('time (s)')
ylabel('acceleration (m/s^2)')
grid on

figure(4)
plot(tplot,Omega4)
title('Velocity of Link 4')
xlabel('time (s)')
ylabel('velocity (m/s)')
grid on

figure(5)
plot(tplot,Alpha4)
title('Acceleration of Link 4')
xlabel('time (s)')
ylabel('acceleration (m/s^2)')
grid on

figure(6)
plot(tplot,Omega5)
title('Velocity of Link 5')
xlabel('time (s)')
ylabel('velocity (m/s)')
grid on

figure(7)
plot(tplot,Alpha5)
title('Acceleration of Link 5')
xlabel('time (s)')
ylabel('acceleration (m/s^2)')
grid on

