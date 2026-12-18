clc,clear,close all

%% Data in SI units:

lambda = 1; %(Kg/m)
sigma = 1; %(Kg/m^2)
P = 200; %(N)

% Length (inch)
L0 = sqrt((280)^2+(20)^2);
L2 = 35;
L3 = sqrt((210)^2+(100-25)^2);
L4 = sqrt((220-35)^2+(40)^2);
L5 = sqrt((280-220)^2+(60+40)^2);
L6 = 60+20;
L7 = 25;
L8 = sqrt((280-210)^2+(60-100)^2);
BC = sqrt((35)^2+(25)^2);
DE = sqrt((220-210)^2+(100+40)^2);

% Angle (rad)
alpha = acos((L2^2+L7^2-BC^2)/(2*L2*L7));
beta = 2*pi - acos((L5^2+L8^2-DE^2)/(2*L5*L8));
theta0 = pi - atan(20/280);


load('x1.mat','x1');
load('v1.mat','v1');
load('a1.mat','a1');

Theta1=transpose(x1/50);
Theta6=-pi/2+Theta1;

Omega1=transpose(v1);
Alpha1=transpose(a1);
Omega6=Omega1; 
Alpha6=Alpha1;

%% Kinematics

syms theta2 omega2 alpha2 theta3 omega3 alpha3 theta4 omega4 alpha4 theta5 omega5 alpha5

t = 0 : 0.02 : 6.28;

% Loop 1 & 2:

Theta2 = [];
Omega2 = [];
Alpha2 = [];
Theta3 = [];
Omega3 = [];
Alpha3 = [];
Theta4 = [];
Omega4 = [];
Alpha4 = [];
Theta5 = [];
Omega5 = [];
Alpha5 = [];

% Loop 1:   r0 + r2 + r4 + r5 + r6 = 0
% Loop 2:   r0 + r3 + r6 + r7 + r8 = 0

for t =0 : 0.02 : 6.28
    i = floor((t/0.02 + 1));

    % Loop 1 position:
        % Real:      r0*cos(theta0) + r2*cos(theta2) + r4*cos(theta4) + r5*cos(theta5) + r6*cos(theta6) = 0
        % Imaginary: r0*sin(theta0) + r2*sin(theta2) + r4*sin(theta4) + r5*sin(theta5) + r6*sin(theta6) = 0

    loop_1_pos_R = L0*cos(theta0) + L2*cos(theta2) + L4*cos(theta4) + L5*cos(theta5) + L6*cos(Theta6(i)) == 0;
    loop_1_pos_I = L0*sin(theta0) + L2*sin(theta2) + L4*sin(theta4) + L5*sin(theta5) + L6*sin(Theta6(i)) == 0;

    % Loop 2 position:
        % Real:      r0*cos(theta0) + r3*cos(theta3) + r6*cos(theta6) + r7*cos(theta7) + r8*cos(theta8) = 0
        % Imaginary: r0*sin(theta0) + r3*sin(theta3) + r6*sin(theta6) + r7*sin(theta7) + r8*sin(theta8) = 0

    loop_2_pos_R = L0*cos(theta0) + L3*cos(theta3) + L6*cos(Theta6(i)) + L7*cos(theta2+alpha) + L8*cos(theta5+beta) == 0;  
    loop_2_pos_I = L0*sin(theta0) + L3*sin(theta3) + L6*sin(Theta6(i)) + L7*sin(theta2+alpha) + L8*sin(theta5+beta) == 0;

    Ans1 = vpasolve([loop_1_pos_R,loop_1_pos_I,loop_2_pos_R,loop_2_pos_I],[theta2,theta3,theta4,theta5],[0,atan(75/210),atan(-40/185),atan(100/60)]);
    Theta2 = [Theta2;double(vpa(Ans1.theta2))];
    Theta3 = [Theta3;double(vpa(Ans1.theta3))];
    Theta4 = [Theta4;double(vpa(Ans1.theta4))];
    Theta5 = [Theta5;double(vpa(Ans1.theta5))];

end

for t = 0 : 0.02 : 6.28
    i=floor((t/0.02+1));

    % Loop 1 velocity:
        % Real:     -r2*omega2*sin(theta2) - r4*omega4*sin(theta4) - r5*omega5*sin(theta5) - r6*omega6*sin(theta6) == 0
        % Imaginary: r2*omega2*cos(theta2) + r4*omega4*cos(theta4) + r5*omega5*cos(theta5) + r6*omega6*cos(theta6) == 0

    loop_1_vel_R = -L2*omega2*sin(Theta2(i)) - L4*omega4*sin(Theta4(i)) - L5*omega5*sin(Theta5(i)) - L6*Omega6(i)*sin(Theta6(i)) == 0;
    loop_1_vel_I =  L2*omega2*cos(Theta2(i)) + L4*omega4*cos(Theta4(i)) + L5*omega5*cos(Theta5(i)) + L6*Omega6(i)*cos(Theta6(i)) == 0;

    % Loop 2 velocity:
        % Real:     -r3*omega3*sin(theta3) - r6*omega6*sin(theta6) - r7*omega7*sin(theta7) - r8*omega8*sin(theta8) == 0
        % Imaginary: r3*omega3*cos(theta3) + r6*omega6*cos(theta6) + r7*omega7*cos(theta7) + r8*omega8*cos(theta8) == 0
    
    loop_2_vel_R = -L3*omega3*sin(Theta3(i)) - L6*Omega6(i)*sin(Theta6(i)) - L7*omega2*sin(Theta2(i) + alpha) - L8*omega5*sin(Theta5(i) + beta) == 0;
    loop_2_vel_I =  L3*omega3*cos(Theta3(i)) + L6*Omega6(i)*cos(Theta6(i)) + L7*omega2*cos(Theta2(i) + alpha) + L8*omega5*cos(Theta5(i) + beta) == 0;

    Ans2 = vpasolve([loop_1_vel_R,loop_1_vel_I,loop_2_vel_R,loop_2_vel_I],[omega2,omega3,omega4,omega5],[0,0,0,0]);
    Omega2 = [Omega2;double(vpa(Ans2.omega2))];
    Omega3 = [Omega3;double(vpa(Ans2.omega3))];
    Omega4 = [Omega4;double(vpa(Ans2.omega4))];
    Omega5 = [Omega5;double(vpa(Ans2.omega5))];

end

for t = 0 : 0.02 : 6.28
    i=floor((t/0.02+1));

    % Loop 1 acceleration:
        % Real:      -r2*alpha2*sin(theta2) - r2*omega2^2*cos(theta2) - r4*alpha4*sin(theta4) - r4*omega4^2*cos(theta4) - r5*alpha5*sin(theta5) - r5*omega5^2*cos(theta5) - r6*alpha6*sin(theta6) - r6*omega6^2*cos(theta6) == 0
        % Imaginary:  r2*alpha2*cos(theta2) - r2*omega2^2*sin(theta2) + r4*alpha4*cos(theta4) - r4*omega4^2*sin(theta4) + r5*alpha5*cos(theta5) - r5*omega5^2*sin(theta5) + r6*alpha6*cos(theta6) - r6*omega6^2*sin(theta6) == 0

    loop_1_acc_R = -L2*alpha2*sin(Theta2(i)) - L2*(Omega2(i)^2)*cos(Theta2(i)) - L4*alpha4*sin(Theta4(i)) - L4*(Omega4(i)^2)*cos(Theta4(i)) - L5*alpha5*sin(Theta5(i)) - L5*(Omega5(i)^2)*cos(Theta5(i)) - L6*Alpha6(i)*sin(Theta6(i)) - L6*(Omega6(i)^2)*cos(Theta6(i)) == 0;
    loop_1_acc_I =  L2*alpha2*cos(Theta2(i)) - L2*(Omega2(i)^2)*sin(Theta2(i)) + L4*alpha4*cos(Theta4(i)) - L4*(Omega4(i)^2)*sin(Theta4(i)) + L5*alpha5*cos(Theta5(i)) - L5*(Omega5(i)^2)*sin(Theta5(i)) + L6*Alpha6(i)*cos(Theta6(i)) - L6*(Omega6(i)^2)*sin(Theta6(i)) == 0;
    
    % Loop 2 acceleration:
        % Real:      -r7*alpha7*sin(theta7) - r7*omega7^2*cos(theta7) - r3*alpha3*sin(theta3) - r3*omega3^2*cos(theta3) - r6*alpha6*sin(theta6) - r6*omega6^2*cos(theta6) - r8*alpha8*sin(theta8) - r8*omega8^2*cos(theta8) == 0
        % Imaginary:  r7*alpha7*cos(theta7) - r7*omega7^2*sin(theta7) + r3*alpha3*cos(theta3) - r3*omega3^2*sin(theta3) + r6*alpha6*cos(theta6) - r6*omega6^2*sin(theta6) + r8*alpha8*cos(theta8) - r8*omega8^2*sin(theta8) == 0

    loop_2_acc_R = -L7*alpha2*sin(Theta2(i) + alpha) - L7*(Omega2(i)^2)*cos(Theta2(i) + alpha) - L3*alpha3*sin(Theta3(i)) - L3*(Omega3(i)^2)*cos(Theta3(i)) - L6*Alpha6(i)*sin(Theta6(i)) - L6*(Omega6(i)^2)*cos(Theta6(i)) - L8*alpha5*sin(Theta5(i) + beta) - L8*(Omega5(i)^2)*cos(Theta5(i) + beta) == 0;
    loop_2_acc_I =  L7*alpha2*cos(Theta2(i) + alpha) - L7*(Omega2(i)^2)*sin(Theta2(i) + alpha) + L3*alpha3*cos(Theta3(i)) - L3*(Omega3(i)^2)*sin(Theta3(i)) + L6*Alpha6(i)*cos(Theta6(i)) - L6*(Omega6(i)^2)*sin(Theta6(i)) + L8*alpha5*cos(Theta5(i) + beta) - L8*(Omega5(i)^2)*sin(Theta5(i) + beta) == 0;
    
    Ans3 = vpasolve([loop_1_acc_R,loop_1_acc_I,loop_2_acc_R,loop_2_acc_I],[alpha2,alpha3,alpha4,alpha5],[0,0,0,0]);
    Alpha2 = [Alpha2;double(vpa(Ans3.alpha2))];
    Alpha3 = [Alpha3;double(vpa(Ans3.alpha3))];
    Alpha4 = [Alpha4;double(vpa(Ans3.alpha4))];
    Alpha5 = [Alpha5;double(vpa(Ans3.alpha5))];

end

%% Plots

tplot = transpose(0:0.02:6.28);

figure(1)
plot(tplot,50*Theta2)
hold on
% plot(tplot,x1)
title('Displacement of Link 2')
% legend("2","badamak")
xlabel('time (s)')
ylabel('displacement (inch)')
grid on

figure(2)
plot(tplot,Omega2)
hold on
% plot(tplot,v1)
title('Velocity of Link 2')
% legend("2","badamak")
xlabel('time (s)')
ylabel('velocity (inch/s)')
grid on

% figure(3)
% plot(tplot,Alpha2)
% hold on
% plot(tplot,a1)
% title('Acceleration of Link 2')
% legend("2","badamak")
% xlabel('time (s)')
% ylabel('acceleration (inch/s^2)')
% grid on
