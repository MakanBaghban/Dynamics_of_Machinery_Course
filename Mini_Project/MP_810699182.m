clc,clear,close

%% Data

% Rise an Fall (inch)
L2=3.59015;
L3=1.40985;
L5=2.21849;
L6=2.78151;

% Radius (inch)
R_0=20;
R_r=2;

%% Calculation

i=1;

% For dwell from 0 to 1 (rad)
for j=0.00:0.01:1.00
    theta(i)=j;
    x1(i)=0;
    v1(i)=0;
    a1(i)=0;
    j1(i)=0;

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For half-rise of L2 from 1 to 2.4 (rad)
for j=1.01:0.01:2.40
    theta(i)=j;
    x=(theta(i)-1)/1.4;

    x1(i)=(L2)*(1-cos(pi*x/2));
    v1(i)=(pi/1.4)*(L2/2)*(sin(pi*x/2));
    a1(i)=((pi/1.4)^2)*(L2/4)*(cos(pi*x/2));
    j1(i)=-((pi/1.4)^3)*(L2/8)*(sin(pi*x/2));

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For half-rise of L3 from 2.4 to 3.1 (rad)
for j=2.41:0.01:3.10
    theta(i)=j;
    x=(theta(i)-2.4)/0.7;

    x1(i)=L2 + L3*((x)+((1/pi)*sin(pi*x)));
    v1(i)=(L3/0.7)*(1+(cos(pi*x)));
    a1(i)=-((pi*L3)/(0.7^2))*sin(pi*x);
    j1(i)=-((pi*pi*L3)/(0.7^3))*cos(pi*x);

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% for dwell between 3.1 to 4.1 (rad)
for j=3.11:0.01:4.10
    theta(i)=j;
    x1(i)=L2+L3;
    v1(i)=0;
    a1(i)=0;
    j1(i)=0;

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For half-return of L5 from 4.1 to 5.2 (rad)
for j=4.11:0.01:5.20
    theta(i)=j;
    x=(theta(i)-4.1)/1.1;

    x1(i)=L6 + L5*(1-(x)+((1/pi)*sin(pi*x)));
    v1(i)=-(L5/1.1)*(1-(cos(pi*x)));
    a1(i)=-((pi*L5)/(1.1^2))*sin(pi*x);
    j1(i)=-((pi*pi*L5)/(1.1^3))*cos(pi*x);

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For half-return of L6 from 5.2 to 6.28 (rad)
for j=5.21:0.01:6.28
    theta(i)=j;
    x=(theta(i)-5.2)/1.08;

    x1(i)=L6*(1-sin(pi*x/2));
    v1(i)=-(pi/1.08)*(L6/2)*(cos(pi*x/2));
    a1(i)=((pi/1.08)^2)*(L6/4)*sin(pi*x/2);
    j1(i)=((pi/1.08)^3)*(L6/8)*cos(pi*x/2);

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

%% Plots

figure(1)
plot(theta,x1)
title('Displacement of the roller')
xlabel('angle (rad)')
ylabel('displacement (inch)')
grid on

figure(2)
plot(theta,v1)
title('Velocity of the roller')
xlabel('angle (rad)')
ylabel('displacement (inch/s)')
grid on

figure(3)
plot(theta,a1)
title('Acceleration of the roller')
xlabel('angle (rad)')
ylabel('acceleration (inch/s^2)')
grid on

figure(4)
plot(theta,j1)
title('Jerk of the roller')
xlabel('angle (rad)')
ylabel('jerk (inch/s^3)')
grid on

figure(5)
plot(theta,rho_pitch)
title('Cam Curve & Pitch Curve')
hold on
plot(theta,rho_cam)
legend('pitch curve','cam curve')
xlabel('angle (rad)')
ylabel('rho (inch)')
grid on

figure(6)
plot(u_cam,v_cam)
title('Cam Profile & Pitch Profile')
hold on
plot(uu1,vv1)
legend('cam profile','pitch profile')
xlabel('x (inch)')
ylabel('y (inch)')
grid on

figure(7)
plot(theta,phi)
title('Pressure Angle')
xlabel('angle (rad)')
ylabel('pressure angle (degree)')
grid on

