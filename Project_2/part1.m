clc,clear,close all

%% Data

% Radius (inch)
R_0=70;
R_r=20;

%% Calculation

i=1;

% For dwell from 0 to 0.24 (rad)
for j=0.00:0.02:0.24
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
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For full-rise cycloidal from 0.26 to 1.26 (rad)
for j=0.26:0.02:1.26
    theta(i)=j;
    x=(theta(i)-0.24)/1;
    x1(i)=2.15*((x)-((1/(2*pi))*sin(2*pi*x)));
    v1(i)=(2.15/1)*(1-(cos(2*pi*x)));
    a1(i)=((pi*2.15*2)/(1^2))*sin(2*pi*x);
    j1(i)=((4*pi*pi*2.15)/(1^3))*cos(2*pi*x);

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For dwell from 1.28 to 1.98 (rad)
for j=1.28:0.02:1.98
    theta(i)=j;
    x1(i)=2.15;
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
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For full-return cycloidal from 2.00 to 3.00 (rad)
for j=2.00:0.02:3.00
    theta(i)=j;
    x=(theta(i)-1.98)/1;
    x1(i)=2.15*(1-(x)+((1/(2*pi))*sin(2*pi*x)));
    v1(i)=-(2.15/1)*(1-(cos(2*pi*x)));
    a1(i)=-((2*pi*2.15)/(1^2))*sin(2*pi*x);
    j1(i)=-((4*pi*pi*2.15)/(1^3))*cos(2*pi*x);

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For dwell from 3.02 to 3.26 (rad)
for j=3.02:0.02:3.26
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
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For full-rise Polynomial from 3.28 to 4.74 (rad)
for j=3.28:0.02:4.74
    theta(i)=j;
    x=(theta(i)-4.01)/0.4301;
    x1(i)= -0.04416*x^8 - 0.1957*x^7 - 0.1612*x^6 + 0.3326*x^5 + 0.7233*x^4 + 1.703*x^3 + 4.603*x^2 + 5.907*x + 2.733;
    v1(i)= -0.35328*x^7 - 1.3699*x^6 - 0.9672*x^5 + 1.663*x^4 + 2.8932*x^3 + 5.109*x^2 + 9.206*x + 5.907;
    a1(i)= -2.47296*x^6 - 8.2194*x^5 - 4.836*x^4 + 6.652*x^3 + 8.6796*x^2 + 10.218*x + 9.206;
    j1(i)= -14.83776*x^5 - 41.097*x^4 - 19.344*x^3 + 19.956*x^2 + 17.3592*x + 10.218;

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For full-return Polynomial from 4.76 to 6.22 (rad)
for j=4.76:0.02:6.22
    theta(i)=j;
    x=(theta(i)-5.5)/0.4359;
    x1(i)= -0.01657*x^8 + 0.1907*x^7 - 0.3836*x^6 - 0.1592*x^5 + 1.021*x^4 - 1.797*x^3 + 4.554*x^2 - 6.995*x + 3.897;
    v1(i)= -0.13256*x^7 + 1.3349*x^6 - 2.3016*x^5 - 0.796*x^4 + 4.084*x^3 - 5.391*x^2 + 9.108*x - 6.995;
    a1(i)= -0.92792*x^6 + 8.0094*x^5 - 11.508*x^4 - 3.184*x^3 + 12.252*x^2 - 10.782*x + 9.108;
    j1(i)= -5.56752*x^5 + 40.047*x^4 - 46.032*x^3 - 9.552*x^2 + 24.504*x - 10.782;

    uu1(i)=(R_0+x1(i))*sin(theta(i));
    vv1(i)=(R_0+x1(i))*cos(theta(i));
    uu1_prime(i)=v1(i)*sin(theta(i))+(R_0+x1(i))*cos(theta(i));
    vv1_prime(i)=v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    uu1_2prime(i)=a1(i)*sin(theta(i))+2*v1(i)*cos(theta(i))-(R_0+x1(i))*sin(theta(i));
    vv1_2prime(i)=a1(i)*cos(theta(i))-2*v1(i)*sin(theta(i))-(R_0+x1(i))*cos(theta(i));
    ww1_prime(i)=sqrt(uu1_prime(i)^2+vv1_prime(i)^2);

    u_cam(i)=uu1(i)+R_r*(vv1_prime(i)/ww1_prime(i));
    v_cam(i)=vv1(i)-R_r*(uu1_prime(i)/ww1_prime(i));
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

% For dwell from 6.24 to 6.28 (rad)
for j=6.24:0.02:6.28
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
    u_prime(i)=R_0*sin(theta(i));
    v_prime(i)=R_0*cos(theta(i));
    u_base(i)=(R_0-R_r)*sin(theta(i));
    v_base(i)=-(R_0-R_r)*cos(theta(i));
    
    rho_pitch(i)=(ww1_prime(i)^3)/(uu1_prime(i)*vv1_2prime(i)-vv1_prime(i)*uu1_2prime(i));
    rho_cam(i)=rho_pitch(i)+R_r;
    phi(i)=acosd((uu1_prime(i)/ww1_prime(i))*cos(theta(i))-(vv1_prime(i)/ww1_prime(i))*sin(theta(i)));

    i=i+1;
end

t=readtable("Cam Design Data.xlsx");
xdd=t(:,2);
xd=transpose(table2array(xdd));
xd2=xd(1,1:315)-2.314929498825880;

% rising curvefitter
t_cur1=theta(1,165:238);
x_cur1=xd2(1,165:238);

% returning curvefitter
t_cur2=theta(1,239:312);
x_cur2=xd2(1,239:312);

save('x1.mat','x1');
save('v1.mat','v1');
save('a1.mat','a1');

%% Plots

figure(1)
plot(theta,x1)
hold on
plot(theta,xd2)
title('Displacement of the roller')
legend("result","data from exel")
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
hold on
plot(u_prime,v_prime,'--')
hold on
plot(u_base,v_base,'--')
legend('cam profile','pitch profile','prime circle','base circle')
xlabel('x (inch)')
ylabel('y (inch)')
grid on

figure(7)
plot(theta,phi)
title('Pressure Angle')
xlabel('angle (rad)')
ylabel('pressure angle (degree)')
grid on
