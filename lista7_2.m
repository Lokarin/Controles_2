pkg load control
clc
clear

A = [   0   1;
        -3  -2  ];

B = [ 0;
      1 ];

C = [ 1 0 ];

D = 0;

K_chapeu = [  78  18  -90 ];

K=[K_chapeu(1) K_chapeu(2)];
Ki=-K_chapeu(3);
AA=[A-B*K B*Ki;-C 0];
BB=[zeros(length(AA)-1,1);1];
CC=[1 0 0];
DD=0;
sys=ss(AA,BB,CC,DD)
##step(sys)

##eig(AA)
##  -15
##   -3
##   -2

u1 = -30;
u2 = -40;

% Matriz de Ganhos do Observador
Ke=acker(A',C',[u1 u2])'

AA = [  A     B*Ki      -B*K;
        -C    0         0       0;
        Ke*C  B*Ki      A-B*K-Ke*C    ];

BB = [  0; 0; 1; 0; 0   ];

CC = eye(5);

DD = 0;

sis_com = ss(AA,BB,CC,DD)

tf=5;
T=0.01;
t=0:T:tf;
r=ones(size(t));
[y,t]=lsim(sis_com,r,t);
x1=y(:,1);
x2=y(:,2);
xi=y(:,3);
x1e=y(:,4);
x2e=y(:,5);

figure(1)
subplot(2,3,1)
plot(t,x1)
subplot(2,3,4)
plot(t,x1e)
subplot(2,3,3)
plot(t,x2)
subplot(2,3,6)
plot(t,x2e)
subplot(2,3,2)
plot(t,xi)

