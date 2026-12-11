pkg load control
clc
clear

C1 = 1000e-6;
C2 = 1000e-6;
L  = 20e-3;
R1 = 5;
R2 = 5;

A = [   -1/(R1*C1)  0           1/C1;
        0           -1/(R2*C2)  -(1/C2);
        -(1/L)      1/L         0       ];

B = [   0;
        1/(R1*C1);
        0           ];

C = [ 1 0 0 ];

D = 0;

tf = 100e-3;

##  -200 +   0i
##  -100 + 300i
##  -100 - 300i

u1 = -200;
u2 = -500 + 1500*i;
u3 = -500 - 1500*i;

Ke=acker(A',C',[u1 u2 u3])'

AA=[A zeros(length(A));Ke*C A-Ke*C];
BB=[B;B];
CC=eye(2*length(A));
DD=zeros(2*length(A),1);
sys=ss(AA,BB,CC,DD);
step(sys)
