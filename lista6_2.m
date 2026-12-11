pkg load control
pkg load symbolic
clc
clear


A = [ 0   1;
      -3  -2  ];

B = [ 0
      1  ];

C = [ 1 0 ];

D = 0;

M=ctrb(A,B)
rank(M)

eig(A)

u1=-2
u2=-3
u3=-10

K=acker(A,B,[u1 u2])
eig(A-B*K)

A_chapeu = [A zeros(2,1);-C 0];
B_chapeu = [B;0];
rank([A B;-C 0])

K_chapeu=acker(A_chapeu,B_chapeu,[u1 u2 u3])

M_chapeu=ctrb(A_chapeu,B_chapeu)
rank(M_chapeu)

K=[K_chapeu(1) K_chapeu(2)];
Ki=-K_chapeu(3);
AA=[A-B*K B*Ki;-C 0];
BB=[0;0;1];
CC=[1 0 0];
DD=0;
sistema=ss(AA,BB,CC,DD)
##step(sistema)

syms s t

T = CC*inv(s*eye(3)-AA)*BB + DD;

T = simplify(T)

Ys = T*(1/s);

Ys = simplify(Ys)

yt = ilaplace(Ys,s,t);

yt = simplify(yt)
