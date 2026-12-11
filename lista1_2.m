pkg load control
clc
clear

A = [ 0  1;
     -8 -6];

B = [0;
     1];

C = [1 0;
     0 1];

D = [0;
     0];

% Sistema em espaço de estados
sys = ss(A,B,C,D);

% Resposta ao degrau unitário
step(sys)
grid on
title('Resposta ao degrau unitario')

% Funções de transferência
G = tf(sys)

% Matriz de observabilidade
O = obsv(A,C)

% Posto da matriz
posto = rank(O)

% Verificação
if posto == rows(A)
    disp('Sistema observavel')
else
    disp('Sistema nao observavel')
endif

pkg load symbolic

syms s t

U = 1/s;

Xs = inv(s*eye(2)-A)*B*U;

x_t = ilaplace(Xs,s,t)
