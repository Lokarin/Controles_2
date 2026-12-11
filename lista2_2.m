
pkg load symbolic
pkg load control
clc
clear

%% MATRIZES DO SISTEMA

A = [  0   1;
      -8  -6 ];

B = [ 0;
      1 ];

C = [1 0];

D = 0;

%% OBSERVABILIDADE

O = obsv(A,C);

disp('Matriz de observabilidade:')
disp(O)

disp('Posto da matriz:')
disp(rank(O))

%% PROJETO DO OBSERVADOR PLENO

% Polos desejados
u1 = -10;
u2 = -20;

% Ganho do observador
Ke = acker(A',C',[u1 u2])';

disp('Ganho do observador Ke:')
disp(Ke)

% Verificacao dos polos
A_obs = A-Ke*C;

disp('Matriz A-Ke*C:')
disp(A_obs)

disp('Polos do observador:')
disp(eig(A_obs))

%% SISTEMA EXPANDIDO

AA = [A zeros(2);
      Ke*C A-Ke*C];

BB = [B;
      B];

CC = eye(4);

DD = zeros(4,1);

sys = ss(AA,BB,CC,DD);

%% EQUACOES SIMBOLICAS PARA O MICROCONTROLADOR

syms xh1 xh2 U Amostra T real

% Estados estimados
xhat = [xh1; xh2];

% Erro de estimacao
erro = Amostra-C*xhat;

% Derivadas dos estados estimados
dxhat = simplify(A*xhat+B*U+Ke*erro);

disp('Derivadas dos estados estimados:')
pretty(dxhat)

% Equacoes recursivas usando Euler explicito
xhat_prox = simplify(xhat+T*dxhat);

disp('Equacao recursiva de x1 estimado:')
pretty(xhat_prox(1))

disp('Equacao recursiva de x2 estimado:')
pretty(xhat_prox(2))

