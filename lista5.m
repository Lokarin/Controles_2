pkg load symbolic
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

C = [ 0 1 0 ];

D = 0;

tf = 100e-3;
T = 0.1e-3;

t = 0:T:tf;

u = ones(size(t));

x1 = zeros(size(t));
x2 = zeros(size(t));
x3 = zeros(size(t));

for k = 2:length(t)
  x1(k) = x1(k-1) + T*((-x1(k-1)/(R1*C1))+(x3(k-1)/C1));

  x2(k) = x2(k-1) + T*((-x2(k-1)/(R2*C2))-(x3(k-1)/C2)+(u(k-1)/(R2*C2)));

  x3(k) = x3(k-1) + T*((-x1(k-1)/L)+(x2(k-1)/L));
end

##figure(1)
##subplot(3,1,1)
##plot(t,x1)
##title('x1')
##subplot(3,1,2)
##plot(t,x2)
##title('x2')
##subplot(3,1,3)
##plot(t,x3)
##title('x3')

##eig(A)
u1=-1000;
u2=-500+1500i;
u3=-500-1500i;

Ke=acker(A',C',[u1 u2 u3])'

AA=[A zeros(length(A));Ke*C A-Ke*C];
BB=[B;B];
CC=eye(2*length(A));
DD=zeros(2*length(A),1);
sys=ss(AA,BB,CC,DD);
##step(sys)

zeta=0.7
wn=500
s1=-(zeta*wn)+(wn*sqrt(1-zeta^2))*i;
s2=-(zeta*wn)-(wn*sqrt(1-zeta^2))*i;

A_chapeu = [A zeros(size(A,1),1); -C 0];
B_chapeu = [B; 0];

s3 = -1750;
s4 = -2000;

K_chapeu = acker(A_chapeu,B_chapeu,[s1 s2 s3 s4]);

K = K_chapeu(1:3);
Ki = -K_chapeu(4);

AA = [A-B*K B*Ki;
      -C      0];

BB = [0;0;0;1];
CC = [C 0];
DD = 0;

sys = ss(AA,BB,CC,DD);

[y,t] = step(sys);

[ymax,indice] = max(y);

Mp = (ymax-1)*100;
Tp = t(indice);

printf("Mp = %.2f %% | Tp = %.4f ms\n",Mp,Tp*1000);

Mp_simulado = (ymax-1)*100;
Tp_simulado = t(indice);

printf("Sobressinal simulado: %.2f %%\n", Mp_simulado);
printf("Tempo de pico simulado: %.4f ms\n", Tp_simulado*1000);


syms T U Amostra real
syms x1e x2e x3e real

% Matrizes do sistema
A = [ -200   0     1000;
        0   -200  -1000;
       -50    50      0 ];

B = [ 0;
      200;
      0 ];

C = [1 0 0];

% Polos desejados do observador
polos_obs = [-1000 -500+1500i -500-1500i];

% Ganho do observador
Ke = acker(A',C',polos_obs)';

% Estados estimados
Xe = [x1e; x2e; x3e];

% Erro de estimacao
erro = Amostra - C*Xe;

% Equacao dinamica do observador
Xe_ponto = A*Xe + B*U + Ke*erro;

% Equacoes recursivas
Xe_prox = simplify(Xe + T*Xe_ponto);

% Apresentacao dos resultados
disp('Ganho do observador Ke:')
disp(Ke)

disp('Equacao recursiva de x1 estimado:')
pretty(Xe_prox(1))

disp('Equacao recursiva de x2 estimado:')
pretty(Xe_prox(2))

disp('Equacao recursiva de x3 estimado:')
pretty(Xe_prox(3))

