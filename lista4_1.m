
pkg load control
clc
clear

A = [   0   1;
        0  -2 ];

B = [   0;
        1 ];

C = [1 0];

D = 0;

%% PROJETO DO CONTROLADOR

zeta = 0.6;
wn = 4;

s1 = -(zeta*wn) + (wn*sqrt(1-zeta^2))*i;
s2 = -(zeta*wn) - (wn*sqrt(1-zeta^2))*i;
s3 = -10;

% Sistema aumentado com integrador do erro
A_chapeu = [A zeros(2,1);
           -C 0];

B_chapeu = [B; 0];

% Verificacao de controlabilidade
M = ctrb(A_chapeu,B_chapeu);
posto = rank(M);

disp('Posto da matriz de controlabilidade:')
disp(posto)

% Calculo dos ganhos
K_chapeu = acker(A_chapeu,B_chapeu,[s1 s2 s3]);

disp('Ganhos do controlador aumentado:')
disp(K_chapeu)

% Verificacao dos polos
disp('Polos do sistema em malha fechada:')
disp(eig(A_chapeu-B_chapeu*K_chapeu))

K = K_chapeu(1:2);
Ki = -K_chapeu(3);

disp('K = ')
disp(K)

disp('Ki = ')
disp(Ki)

%% SIMULACAO RECURSIVA

tf = 5;
T = 0.01;
t = 0:T:tf;

r = ones(size(t));

% Estados da planta
x1 = zeros(size(t));
x2 = zeros(size(t));

% Estado do integrador
z = zeros(size(t));

% Saida e acao de controle
y = zeros(size(t));
u = zeros(size(t));

for k = 2:length(t)

    % Acao de controle usando estados anteriores
    u(k-1) = -K(1)*x1(k-1) ...
             -K(2)*x2(k-1) ...
             +Ki*z(k-1);

    % Equacoes recursivas dos estados
    x1(k) = x1(k-1) + T*x2(k-1);

    x2(k) = x2(k-1) + T*(-2*x2(k-1) + u(k-1));

    % Integrador do erro
    z(k) = z(k-1) + T*(r(k-1)-x1(k-1));

    % Saida
    y(k) = x1(k);
end

% Acao de controle no ultimo instante
u(end) = -K(1)*x1(end) ...
         -K(2)*x2(end) ...
         +Ki*z(end);

%% GRAFICOS

figure(1)

subplot(4,1,1)
plot(t,x1,t,x2)
title('Estados da planta')
legend('x1','x2')
grid on

subplot(4,1,2)
plot(t,z)
title('Estado do integrador')
grid on

subplot(4,1,3)
plot(t,y)
title('Saida')
grid on

subplot(4,1,4)
plot(t,u)
title('Acao de controle')
xlabel('Tempo (s)')
grid on

