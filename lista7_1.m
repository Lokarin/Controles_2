pkg load control
clc
clear

A = [   0   1;
        0   -2    ];

B = [   0;
        1   ];

C = [   1   0   ];

D = 0;

##M=ctrb(A,B)
##rank(M)

K = [   25    5   ];

Ke  = [ 198;
        9604  ];




% Parametros da simulacao
T = 0.01;
tempo_final = 10;

t = 0:T:tempo_final;

% Entrada degrau unitario
r = ones(1,length(t));

% Inicializacao dos estados reais
x1 = zeros(1,length(t));
x2 = zeros(1,length(t));

% Inicializacao dos estados estimados1
x1e = zeros(1,length(t));
x2e = zeros(1,length(t));

% Inicializacao das derivadas reais
x1_ponto = zeros(1,length(t));
x2_ponto = zeros(1,length(t));

% Inicializacao das derivadas estimadas
x1e_ponto = zeros(1,length(t));
x2e_ponto = zeros(1,length(t));

% Inicializacao da saida e controle
y = zeros(1,length(t));
u = zeros(1,length(t));

ye = zeros(1,length(t));

% Condicoes iniciais
x1(1) = 0;
x2(1) = 0;

x1e(1) = 0;
x2e(1) = 0;

% Saidas iniciais
y(1) = C(1)*x1(1) + C(2)*x2(1);

ye(1) = C(1)*x1e(1) + C(2)*x2e(1);

% Lei de controle
u(1) = K(1)*(r(1)-x1e(1)) - K(2)*x2e(1);

for i = 2:length(t)

    % Integradores dos estados reais
    x1(i) = T*x1_ponto(i-1) + x1(i-1);
    x2(i) = T*x2_ponto(i-1) + x2(i-1);

    % Integradores dos estados estimados
    x1e(i) = T*x1e_ponto(i-1) + x1e(i-1);
    x2e(i) = T*x2e_ponto(i-1) + x2e(i-1);

    % Lei de controle
    u(i) = K(1)*(r(i)-x1e(i)) - K(2)*x2e(i);

    % Dinamica do sistema real
    x1_ponto(i) = A(1,1)*x1(i) + A(1,2)*x2(i) + B(1)*u(i);

    x2_ponto(i) = A(2,1)*x1(i) + A(2,2)*x2(i) + B(2)*u(i);

    % Saidas
    y(i) = C(1)*x1(i) + C(2)*x2(i) + D*u(i);

    ye(i) = C(1)*x1e(i) + C(2)*x2e(i) + D*u(i);

     % Dinamica do observador
    x1e_ponto(i) = A(1,1)*x1e(i) + A(1,2)*x2e(i) + B(1)*u(i) + Ke(1)*(y(i)-ye(i));

    x2e_ponto(i) = A(2,1)*x1e(i) + A(2,2)*x2e(i) + B(2)*u(i) + Ke(2)*(y(i)-ye(i));
end

% Graficos
figure(2)

subplot(3,2,1)
plot(t,x1)
title('Estado real x1')
xlabel('Tempo (s)')
ylabel('x1')
grid on

subplot(3,2,2)
plot(t,x2)
title('Estado real x2')
xlabel('Tempo (s)')
ylabel('x2')
grid on

subplot(3,2,3)
plot(t,x1e)
title('Estado estimado x1')
xlabel('Tempo (s)')
ylabel('x1 estimado')
grid on

subplot(3,2,4)
plot(t,x2e)
title('Estado estimado x2')
xlabel('Tempo (s)')
ylabel('x2 estimado')
grid on

subplot(3,2,5)
plot(t,y)
title('Saida do sistema')
xlabel('Tempo (s)')
ylabel('y')
grid on

subplot(3,2,6)
plot(t,u)
title('Acao de controle')
xlabel('Tempo (s)')
ylabel('u')
grid on
