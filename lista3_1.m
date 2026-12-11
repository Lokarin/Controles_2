pkg load control
clc
clear

A = [   0   1;
        0   -2    ];

B = [   0;
        1   ];

C = [   1   0 ];

D = 0;

% Controlavel?
M = ctrb(A,B)

rank(M)

% Polos desejados
p1 = -2.4 + 3.2i;
p2 = -2.4 - 3.2i;

eq_des = poly([p1 p2])

% Matriz ganho K
phi_A = A^2 + 4.8*A + 16*eye(2)
K = [0 1]*inv(M)*phi_A

% Polos malha fechada
Amf = A-B*K

eig(Amf)

% Pre compensador N
N = -1/(C*inv(Amf)*B)

% Resposta ao degrau
Bmf = B*N;

sistema_mf = ss(Amf,Bmf,C,D);

step(sistema_mf)
grid on

% Eq recursivas
% Parametros da simulacao
T = 0.01;
tempo_final = 10;

t = 0:T:tempo_final;

% Entrada degrau unitario
r = ones(1,length(t));

% Inicializacao dos vetores
x1 = zeros(1,length(t));
x2 = zeros(1,length(t));

x1_ponto = zeros(1,length(t));
x2_ponto = zeros(1,length(t));

y = zeros(1,length(t));
u = zeros(1,length(t));

% Condicoes iniciais
x1(1) = 0;
x2(1) = 0;

% Saida inicial
y(1) = C(1)*x1(1) + C(2)*x2(1);

% Acao de controle inicial
u(1) = N*r(1) - K(1)*x1(1) - K(2)*x2(1);

% Derivadas iniciais
x1_ponto(1) = x2(1);
x2_ponto(1) = -2*x2(1) + u(1);

for i = 2:length(t)

    % Equacoes dos integradores
    x1(i) = T*x1_ponto(i-1) + x1(i-1);
    x2(i) = T*x2_ponto(i-1) + x2(i-1);

    % Lei de controle
    u(i) = N*r(i) - K(1)*x1(i) - K(2)*x2(i);

    % Equacoes diferenciais do sistema original
    x1_ponto(i) = A(1,1)*x1(i) + A(1,2)*x2(i) + B(1)*u(i);
    x2_ponto(i) = A(2,1)*x1(i) + A(2,2)*x2(i) + B(2)*u(i);

    % Equacao de saida
    y(i) = C(1)*x1(i) + C(2)*x2(i);

end

figure(2)

subplot(2,2,1)
plot(t,x1)
title('Estado x1')
xlabel('Tempo (s)')
ylabel('x1')
grid on

subplot(2,2,2)
plot(t,x2)
title('Estado x2')
xlabel('Tempo (s)')
ylabel('x2')
grid on

subplot(2,2,3)
plot(t,y)
title('Saida y')
xlabel('Tempo (s)')
ylabel('y')
grid on

subplot(2,2,4)
plot(t,u)
title('Controle u')
xlabel('Tempo (s)')
ylabel('u')
grid on
