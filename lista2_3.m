
pkg load control
clc
clear

%% MATRIZES DO SISTEMA

A = [   0   1;
       -3  -2 ];

B = [ 0;
      1 ];

C = [1 0];

D = 0;

%% PARAMETROS DESEJADOS

zeta = 0.7;
wn = 4;

%% POLOS DOMINANTES

s1 = -(zeta*wn)+(wn*sqrt(1-zeta^2))*i;
s2 = -(zeta*wn)-(wn*sqrt(1-zeta^2))*i;

% Terceiro polo
s3 = -10;

%% SISTEMA AUMENTADO

A_chapeu = [A zeros(2,1);
           -C 0];

B_chapeu = [B;0];

%% CONTROLABILIDADE

M = ctrb(A_chapeu,B_chapeu);

disp('Posto da matriz de controlabilidade:')
disp(rank(M))

%% CALCULO DOS GANHOS

K_chapeu = acker(A_chapeu,B_chapeu,[s1 s2 s3]);

disp('Ganhos do controlador aumentado:')
disp(K_chapeu)

% Separacao dos ganhos
K = K_chapeu(1:2);
Ki = -K_chapeu(3);

disp('K = ')
disp(K)

disp('Ki = ')
disp(Ki)

%% VERIFICACAO DOS POLOS

Amf = A_chapeu-B_chapeu*K_chapeu;

disp('Polos em malha fechada:')
disp(eig(Amf))

%% SISTEMA CONTROLADO

AA = [A-B*K B*Ki;
      -C     0];

BB = [0;0;1];

CC = [C 0];

DD = 0;

sys = ss(AA,BB,CC,DD);

%% SIMULACAO DA RESPOSTA AO DEGRAU

t = 0:0.001:5;

[y,t] = step(sys,t);

[pico,indice] = max(y);

Mp_simulado = (pico-1)*100;
Tp_simulado = t(indice);

%% VALORES TEORICOS

Mp_esperado = 100*exp(-(pi*zeta)/sqrt(1-zeta^2));

Tp_esperado = pi/(wn*sqrt(1-zeta^2));

%% RESULTADOS

disp(' ')
disp('===== COMPARACAO DOS RESULTADOS =====')

printf('Sobressinal simulado: %.2f %%\n',Mp_simulado);
printf('Sobressinal teorico:  %.2f %%\n',Mp_esperado);

printf('Tempo de pico simulado: %.4f s\n',Tp_simulado);
printf('Tempo de pico teorico:  %.4f s\n',Tp_esperado);

%% GRAFICO

figure(1)

plot(t,y,'b','linewidth',1.5)
hold on

plot(Tp_simulado,pico,'ro')

yline(1,'--k')

title('Resposta ao degrau do sistema controlado')
xlabel('Tempo (s)')
ylabel('Saida y(t)')
legend('Resposta','Pico simulado','Referencia')
grid on

