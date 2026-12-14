%% Initialisation du modele dynamique de gouverne (Espace d'etat)
clear; clc;

% ---> 1. Parametres de vol et geometrie de la gouverne ---
rho = 1.225;        % Densite de l'air [kg/m^3] (niveau de la mer)
V   = 60.0;         % Vitesse avion [m/s]
q_inf = 0.5 * rho * V^2; % Pression dynamique [Pa]

Sg = 0.25;          % Surface de la gouverne [m^2]
cg = 0.20;          % Corde moyenne de la gouverne [m]

% Coefficients de moment de charniere (autour du point d'equilibre)
Ch_theta = -0.35;   % Derivee par rapport a theta [1/rad]
Ch_q     = -0.80;   % Derivee d'amortissement par rapport a theta_dot adimensionne [-]

% ---> 2. Parametres mecaniques et actionneur ---
J  = 0.04;          % Inertie autour de l'axe de charniere [kg*m^2]
fv = 0.02;          % Frottement visqueux mecanique [N*m*s/rad]
kr = 0.50;          % Raideur mecanique / rappel [N*m/rad]

K_act = 12.0;       % Gain couple actionneur / commande u [N*m / unite_u]
B_act = 0.15;       % Contre-reaction interne de vitesse [N*m*s/rad]
tau_a = 0.015;      % Constante de temps actionneur (pour ordre 3) [s]

% ---> 3. Raideurs et amortissements (mecanique + aero + actionneur) ---
k_aero = -q_inf * Sg * cg * Ch_theta;
f_aero = -q_inf * Sg * (cg^2 / (2 * V)) * Ch_q;

k_tot = kr + k_aero;
f_tot = fv + f_aero + B_act;

% ---> 4. Representation d'etat - Ordre 2 : x = [theta; theta_dot] ---
A2 = [0,            1;
      -k_tot/J,   -f_tot/J];
B2 = [0;
      K_act/J];
C2 = [1, 0];
D2 = 0;

sys2 = ss(A2, B2, C2, D2);


% ---> 5. Parametres de simulation et temps reel ---
Ts = 0.01;          % Periode d'echantillonnage [s] (100 Hz)


% ----> Intégration de la commande par retour d'état avec gain de
% précompensation au systeme minimal (systeme d'ordre 2)
p_des = [-18 + 10j, -18 - 10j];   % Pôles désirés
K = place(A2, B2, p_des);

% Gain de precompensation statique
k_r = -1 / (C2 * ((A2 - B2*K) \ B2));

%----> Commande par retour d'état avec effet intégrale
Aug=[A2,   zeros(2,1); 
     -C2,  0 ]; 
Baug=[B2;
       0];
p_des3=[p_des, -16];
Kaug=place(Aug,Baug,p_des3);

K_p=single(Kaug(1:2));
K_i=single(-Kaug(3));

%----> Analyse de la BF
sys_BF=ss(A2-B2*K,B2,C2,D2);
info=stepinfo(sys_BF);

%------> Integration de la saturation et de l'anti-Windup
seuil_action=5; % [Tension Alim de l'actionneur: 5 V ]
Kaw=single(8/(K_i));
consigne=0.5; % Angle d'attaque de la gouverne (rad)
