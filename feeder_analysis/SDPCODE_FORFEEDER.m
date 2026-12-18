clc
clear all;
close all;

feedermotion = 'MOTION.mat';
data = load(feedermotion);

%define physical parameters for theory

% m * ddx + c * dx + k * x = F

m = 0.4155;           % [kg] (MASS OF TRAY HW & BRACKET)
b = 0.0762;          % [m]
t = 0.003175;        % [m] change as needed
L = 0.06477;         % [m]

% Define angle of motion relative to axis of leaf spring

beta = (pi/180) * 90;   % ASSUMED

% Material Property

E = 843e+6;          % [pa] get from tensile test

% Stiffness

k = 2 * ((E * b * t^3) / (L^3) * (sin(beta)^2) + (E * b * t) / (L) * (cos(beta))^2); % [N/m]

wn_t = sqrt(k/m);              % Undamped natural frequency [rad/s]
fn_t = wn_t/(2*pi);              % Undamped natural frequency [Hz]

fprintf('\n========================================\n');
fprintf('       THEORETICAL RESULTS\n');
fprintf('========================================\n\n');

fprintf('Theoretical Natural Frequency: %.3f [Hz]\n', fn_t)
fprintf('Theoretical Natural Frequency: %.3f [Rad/s]\n', wn_t)

% Experimental Analysis

t_exp = data.ExpData(:,1); % [sec]
% t_exp = t_full(1:2900);
x_exp = data.ExpData(:,2); % [mm]
y_exp = data.ExpData(:,3); % [mm]
x_norm = (x_exp - mean(x_exp)) ./ 1000; % [m]
y_norm = (y_exp - mean(y_exp)) ./ 1000; % [m]

% Smoothing

% figure(100)
% % plot(t_full,x_norm)
% plot(t_full,log(x_norm*1000*10000))

% order = 2;
% framelen = 21;
% x_smooth_full = sgolayfilt(x_norm, order, framelen);
% x_smooth = x_smooth_full(1:2900);

% Find angle of motion relative to camera

theta_exp = atan2(y_norm(10), x_norm(10));
theta_degree = theta_exp * (180/pi);


%fft experiment

dt = t_exp(2) - t_exp(1);
N = length(t_exp);
Fs = 1/dt;
Y = fft(x_norm);
P2 = abs(Y/N);
P1 = P2(1:floor(N/2)+1);        
P1(2:end-1) = 2*P1(2:end-1);

f = Fs*(0:floor(N/2))/N;       
 

window = 20;
peakIdx = [];

for i = window+1 : length(x_norm)-window
    leftNeighbors = x_norm(i-window:i-1);
    rightNeighbors = x_norm(i+1:i+window);

    if all(x_norm(i) > leftNeighbors) && ...
            all(x_norm(i) > rightNeighbors)
        peakIdx = [peakIdx; i];
    end
end

peakVals = x_norm(peakIdx);
peakTimes = t_exp(peakIdx);

validIdx = peakVals > 0 ;
peakVals = peakVals(validIdx);  %Can't have negative peaks for log
peakTimes = peakTimes(validIdx);


logPeaks = log(peakVals); %take log


coeffs = polyfit(peakTimes, logPeaks, 1);
slope = coeffs(1);                      
intercept = coeffs(2); % Add fit to log (straight line)


t_fit = linspace(min(peakTimes), max(peakTimes), 100);
log_fit = polyval(coeffs, t_fit);


fprintf('\n========================================\n');
fprintf('       EXPERIMENTAL RESULTS\n');
fprintf('========================================\n\n');


fprintf('Estimated decay rate: %.2f\n', slope);

%post process

[~ , wd_idx] = max(P1);

fd = f(wd_idx);
wd = fd * 2 * pi;

fprintf('Damped Experimental Natural Frequency: %.3f Hz\n', fd)
fprintf('Damped Experimental Natural Frequency: %.3f rad/s\n', wd)

zeta = -slope / sqrt(wd^2 + slope^2);
wn = sqrt(wd^2 + slope^2);  % [rad/s]
c = 2 * zeta * sqrt(m * k); % [N*s/m]

fprintf('Damping ratio: %.4f\n', zeta);
fprintf('Undamped Natural Frequency: %.3f Hz\n', wn/(2*pi));
fprintf('Undamped Natural Frequency: %.3f rad/s\n', wn);


% THEORY 


% Initial conditions (use the start of free vibration)
x0 = x_norm(1);  % Initial displacement [m]
v0 = (x_norm(2)-x_norm(1))/dt;  % Initial velocity [m/s]

% State vector: X(1) = displacement, X(2) = velocity
EOM = @(t,X) [X(2);
    -(c/m)*X(2) - (k/m)*X(1)];

% Solve over the experimental time range
tspan = t_exp - t_exp(1);
[t_model, X_model] = ode45(EOM, tspan, [x0; v0]);

x_theory = X_model(:,1);


figure(1)
plot(x_exp, y_exp, 'o-')
xlabel('X position [mm]')
ylabel('Y position [mm]')
axis equal
grid on

figure(2)
hold on
plot(t_exp, x_norm, 'b-')
plot(t_model, x_theory, 'r-')
plot(peakTimes, peakVals, 'mo', 'LineWidth', 2)
xlabel('Time [s]')
ylabel('X displacement [m]')
title('Experimental Response and Detected Peaks')
legend('Measured response', 'Theoretical Response' , 'Detected peaks')
grid on

figure(3)
plot(peakTimes, logPeaks, 'bo')
hold on
plot(t_fit, log_fit, 'r-')
xlabel('Time [s]')
ylabel('ln(Peak amplitude)')
title('Logarithmic Decrement Fit')
legend('Logarithmic peaks', 'Linear fit')
grid on

figure(4)
plot(f,P1,'r-','LineWidth',2)
xlabel('Frequency [\omega]')
ylabel('Amplitude')


% TRANSFER FUNCTION

s = tf('s');

G = 1/(m*s^2 + c*s + k);

opts = bodeoptions;
opts.MagUnits = 'abs';  % Linear magnitude instead of dB

figure(5)
bodeplot(G, opts);
grid on;

%% FORCED RESPONSE - ECCENTRIC MOTOR

motor_rpm = 4000;          % [RPM]
ecc_mass = 0.022;           % [kg] eccentric mass (CHANGE)
ecc_radius = 0.00518;        % [m] distance from shaft to mass center

% Convert motor speed

omega_motor = motor_rpm * (2*pi/60);  % [rad/s]

% Calculate excitation force

F0 = ecc_mass * ecc_radius * omega_motor^2;  % [N]

% Simulation Parameters

simulation_time = 10;       % [s]
time_sim = linspace(0, simulation_time, 5000);

% Initial Conditions

x0_forced = 0;             % [m]
v0_forced = 0;             % [m/s]

% Equation of Motion

EOM_forced = @(tau,X) [X(2);
    (F0*sin(omega_motor*tau) - c*X(2) - k*X(1))/m];

% Solve Differential Equation

[t_forced, X_forced] = ode45(EOM_forced, time_sim, ...
    [x0_forced; v0_forced]);

x_forced = X_forced(:,1);

% Theoretical Steady-State Amplitude

X_amp = F0 / sqrt((k-m*omega_motor^2)^2 + ...
    (c*omega_motor)^2);

% Display Results

fprintf('\n========================================\n');
fprintf('       FORCED RESPONSE RESULTS\n');
fprintf('========================================\n\n');

fprintf('Motor Speed: %.1f RPM\n', motor_rpm);
fprintf('Excitation Frequency: %.2f Hz\n', motor_rpm/60);
fprintf('Excitation Force: %.4f N\n', F0);
fprintf('Theoretical Steady-State Amplitude: %.4f mm\n', X_amp*1000);

% Plot Displacement

figure(6)
plot(t_forced, x_forced*1000, 'b-', 'LineWidth', 1.5)
hold on
yline(X_amp*1000, 'r--');
yline(-X_amp*1000, 'r--');

xlabel('Time [s]')
ylabel('Displacement [mm]')
title('Theoretical Forced Response')
legend('Transient Response', 'Steady-State Amplitude')
grid on
 
%% Textbook calculations

theta = (pi/180) * 3;
phi = (pi/180) * 30;
g = 9.81;

A_n = X_amp * omega_motor^2 * sin(phi);

g_n = g * cos(theta);

ratio = A_n / g_n;

Compare = (.8 + tan(deg2rad(3))) / (cot(deg2rad(30)) + .8);

fprintf('A_n: %.4f ', A_n);
fprintf('g_n: %.4f ', g_n);
fprintf('Ratio: %.4f ', ratio);
fprintf('Compare: %.4f ', Compare);



