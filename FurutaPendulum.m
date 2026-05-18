clear; clc; close all;
rng(1);   % repeatable noise

%% ============================================================
%  Simulation settings
% ============================================================

Ts = 0.002;              % control loop sample time, 2 ms = 500 Hz
Tfinal = 2;              % simulation time, seconds
t = 0:Ts:Tfinal;
N = length(t);

%% ============================================================
%  Furuta pendulum geometry and simplified dynamics
% ============================================================

g = 9.81;                % gravity, m/s^2

l = 0.22;                % pendulum length, m
r = 0.12;                % rotary arm length, m

b_theta = 0.12;          % pendulum damping/friction, approximate

% Sign terms:
% If the simulated motor pushes the wrong way, flip motorSign.
% If your angle convention is reversed, flip couplingSign.
motorSign = 1;
couplingSign = 1;

%% ============================================================
%  BTS7960 + DC motor + arm model
% ============================================================

Vbat = 12.0;             % motor supply voltage, V

% These motor values are rough placeholders.
% Replace with measured/known 795 motor values if available.
Rm = 0.70;               % motor terminal resistance, ohms
Kt = 0.040;              % torque constant, N*m/A
Ke = 0.040;              % back-EMF constant, V/(rad/s)

J_phi = 0.003;           % rotary arm + motor reflected inertia, kg*m^2
b_phi = 0.001;           % rotary arm damping/friction

% BTS7960 / driver limits
I_limit = 30.0;          % simulated current limit, A
R_driver = 0.03;         % approximate H-bridge path resistance, ohms

% Real systems often have a small PWM deadband where the motor does not move.
pwmDeadband = 0.03;      % 3% command deadband
minDuty = 0.00;          % optional minimum duty after deadband

%% ============================================================
%  PID gains
% ============================================================

% Start with PD control. Add Ki later only if needed.
Kp = 10;
Ki = 0.15;
Kd = 0.35;

Imax = 0.5;             % anti-windup clamp for integral term

%% ============================================================
%  Potentiometer / ADC model
% ============================================================

adcBits = 12;
adcMax = 2^adcBits - 1;

adcUpright = round(adcMax/2);     % assume upright is centered near ADC midpoint

potRange = deg2rad(345);          % WDD35D4 approximate electrical travel
angleScale = potRange / adcMax;   % rad/count

noiseStd = deg2rad(0.10);         % simulated potentiometer noise

% Angle low-pass filter
alpha = 0.25;             % larger = less filtering, smaller = more filtering

% Derivative low-pass filter
beta = 0.15;              % larger = less filtering, smaller = smoother derivative

%% ============================================================
%  State variables
% ============================================================

theta = zeros(1,N);          % pendulum angle from upright, rad
thetaDot = zeros(1,N);       % pendulum angular velocity, rad/s

phi = zeros(1,N);            % rotary arm angle, rad
phiDot = zeros(1,N);         % rotary arm angular velocity, rad/s

thetaMeas = zeros(1,N);      % measured pendulum angle
thetaFilt = zeros(1,N);      % filtered angle
thetaDotRaw = zeros(1,N);    % raw derivative estimate
thetaDotFilt = zeros(1,N);   % filtered derivative estimate

uRaw = zeros(1,N);           % raw PID output
uCmd = zeros(1,N);           % saturated PID output, -1 to +1

dutyCmd = zeros(1,N);        % PWM duty, 0 to 1
RPWM = zeros(1,N);           % simulated BTS7960 forward PWM
LPWM = zeros(1,N);           % simulated BTS7960 reverse PWM

vMotor = zeros(1,N);         % motor voltage
iMotor = zeros(1,N);         % motor current
tauMotor = zeros(1,N);       % motor torque

integral = 0;

%% ============================================================
%  Initial condition
% ============================================================

theta(1) = deg2rad(10);       % start 5 degrees away from upright
thetaDot(1) = 0;

phi(1) = 0;
phiDot(1) = 0;

thetaFilt(1) = theta(1);

%% ============================================================
%  Main simulation loop
% ============================================================

for k = 2:N

    %% --------------------------------------------------------
    %  Simulated potentiometer measurement
    % ---------------------------------------------------------

    % Convert true angle to an ADC value centered around adcUpright
    adcReal = adcUpright + theta(k-1) / angleScale;

    % Add noise in ADC-count equivalent
    adcNoisy = adcReal + (noiseStd / angleScale) * randn;

    % Quantize and clamp ADC value
    adcValue = round(adcNoisy);
    adcValue = max(0, min(adcMax, adcValue));

    % Convert ADC reading back to angle
    thetaMeas(k) = (adcValue - adcUpright) * angleScale;

    %% --------------------------------------------------------
    %  Filter angle and estimate angular velocity
    % ---------------------------------------------------------

    thetaFilt(k) = thetaFilt(k-1) + alpha * (thetaMeas(k) - thetaFilt(k-1));

    thetaDotRaw(k) = (thetaFilt(k) - thetaFilt(k-1)) / Ts;

    thetaDotFilt(k) = thetaDotFilt(k-1) + beta * ...
                     (thetaDotRaw(k) - thetaDotFilt(k-1));

    %% --------------------------------------------------------
    %  PID controller
    % ---------------------------------------------------------

    thetaRef = 0;

    error = thetaRef - thetaFilt(k);

    integral = integral + error * Ts;

    % Anti-windup clamp
    integral = max(-Imax, min(Imax, integral));

    % Derivative on measurement:
    % u = Kp*error + Ki*integral - Kd*thetaDot
    uRaw(k) = Kp * error + Ki * integral - Kd * thetaDotFilt(k);

    % Saturate command to represent max PWM authority
    uCmd(k) = max(-1, min(1, uRaw(k)));

    %% --------------------------------------------------------
    %  BTS7960-style H-bridge mapping
    % ---------------------------------------------------------

    if abs(uCmd(k)) < pwmDeadband
        duty = 0;
        direction = 0;
    else
        duty = (abs(uCmd(k)) - pwmDeadband) / (1 - pwmDeadband);
        duty = minDuty + (1 - minDuty) * duty;
        duty = max(0, min(1, duty));
        direction = sign(uCmd(k));
    end

    dutyCmd(k) = duty;

    % Typical BTS7960 module usage:
    % positive command: RPWM gets PWM, LPWM = 0
    % negative command: LPWM gets PWM, RPWM = 0
    %
    % If your real motor direction is reversed, swap RPWM/LPWM
    % or set motorSign = -1.
    if direction > 0
        RPWM(k) = duty;
        LPWM(k) = 0;
    elseif direction < 0
        RPWM(k) = 0;
        LPWM(k) = duty;
    else
        RPWM(k) = 0;
        LPWM(k) = 0;
    end

    %% --------------------------------------------------------
    %  Driver voltage approximation
    % ---------------------------------------------------------

    % Approximate voltage loss in driver due to current.
    % For a first model you could also simply use:
    % vMotor(k) = motorSign * direction * duty * Vbat;
    vAvailable = max(Vbat - R_driver * abs(iMotor(k-1)), 0);

    vMotor(k) = motorSign * direction * duty * vAvailable;

    %% --------------------------------------------------------
    %  DC motor model
    % ---------------------------------------------------------

    % Simple quasi-static current model:
    %
    % i = (V - Ke*w) / R
    %
    % This ignores motor inductance. That is okay for a first
    % control-loop simulation because motor electrical dynamics are
    % usually much faster than the pendulum motion.
    iMotor(k) = (vMotor(k) - Ke * phiDot(k-1)) / Rm;

    % Simulated current limiting
    iMotor(k) = max(-I_limit, min(I_limit, iMotor(k)));

    % Motor torque
    tauMotor(k) = Kt * iMotor(k);

    %% --------------------------------------------------------
    %  Rotary arm dynamics
    % ---------------------------------------------------------

    phiDDot = (tauMotor(k) - b_phi * phiDot(k-1)) / J_phi;

    phiDot(k) = phiDot(k-1) + phiDDot * Ts;
    phi(k) = phi(k-1) + phiDot(k) * Ts;

    %% --------------------------------------------------------
    %  Pendulum dynamics, linearized near upright
    % ---------------------------------------------------------

    thetaDDot = (g/l) * theta(k-1) ...
              + couplingSign * (r/l) * phiDDot ...
              - b_theta * thetaDot(k-1);

    thetaDot(k) = thetaDot(k-1) + thetaDDot * Ts;
    theta(k) = theta(k-1) + thetaDot(k) * Ts;

end

%% ============================================================
%  PERFORMANCE METRICS, ORIGINAL REPRESENTATION
%  Upright reference = 0 deg
% ============================================================

thetaRefDeg = 0;                 % balanced position

% Choose which signal to evaluate.
% false = use true simulated angle
% true  = use filtered measured angle, closer to what controller sees
useFilteredSignalForMetrics = false;

if useFilteredSignalForMetrics
    thetaMetricRad = wrapToPiLocal(thetaFilt);
else
    thetaMetricRad = wrapToPiLocal(theta);
end

thetaDeg = rad2deg(thetaMetricRad);

%% ------------------------------------------------------------
%  Percent overshoot
% ------------------------------------------------------------

thetaInitialDeg = thetaDeg(1);

% Control error is reference minus measured angle
initialErrorDeg = thetaRefDeg - thetaInitialDeg;

if abs(initialErrorDeg) < 1e-9

    percentOvershoot = NaN;
    overshootAmountDeg = NaN;
    idxOvershoot = NaN;

else

    % Direction the response must travel to reach the reference
    directionToReference = sign(initialErrorDeg);

    % Overshoot means going past the reference in that same direction.
    %
    % Example:
    % thetaInitial = +5 deg
    % reference = 0 deg
    % directionToReference = -1
    % if theta reaches -1.2 deg:
    % overshootSignal = -1 * (-1.2) = +1.2 deg
    %
    overshootSignal = directionToReference * (thetaDeg - thetaRefDeg);

    [overshootAmountDeg, idxOvershoot] = max(overshootSignal);

    overshootAmountDeg = max(0, overshootAmountDeg);

    percentOvershoot = 100 * overshootAmountDeg / abs(initialErrorDeg);

end

%% ------------------------------------------------------------
%  Settling time
% ------------------------------------------------------------

% Standard settling band is often 2 percent of the initial error.
% For this noisy pendulum simulation, use a minimum practical band too.
settlingPercent = 0.02;          % 2 percent criterion
settlingMinDeg = 0.5;            % minimum practical band, degrees

settlingBandDeg = max(settlingPercent * abs(initialErrorDeg), settlingMinDeg);

% Since the reference is 0 deg, the response is settled when:
%
% abs(theta) <= settlingBandDeg
%
insideBand = abs(thetaDeg - thetaRefDeg) <= settlingBandDeg;

% Settling time is the first time after which the signal stays inside
% the settling band for the rest of the simulation.
lastOutsideIdx = find(~insideBand, 1, 'last');

if isempty(lastOutsideIdx)
    idxSettling = 1;
    settlingTime = t(1);
elseif lastOutsideIdx < length(t)
    idxSettling = lastOutsideIdx + 1;
    settlingTime = t(idxSettling);
else
    idxSettling = NaN;
    settlingTime = NaN;
end

%% ------------------------------------------------------------
%  Steady-state error
% ------------------------------------------------------------

% Estimate steady-state error using the final portion of the response.
ssWindowSec = 0.5;               % average over final 0.5 seconds
ssStartTime = t(end) - ssWindowSec;

ssIdx = t >= ssStartTime;

% Control error definition:
%
% e = reference - measured angle
%
steadyStateErrorDeg = mean(thetaRefDeg - thetaDeg(ssIdx));

% Useful additional quantity: average absolute final error
steadyStateAbsErrorDeg = mean(abs(thetaRefDeg - thetaDeg(ssIdx)));

% Optional: final average angle offset from upright
finalAngleOffsetDeg = mean(thetaDeg(ssIdx) - thetaRefDeg);

% Function to help printi metrics
function angleWrapped = wrapToPiLocal(angle)
    angleWrapped = mod(angle + pi, 2*pi) - pi;
end

%% ------------------------------------------------------------
%  Print results
% ------------------------------------------------------------

fprintf('\n========== Performance Metrics ==========\n');
fprintf('Reference angle: %.2f deg\n', thetaRefDeg);
fprintf('Initial angle: %.3f deg\n', thetaInitialDeg);
fprintf('Initial error, ref - theta: %.3f deg\n', initialErrorDeg);

if isnan(percentOvershoot)
    fprintf('Percent overshoot: undefined, initial error is zero\n');
else
    fprintf('Maximum overshoot amount: %.3f deg\n', overshootAmountDeg);
    fprintf('Percent overshoot: %.2f %%\n', percentOvershoot);
end

if isnan(settlingTime)
    fprintf('Settling time: not settled within +/- %.3f deg band\n', settlingBandDeg);
else
    fprintf('Settling time: %.3f s\n', settlingTime);
end

fprintf('Settling band: +/- %.3f deg\n', settlingBandDeg);
fprintf('Signed steady-state error, ref - theta: %.3f deg\n', steadyStateErrorDeg);
fprintf('Mean absolute steady-state error: %.3f deg\n', steadyStateAbsErrorDeg);
fprintf('Final average angle offset from upright: %.3f deg\n', finalAngleOffsetDeg);
fprintf('=========================================\n\n');

%% ------------------------------------------------------------
%  Plot angle response with performance metrics
% ------------------------------------------------------------

figure;

hAngle = plot(t, thetaDeg, 'LineWidth', 1.5);
hold on;

hRef = yline(thetaRefDeg, '--', 'Reference = 0 deg');

hUpper = yline(thetaRefDeg + settlingBandDeg, ':');
hLower = yline(thetaRefDeg - settlingBandDeg, ':');

legendHandles = [hAngle, hRef, hUpper, hLower];
legendEntries = {'Pendulum angle', ...
                 'Reference', ...
                 'Upper settling band', ...
                 'Lower settling band'};

% Mark overshoot point if overshoot occurred
if ~isnan(idxOvershoot) && overshootAmountDeg > 0
    hOS = plot(t(idxOvershoot), thetaDeg(idxOvershoot), ...
               'o', 'MarkerSize', 8, 'LineWidth', 1.5);
    legendHandles(end+1) = hOS;
    legendEntries{end+1} = 'Peak overshoot';
end

% Mark settling time if settled
if ~isnan(settlingTime)
    hSettleLine = xline(settlingTime, '--');
    hSettlePoint = plot(t(idxSettling), thetaDeg(idxSettling), ...
                        's', 'MarkerSize', 8, 'LineWidth', 1.5);

    legendHandles(end+1) = hSettleLine;
    legendEntries{end+1} = 'Settling time';

    legendHandles(end+1) = hSettlePoint;
    legendEntries{end+1} = 'Settling point';
end

grid on;
xlabel('Time [s]');
ylabel('Pendulum angle from upright [deg]');
title('Pendulum Angle Response with Performance Metrics');

% Text box for metrics
if isnan(percentOvershoot)
    osText = 'undefined';
else
    osText = sprintf('%.2f %%', percentOvershoot);
end

if isnan(settlingTime)
    settlingText = 'not settled';
else
    settlingText = sprintf('%.3f s', settlingTime);
end

metricsText = sprintf(['%% Overshoot = %s\n' ...
                       'Settling time = %s\n' ...
                       'SSE, ref - theta = %.3f deg\n' ...
                       'Mean |SSE| = %.3f deg\n' ...
                       'Settling band = +/- %.3f deg'], ...
                       osText, ...
                       settlingText, ...
                       steadyStateErrorDeg, ...
                       steadyStateAbsErrorDeg, ...
                       settlingBandDeg);

text(0.98, 0.98, metricsText, ...
     'Units', 'normalized', ...
     'HorizontalAlignment', 'right', ...
     'VerticalAlignment', 'top', ...
     'BackgroundColor', 'white', ...
     'Color', 'black', ...
     'EdgeColor', 'black', ...
     'Margin', 6);

legend(legendHandles, legendEntries, 'Location', 'best');
figure;
plot(t, thetaMeas * 180/pi, ':', 'LineWidth', 1.0);
hold on;
plot(t, thetaFilt * 180/pi, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Angle [deg]');
title('Measured vs Filtered Potentiometer Angle');
legend('Measured angle', 'Filtered angle');

figure;
plot(t, uCmd, 'LineWidth', 1.5);
hold on;
plot(t, dutyCmd, '--', 'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('Command');
title('PID Command and PWM Duty');
legend('uCmd, signed', 'dutyCmd, magnitude');

figure;
plot(t, vMotor, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Motor voltage [V]');
title('Effective Motor Voltage from BTS7960 Model');

figure;
plot(t, iMotor, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Motor current [A]');
title('Motor Current');

figure;
plot(t, rad2deg(phi), 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Arm angle [deg]');
title('Rotary Arm Angle');

figure;
plot(t, RPWM, 'LineWidth', 1.5);
hold on;
plot(t, LPWM, '--', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('PWM duty');
title('Simulated BTS7960 RPWM and LPWM Signals');
legend('RPWM', 'LPWM');