
function [F,G,info] = SegwayFitness(K,initialTilt,payload)
% V1.3 - Multi-objective Segway fitness function
%
% INPUT:
% K = [Kp Ki Kd], one row per candidate
%
% OUTPUT:
% F = [Pitch ITAE, Modelled battery energy]
% G = Constraint values (<= 0 is feasible)
% info = Simulation details
%
% Based on the V1.2B numerical model.
% All parameters are assumed.

if nargin < 2
    initialTilt = 3;
end

if nargin < 3
    payload = 0;
end

if size(K,2) ~= 3
    error('K must contain three columns: [Kp Ki Kd].');
end

n = size(K,1);

F = zeros(n,2);
G = zeros(n,8);
reports = cell(n,1);

for j = 1:n
    [F(j,:),G(j,:),reports{j}] = ...
        evaluateController(K(j,:),initialTilt,payload);
end

if n == 1
    info = reports{1};
else
    info = reports;
end

end

%% 1. EVALUATE ONE PID CONTROLLER

function [f,g,report] = evaluateController(K,tilt,payload)

% Default output for a failed simulation
f = [1e6,1e6];
g = 100*ones(1,8);

report = struct('passed',false,'reason','Simulation failed');

if any(~isfinite(K))
    return;
end

%% Mechanical parameters

p.Mw = 4;
p.mb = 65;
p.r = 0.16;
p.l = 0.55;
p.Jw = 0.04;
p.Jb = 8;
p.b = 1.2;
p.g = 9.81;

% Optional rider/payload change
if payload > 0

    hAdd = 0.80;
    mbOld = p.mb;
    lOld = p.l;

    p.mb = mbOld + payload;

    p.l = (mbOld*lOld + payload*hAdd)/p.mb;

    p.Jb = p.Jb ...
         + mbOld*(lOld-p.l)^2 ...
         + payload*(hAdd-p.l)^2;
end

p.M = p.Mw + p.Jw/p.r^2;
p.I = p.Jb + p.mb*p.l^2;

%% Motor parameters

p.Rm = 0.4;
p.Lm = 0.003;
p.Kt = 0.6;
p.Ke = 0.6;

p.Vmax = 24;
p.Imax = 12;
p.IrefMax = 11.8;
p.torqueMax = 20;

p.etaDrive = 0.90;
p.Kcurrent = 1.0;

%% Candidate PID gains

p.Kp = K(1);
p.Ki = K(2);
p.Kd = K(3);

% Fixed outer controller
p.Kx = 0.03;
p.Kv = 0.10;
p.thetaRefMax = deg2rad(2);

%% Constraints

p.thetaLimit = deg2rad(15);
p.positionLimit = 1.0;
p.velocityLimit = 1.0;

p.finalPositionTol = 0.02;
p.finalVelocityTol = 0.005;
p.finalPitchTol = deg2rad(0.1);

%% Initial states

% Same 12-state formulation as V1.2B
z0 = zeros(12,1);
z0(3) = deg2rad(tilt);

T = 8;

opts = odeset( ...
    'RelTol',1e-8, ...
    'AbsTol',1e-10, ...
    'MaxStep',0.003, ...
    'Events',@(t,z) stopDivergence(t,z));

%% Run simulation

try
    [t,z] = ode45( ...
        @(t,z) vehicleODE(t,z,p), ...
        [0 T],z0,opts);
catch
    report.reason = 'ODE solver failed';
    return;
end

if isempty(z) || ...
   any(~isfinite(z(:))) || ...
   t(end) < T-1e-5

    report.reason = 'Simulation diverged or stopped early';
    return;
end

%% Extract states

x = z(:,1);
v = z(:,2);
theta = z(:,3);
current = z(:,6);

%% Objectives

f = [z(end,12),z(end,7)];

%% Reconstruct motor voltage

voltage = zeros(numel(t),1);

for k = 1:numel(t)

    [~,s] = vehicleODE(t(k),z(k,:)',p);
    voltage(k) = s.voltage;

end

%% Normalized constraints
% Each must be <= 0 to be feasible.

g = [ ...
    max(abs(theta))/p.thetaLimit - 1, ...
    max(abs(x))/p.positionLimit - 1, ...
    max(abs(v))/p.velocityLimit - 1, ...
    abs(x(end))/p.finalPositionTol - 1, ...
    abs(v(end))/p.finalVelocityTol - 1, ...
    abs(theta(end))/p.finalPitchTol - 1, ...
    max(abs(current))/p.Imax - 1, ...
    max(abs(voltage))/p.Vmax - 1];

%% Report

report.passed = all(g <= 1e-6);
report.reason = 'Simulation completed';
report.finalPosition = x(end);
report.finalVelocity = v(end);
report.finalPitchDeg = rad2deg(theta(end));
report.peakCurrent = max(abs(current));
report.peakVoltage = max(abs(voltage));
report.peakTorque = max(abs(2*p.Kt*current));
report.ITAE = f(1);
report.energy = f(2);

end

%% 2. COUPLED VEHICLE AND MOTOR MODEL

function [dz,s] = vehicleODE(t,z,p)

x = z(1);
xDot = z(2);
theta = z(3);
thetaDot = z(4);
integralError = z(5);
current = z(6);

%% Outer controller

thetaRef = -p.Kx*x - p.Kv*xDot;

thetaRef = max(-p.thetaRefMax, ...
           min(p.thetaRefMax,thetaRef));

%% Inner PID

balanceError = theta-thetaRef;

rawTorque = p.Kp*balanceError ...
          + p.Ki*integralError ...
          + p.Kd*thetaDot;

torqueCommand = max(-p.torqueMax, ...
                min(p.torqueMax,rawTorque));

%% Current reference

currentRefRaw = torqueCommand/(2*p.Kt);

currentRef = max(-p.IrefMax, ...
             min(p.IrefMax,currentRefRaw));

%% Motor model

motorSpeed = xDot/p.r-thetaDot;

voltageRaw = p.Rm*currentRef ...
           + p.Ke*motorSpeed ...
           + p.Kcurrent*(currentRef-current);

voltage = max(-p.Vmax, ...
          min(p.Vmax,voltageRaw));

%% Current boundary protection

vBoundary = p.Rm*current+p.Ke*motorSpeed;

if current >= p.Imax
    voltage = min(voltage,vBoundary);
elseif current <= -p.Imax
    voltage = max(voltage,vBoundary);
end

voltage = max(-p.Vmax,min(p.Vmax,voltage));

currentDot = (voltage ...
            - p.Rm*current ...
            - p.Ke*motorSpeed)/p.Lm;

torqueActual = 2*p.Kt*current;

%% Mechanical dynamics

A = [p.M+p.mb, p.mb*p.l*cos(theta);
     p.mb*p.l*cos(theta), p.I];

B = [torqueActual/p.r ...
     - p.b*xDot ...
     + p.mb*p.l*sin(theta)*thetaDot^2;

     p.mb*p.g*p.l*sin(theta)-torqueActual];

acceleration = A\B;

%% Anti-windup

torqueSaturated = abs(rawTorque) > p.torqueMax;
currentSaturated = abs(currentRefRaw) > p.IrefMax;
voltageSaturated = abs(voltageRaw) > p.Vmax;

saturated = torqueSaturated || ...
            currentSaturated || ...
            voltageSaturated;

if p.Ki == 0
    intDot = 0;
elseif saturated && balanceError*rawTorque > 0
    intDot = 0;
else
    intDot = balanceError;
end

%% Electrical power and energy

terminalPower = 2*voltage*current;

positivePower = max(terminalPower,0);

batteryPower = positivePower/p.etaDrive;

copperPower = 2*p.Rm*current^2;

dumpPower = max(-terminalPower,0);

driveLossPower = positivePower ...
               *(1/p.etaDrive-1);

frictionPower = p.b*xDot^2;

%% State derivatives

dz = [ ...
    xDot;
    acceleration(1);
    thetaDot;
    acceleration(2);
    intDot;
    currentDot;
    batteryPower;
    copperPower;
    dumpPower;
    driveLossPower;
    frictionPower;
    t*abs(theta)];

%% Output

s.voltage = voltage;
s.torque = torqueActual;
s.thetaRef = thetaRef;

end

%% 3. STOP CLEARLY DIVERGENT SIMULATIONS

function [value,isterminal,direction] = ...
    stopDivergence(~,z)

% Loose cutoff to stop extreme numerical trajectories.
% The stricter research limits are evaluated separately.

value = [ ...
    deg2rad(35)-abs(z(3));
    5-abs(z(1));
    5-abs(z(2))];

isterminal = [1;1;1];
direction = [-1;-1;-1];

end
