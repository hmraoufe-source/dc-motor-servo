clc; clear; close all

%% Load data
data = readmatrix("data_complet.csv");
y = diff(data(:,3))./(diff(data(:,1))*1e-6);
u = data(2:end,2);
p = data(2:end,4);
L = data(2:end,5);

%% Static curve (initial estimate)
ss = [];
us = zeros(13,1); ys = zeros(13,1);
for i = 1:13
    k = find(p==1 & L==i);
    k = k(end-49:end);
    ss = [ss; k];
    us(i) = mean(u(k));  ys(i) = mean(y(k));
end
X = us/255;
c0 = [ones(13,1) X X.^2 X.^3] \ ys;

%% Estimation and test sets
est = [ss; find(p==3)];
val = find(p==4);
stp = false(size(y));
for i = (find(diff(u)~=0)+1)'
    j = min(i+39, numel(y));
    if any(p(i)==[1 2]) && any(p(j)==[1 2])
        stp(i:j) = true;
    end
end

%% Model 1: constant time constant
opt = optimset('MaxIter',20000,'MaxFunEvals',20000,'TolX',1e-7,'TolFun',1e-7);
k3 = find(p==3);
q1 = fminsearch(@(q) cost([q 0 0], c0, u, y, k3), -1.9, opt);
y1 = simModel([q1 0 0], c0, u, y);

%% Model 2: time constant depends on PWM, static curve refitted
z = [-2.1 -3.0 -3.4 c0'/1000];
for r = 1:4
    z = fminsearch(@(z) cost(z(1:3), z(4:7)'*1000, u, y, est), z, opt);
end
q = z(1:3);
c = z(4:7)'*1000;
y2 = simModel(q, c, u, y);

%% Results
FIT = @(k,ym) 100*(1-norm(y(k)-ym(k))/norm(y(k)-mean(y(k))));
RMSE = @(k,ym) sqrt(mean((y(k)-ym(k)).^2));
fprintf("Validation FIT  : %.2f %% -> %.2f %%\n", FIT(val,y1), FIT(val,y2));
fprintf("Validation RMSE : %.1f -> %.1f counts/s\n", RMSE(val,y1), RMSE(val,y2));
fprintf("Step test RMSE  : %.1f -> %.1f counts/s\n", RMSE(stp,y1), RMSE(stp,y2));
c
q

%% Plots
tauFun = @(pwm) exp(q(1) + q(2)*(pwm/255-0.627) + q(3)*(pwm/255-0.627).^2);
figure
subplot(3,1,1)
plot([y(val) y1(val) y2(val)]); grid on
legend("Measured","Constant tau","tau(PWM)"); ylabel("counts/s")
title("Validation")
subplot(3,1,2)
plot([y(val)-y1(val) y(val)-y2(val)]); grid on
legend("Constant tau","tau(PWM)"); ylabel("error")
title("Residuals")
subplot(3,1,3)
pwm = 70:250;
plot(pwm, tauFun(pwm), 'LineWidth', 1.5); grid on
xlabel("PWM"); ylabel("tau (s)"); title("Time constant vs PWM")
set(gcf, "Position", [100 60 1000 850])
exportgraphics(gcf, "model_comparison.png", "Resolution", 150)

%% Local functions
function ym = simModel(q, c, u, y)
    x = u/255;
    v = c(1) + c(2)*x + c(3)*x.^2 + c(4)*x.^3;
    tau = exp(q(1) + q(2)*(x-0.627) + q(3)*(x-0.627).^2);
    a = exp(-0.02./tau);
    ym = zeros(size(y));
    ym(1) = y(1);
    for i = 2:numel(y)
        ym(i) = a(i-1)*ym(i-1) + (1-a(i-1))*v(i-1);
    end
end

function J = cost(q, c, u, y, k)
    ym = simModel(q, c, u, y);
    J = sum((y(k)-ym(k)).^2);
end
