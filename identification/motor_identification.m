clc; clear; close all

%% Data acquisition
s = serialport("COM3",115200);
configureTerminator(s,"LF");
s.Timeout = 10;
pause(2); flush(s);
writeline(s,"START");
line = "";
while line ~= "BEGIN"
    line = strtrim(readline(s));
end
disp("Acquiring data (~100 s)...")
data = [];
while true
    line = strtrim(readline(s));
    if line == "DONE", break; end
    if count(line,",") ~= 4
        if count(line,",") == 8
            error("Old firmware on ESP32: upload the sketch again");
        end
        continue
    end
    v = sscanf(char(line),'%f,%f,%f,%f,%f');
    if numel(v)==5, data(end+1,:) = v'; end
end
clear s
writematrix(data,"data_complet.csv");
fprintf("Samples: %d / 4950\n", size(data,1));
assert(size(data,1) >= 4900, "Incomplete data")

%% Data preparation
Te = 0.02;
y = diff(data(:,3))./(diff(data(:,1))*1e-6);
u = data(2:end,2);
p = data(2:end,4);
L = data(2:end,5);

%% 1. Static curve f(u)
us = zeros(13,1); ys = zeros(13,1);
for i = 1:13
    k = find(p==1 & L==i);
    k = k(end-49:end);
    us(i) = mean(u(k));  ys(i) = mean(y(k));
end
X = us/255;
c = [ones(13,1) X X.^2 X.^3] \ ys
f = @(u) c(1) + c(2)*(u/255) + c(3)*(u/255).^2 + c(4)*(u/255).^3;

%% 2. Linear dynamics G(z) by least squares
v = f(u);
k = find(p==3);
k = k(p(k-1)==3);
Y   = y(k)   - v(k-1);
Phi = y(k-1) - v(k-1);
a1 = -(Phi\Y)
Gz = tf([0 1+a1],[1 a1],Te)
if a1<0 && a1>-1
    tau = -Te/log(-a1)
    Gs = tf(1,[tau 1])
end

%% 3. Model validation
ym = v(1) + filter([0 1+a1],[1 a1],v-v(1));
k = p==4;
FIT = 100*(1-norm(y(k)-ym(k))/norm(y(k)-mean(y(k))))

figure
subplot(2,1,1)
uu = 70:250;
plot(us,ys,'o',uu,f(uu)); grid on
xlabel("PWM"); ylabel("counts/s"); title("Static curve f(u)")
subplot(2,1,2)
plot([y(k) ym(k)]); grid on
xlabel("Sample"); ylabel("counts/s")
legend("Measured","Model")
title("Global validation, FIT = "+round(FIT,1)+" %")