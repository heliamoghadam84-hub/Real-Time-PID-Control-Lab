% Run after sim. Replay the recorded voltage and load with exact ZOH.
data = readmatrix('trace.csv','NumHeaderLines',1);
assert(isequal(size(data),[6000 7]));
F = expm(0.001*[-100 -10 100 0; 20 -0.4 0 -200; zeros(2,4)]);
state = zeros(2,1);
speed = zeros(size(data,1),1);
for k = 1:numel(speed)
    speed(k) = state(2);
    state = F(1:2,:)*[state;data(k,5);data(k,6)];
end
fprintf('Peak speed discrepancy %.9g rad/s\n',max(abs(speed-data(:,3))));
plot(data(:,1),data(:,3),data(:,1),speed,'--');
legend('C RK4','MATLAB ZOH'); xlabel('Time (s)'); ylabel('Speed (rad/s)');
