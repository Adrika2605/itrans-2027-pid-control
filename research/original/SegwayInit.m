
function X = SegwayInit(N)
% V1.3.4 - PID population initialization

lower = [180,0,20];
upper = [400,1,70];

% Random PID gains within defined bounds
X = lower + rand(N,3).*(upper-lower);

% Include the known feasible baseline
if N >= 1
    X(1,:) = [260,0,40];
end

end
