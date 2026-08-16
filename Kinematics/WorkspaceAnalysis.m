clc;
clear;
close all;

%% ============================================================
% LOAD ROBOT
% ============================================================

Robot = RobotParameters();

robot = BuildRobot(Robot);


%% ============================================================
% ANALYSIS SETTINGS
% ============================================================

% Number of samples for each joint

N1 = 25;       % Base yaw
N2 = 25;       % Shoulder
N3 = 25;       % Elbow
N4 = 15;       % Wrist


%% ============================================================
% JOINT ANGLE RANGES
% ============================================================

q1 = linspace( ...
    deg2rad(Robot.JointLimit(1,1)), ...
    deg2rad(Robot.JointLimit(1,2)), N1);

q2 = linspace( ...
    deg2rad(Robot.JointLimit(2,1)), ...
    deg2rad(Robot.JointLimit(2,2)), N2);

q3 = linspace( ...
    deg2rad(Robot.JointLimit(3,1)), ...
    deg2rad(Robot.JointLimit(3,2)), N3);

q4 = linspace( ...
    deg2rad(Robot.JointLimit(4,1)), ...
    deg2rad(Robot.JointLimit(4,2)), N4);


%% ============================================================
% TOTAL NUMBER OF CONFIGURATIONS
% ============================================================

totalConfigurations = ...
    N1*N2*N3*N4;

fprintf('\n');
fprintf('============================================\n');
fprintf('       WORKSPACE ANALYSIS\n');
fprintf('============================================\n');

fprintf('\nTotal configurations sampled: %d\n', ...
    totalConfigurations);


%% ============================================================
% PREALLOCATE
% ============================================================

points = zeros(totalConfigurations,3);

counter = 1;


%% ============================================================
% FORWARD KINEMATICS SAMPLING
% ============================================================

fprintf('\nCalculating reachable points...\n');

for i = 1:N1

    for j = 1:N2

        for k = 1:N3

            for m = 1:N4

                q = [ ...
                    q1(i) ...
                    q2(j) ...
                    q3(k) ...
                    q4(m)];

                T = getTransform( ...
                    robot, ...
                    q, ...
                    'Gripper');

                p = tform2trvec(T);

                points(counter,:) = p;

                counter = counter + 1;

            end

        end

    end

    fprintf('Progress: %.0f %%\n', ...
        100*i/N1);

end


%% ============================================================
% REMOVE UNUSED POINTS
% ============================================================

points = points(1:counter-1,:);


%% ============================================================
% XYZ DATA
% ============================================================

X = points(:,1);
Y = points(:,2);
Z = points(:,3);


%% ============================================================
% RADIAL DISTANCE FROM BASE
% ============================================================

R = sqrt(X.^2 + Y.^2);


%% ============================================================
% BASIC WORKSPACE RESULTS
% ============================================================

maxHorizontalReach = max(R);

minHorizontalReach = min(R);

maxHeight = max(Z);

minHeight = min(Z);


%% ============================================================
% DISPLAY RESULTS
% ============================================================

fprintf('\n');
fprintf('============================================\n');
fprintf('          WORKSPACE RESULTS\n');
fprintf('============================================\n');

fprintf('\nMaximum horizontal reach : %.3f m\n', ...
    maxHorizontalReach);

fprintf('Minimum horizontal reach : %.3f m\n', ...
    minHorizontalReach);

fprintf('Maximum vertical reach   : %.3f m\n', ...
    maxHeight);

fprintf('Minimum reachable height : %.3f m\n', ...
    minHeight);


%% ============================================================
% 3D WORKSPACE
% ============================================================

figure('Color','w');

scatter3( ...
    X,Y,Z, ...
    4, ...
    'filled');

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('3D Reachable Workspace');

grid on;
axis equal;

view(135,25);


%% ============================================================
% DESKTOP WORKSPACE
% ============================================================

% CHANGE THIS TO YOUR ACTUAL TABLE HEIGHT

tableHeight = 0.75;

% Tolerance around tabletop

heightTolerance = 0.025;


desktopMask = ...
    abs(Z-tableHeight) <= heightTolerance;


desktopPoints = points(desktopMask,:);


%% ============================================================
% DESKTOP WORKSPACE RESULT
% ============================================================

fprintf('\n');
fprintf('============================================\n');
fprintf('          DESKTOP WORKSPACE\n');
fprintf('============================================\n');

fprintf('\nTable height : %.3f m\n',tableHeight);

fprintf('Points near tabletop : %d\n', ...
    size(desktopPoints,1));


%% ============================================================
% DESKTOP XY PLOT
% ============================================================

figure('Color','w');

scatter( ...
    desktopPoints(:,1), ...
    desktopPoints(:,2), ...
    8, ...
    'filled');

xlabel('X (m)');
ylabel('Y (m)');

title('Reachable Desktop Area');

grid on;
axis equal;


%% ============================================================
% WORKSPACE VOLUME
% ============================================================

fprintf('\nCalculating approximate workspace volume...\n');

try

    [~,volume] = convhulln(points);

    fprintf('Convex hull volume : %.4f m^3\n',volume);

catch

    volume = NaN;

    fprintf('Workspace volume could not be calculated.\n');

end


%% ============================================================
% FINISH
% ============================================================

fprintf('\n');
fprintf('============================================\n');
fprintf('       WORKSPACE ANALYSIS COMPLETE\n');
fprintf('============================================\n');