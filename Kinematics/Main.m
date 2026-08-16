clc;
clear;
close all;

%% ============================================================
% LOAD PARAMETERS
% ============================================================

Robot = RobotParameters();


%% ============================================================
% BUILD ROBOT
% ============================================================

robot = BuildRobot(Robot);


%% ============================================================
% DISPLAY ROBOT INFORMATION
% ============================================================

fprintf('\n');
fprintf('============================================\n');
fprintf('       4-DOF ROBOT ARM MODEL\n');
fprintf('============================================\n\n');

fprintf('Base Height : %.3f m\n', Robot.BaseHeight);
fprintf('Upper Arm   : %.3f m\n', Robot.UpperArm);
fprintf('Forearm     : %.3f m\n', Robot.Forearm);
fprintf('Wrist       : %.3f m\n', Robot.Wrist);
fprintf('Gripper     : %.3f m\n', Robot.Gripper);

fprintf('--------------------------------------------\n');
fprintf('Nominal Reach : %.3f m\n', Robot.TotalReach);
fprintf('--------------------------------------------\n');
fprintf('Payload : %.2f kg\n', Robot.Payload);


%% ============================================================
% HOME CONFIGURATION
% ============================================================

qHome = homeConfiguration(robot);


%% ============================================================
% CREATE FIGURE AND AXES
% ============================================================

fig = figure( ...
    'Name','4-DOF Robot Joint Test', ...
    'Color','w');

ax = axes('Parent',fig);

grid(ax,'on');
axis(ax,'equal');

xlabel(ax,'X (m)');
ylabel(ax,'Y (m)');
zlabel(ax,'Z (m)');

title(ax,'4-DOF Robot - Joint Test');

view(ax,135,25);

% Fixed viewing range
xlim(ax,[-1.1 1.1]);
ylim(ax,[-1.1 1.1]);
zlim(ax,[-0.2 1.1]);


%% ============================================================
% INITIAL ROBOT DISPLAY
% ============================================================

show(robot, ...
    qHome, ...
    'Parent',ax, ...
    'Frames','on', ...
    'Visuals','on');

drawnow;

pause(2);


%% ============================================================
% JOINT 1 - BASE YAW
% ============================================================

disp(' ');
disp('Testing Joint 1 - Base Yaw');

for theta = linspace(-pi/2,pi/2,60)

    q = [theta 0 0 0];

    show(robot, ...
        q, ...
        'Parent',ax, ...
        'Frames','off', ...
        'Visuals','on', ...
        'PreservePlot',false);

    title(ax,'Joint 1 - Base Yaw');

    drawnow;

end

pause(1);


%% ============================================================
% JOINT 2 - SHOULDER PITCH
% ============================================================

disp('Testing Joint 2 - Shoulder Pitch');

for theta = linspace(-pi/3,pi/3,60)

    q = [0 theta 0 0];

    show(robot, ...
        q, ...
        'Parent',ax, ...
        'Frames','off', ...
        'Visuals','on', ...
        'PreservePlot',false);

    title(ax,'Joint 2 - Shoulder Pitch');

    drawnow;

end

pause(1);


%% ============================================================
% JOINT 3 - ELBOW PITCH
% ============================================================

disp('Testing Joint 3 - Elbow Pitch');

for theta = linspace(-pi/2,pi/2,60)

    q = [0 0 theta 0];

    show(robot, ...
        q, ...
        'Parent',ax, ...
        'Frames','off', ...
        'Visuals','on', ...
        'PreservePlot',false);

    title(ax,'Joint 3 - Elbow Pitch');

    drawnow;

end

pause(1);


%% ============================================================
% JOINT 4 - WRIST PITCH
% ============================================================

disp('Testing Joint 4 - Wrist Pitch');

for theta = linspace(-pi/2,pi/2,60)

    q = [0 0 0 theta];

    show(robot, ...
        q, ...
        'Parent',ax, ...
        'Frames','off', ...
        'Visuals','on', ...
        'PreservePlot',false);

    title(ax,'Joint 4 - Wrist Pitch');

    drawnow;

end


%% ============================================================
% FINISHED
% ============================================================

disp(' ');
disp('============================================');
disp('         JOINT TEST COMPLETE');
disp('============================================');