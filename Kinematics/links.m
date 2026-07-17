% 4-DoF Articulated Manipulator Visualization (Modified DH)
clc; clear; close all;
import robotics.*;

% ---- Define DH Parameters ----
% [theta d a alpha]
L1 = 0.2;   % Link 1 length (shoulder)
L2 = 0.4;   % Link 2 length (elbow)
L3 = 0.2;   % Link 3 length (wrist link)

% Create a rigid body tree
robot = robotics.RigidBodyTree('DataFormat','row','MaxNumBodies',4);

% ----- Joint 1: Base rotation -----
body1 = robotics.RigidBody('link1');
joint1 = robotics.Joint('joint1','revolute');
setFixedTransform(joint1, trvec2tform([0 0 0]) * axang2tform([1 0 0 0]));
joint1.JointAxis = [0 0 1];  % z-axis rotation
body1.Joint = joint1;
addBody(robot, body1, 'base');

% ----- Joint 2: Shoulder -----
body2 = robotics.RigidBody('link2');
joint2 = robotics.Joint('joint2','revolute');
setFixedTransform(joint2, trvec2tform([0 0 0]) * axang2tform([0 1 0 0]));
joint2.JointAxis = [0 1 0];
body2.Joint = joint2;
addBody(robot, body2, 'link1');

% ----- Joint 3: Elbow -----
body3 = robotics.RigidBody('link3');
joint3 = robotics.Joint('joint3','revolute');
setFixedTransform(joint3, trvec2tform([L1 0 0]) * axang2tform([0 1 0 0]));
joint3.JointAxis = [0 1 0];
body3.Joint = joint3;
addBody(robot, body3, 'link2');

% ----- Joint 4: Wrist rotation -----
body4 = robotics.RigidBody('link4');
joint4 = robotics.Joint('joint4','revolute');
setFixedTransform(joint4, trvec2tform([L2 0 0]) * axang2tform([1 0 0 0]));
joint4.JointAxis = [1 0 0];
body4.Joint = joint4;
addBody(robot, body4, 'link3');

% ----- End-effector -----
tool = robotics.RigidBody('tool');
setFixedTransform(tool.Joint, trvec2tform([L3 0 0]));
addBody(robot, tool, 'link4');

% ---- Visualize ----
figure('Color','w');
show(robot);
title('4-DoF Articulated Robot Arm');
axis equal; view(135,20);
hold on;

% ---- Motion Visualization ----
q = zeros(1,4);
for t = linspace(0,pi/2,50)
    q = [t, sin(t), -t/2, t/3];
    show(robot, q, 'PreservePlot', false, 'Frames', 'off');
    drawnow;
end

% ---- Workspace Estimation ----
theta1 = linspace(-pi/2, pi/2, 20);
theta2 = linspace(-pi/2, pi/2, 20);
theta3 = linspace(-pi/2, pi/2, 20);

points = [];
for i = 1:length(theta1)
    for j = 1:length(theta2)
        for k = 1:length(theta3)
            q = [theta1(i) theta2(j) theta3(k) 0];
            T = getTransform(robot, q, 'tool');
            points(end+1,:) = tform2trvec(T);
        end
    end
end
scatter3(points(:,1), points(:,2), points(:,3), 10, 'r', 'filled');
title('4-DoF Arm Workspace Visualization');
xlabel('X'); ylabel('Y'); zlabel('Z');
