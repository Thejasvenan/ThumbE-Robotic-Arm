function robot = BuildRobot(Robot)
% ============================================================
% BUILD ROBOT
%
% 4-DOF Articulated Manipulator
%
% J1 = Base Yaw       -> Z axis
% J2 = Shoulder Pitch -> Y axis
% J3 = Elbow Pitch    -> Y axis
% J4 = Wrist Pitch    -> Y axis
%
% Gripper is fixed to the wrist.
% ============================================================


%% ============================================================
% CREATE ROBOT
% ============================================================

robot = robotics.RigidBodyTree( ...
    'DataFormat','row', ...
    'MaxNumBodies',5);


%% ============================================================
% BODY 1 - BASE COLUMN
% ============================================================

baseColumn = robotics.RigidBody('BaseColumn');

joint1 = robotics.Joint( ...
    'BaseYaw','revolute');

% Raise the first joint to the top of the base
setFixedTransform( ...
    joint1, ...
    trvec2tform([0 0 Robot.BaseHeight]));

% Base rotates around vertical Z axis
joint1.JointAxis = [0 0 1];

joint1.PositionLimits = ...
    deg2rad(Robot.JointLimit(1,:));

baseColumn.Joint = joint1;

addBody(robot,baseColumn,'base');


%% ============================================================
% BODY 2 - UPPER ARM
% ============================================================

upperArm = robotics.RigidBody('UpperArm');

joint2 = robotics.Joint( ...
    'ShoulderPitch','revolute');

% Shoulder joint is located at top of base
setFixedTransform(joint2,eye(4));

% Shoulder rotates about Y
joint2.JointAxis = [0 1 0];

joint2.PositionLimits = ...
    deg2rad(Robot.JointLimit(2,:));

upperArm.Joint = joint2;

addBody(robot,upperArm,'BaseColumn');


%% ============================================================
% BODY 3 - FOREARM
% ============================================================

forearm = robotics.RigidBody('Forearm');

joint3 = robotics.Joint( ...
    'ElbowPitch','revolute');

% Elbow is located at end of upper arm
setFixedTransform( ...
    joint3, ...
    trvec2tform([Robot.UpperArm 0 0]));

% Elbow rotates about Y
joint3.JointAxis = [0 1 0];

joint3.PositionLimits = ...
    deg2rad(Robot.JointLimit(3,:));

forearm.Joint = joint3;

addBody(robot,forearm,'UpperArm');


%% ============================================================
% BODY 4 - WRIST
% ============================================================

wrist = robotics.RigidBody('Wrist');

joint4 = robotics.Joint( ...
    'WristPitch','revolute');

% Wrist joint is located at end of forearm
setFixedTransform( ...
    joint4, ...
    trvec2tform([Robot.Forearm 0 0]));

% Wrist rotates about Y
joint4.JointAxis = [0 1 0];

joint4.PositionLimits = ...
    deg2rad(Robot.JointLimit(4,:));

wrist.Joint = joint4;

addBody(robot,wrist,'Forearm');


%% ============================================================
% BODY 5 - FIXED GRIPPER
% ============================================================

gripper = robotics.RigidBody('Gripper');

% Gripper starts at the end of the wrist
setFixedTransform( ...
    gripper.Joint, ...
    trvec2tform([Robot.Wrist 0 0]));

% No joint -> fixed connection
addBody(robot,gripper,'Wrist');


%% ============================================================
% VISUAL GEOMETRY
% ============================================================

% ---------------- BASE ----------------

addVisual( ...
    baseColumn, ...
    'Cylinder', ...
    [Robot.BaseRadius Robot.BaseHeight], ...
    trvec2tform([0 0 -Robot.BaseHeight/2]));


% ---------------- UPPER ARM ----------------

addVisual( ...
    upperArm, ...
    'Box', ...
    [Robot.UpperArm ...
     2*Robot.LinkRadius ...
     2*Robot.LinkRadius], ...
    trvec2tform([Robot.UpperArm/2 0 0]));


% ---------------- FOREARM ----------------

addVisual( ...
    forearm, ...
    'Box', ...
    [Robot.Forearm ...
     2*Robot.LinkRadius ...
     2*Robot.LinkRadius], ...
    trvec2tform([Robot.Forearm/2 0 0]));


% ---------------- WRIST ----------------

addVisual( ...
    wrist, ...
    'Box', ...
    [Robot.Wrist ...
     2*Robot.LinkRadius ...
     2*Robot.LinkRadius], ...
    trvec2tform([Robot.Wrist/2 0 0]));


% ---------------- GRIPPER ----------------

addVisual( ...
    gripper, ...
    'Box', ...
    [Robot.Gripper ...
     Robot.GripperWidth ...
     0.03], ...
    trvec2tform([Robot.Gripper/2 0 0]));

end