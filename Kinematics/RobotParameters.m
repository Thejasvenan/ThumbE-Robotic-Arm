function Robot = RobotParameters()
% ============================================================
% ROBOT PARAMETERS
% 4-DOF Articulated Manipulator
%
% Joint 1 : Base Yaw
% Joint 2 : Shoulder Pitch
% Joint 3 : Elbow Pitch
% Joint 4 : Wrist Pitch
% Gripper : Fixed to wrist
% ============================================================

%% ---------------- Robot Link Dimensions -------------------

Robot.BaseHeight = 0.20;      % L1 - Base height [m]

Robot.UpperArm  = 0.40;       % L2 - Shoulder to elbow [m]

Robot.Forearm   = 0.35;       % L3 - Elbow to wrist [m]

Robot.Wrist     = 0.10;       % L4 - Wrist link [m]

Robot.Gripper   = 0.10;       % Fixed gripper length [m]


%% ---------------- Joint Limits ------------------------------

% [Minimum Maximum] in degrees

Robot.JointLimit = [

    -180   180;       % Joint 1 - Base Yaw

     -90    90;       % Joint 2 - Shoulder Pitch

    -135   135;       % Joint 3 - Elbow Pitch

     -90    90        % Joint 4 - Wrist Pitch

];


%% ---------------- Payload -----------------------------------

Robot.Payload = 1.0;           % Payload [kg]


%% ---------------- Visual Dimensions -------------------------

% These are only for visualization.
% They do NOT affect the kinematic calculations.

Robot.LinkRadius = 0.025;      % Link thickness [m]

Robot.BaseRadius = 0.07;       % Base column radius [m]

Robot.GripperWidth = 0.08;     % Gripper width [m]


%% ---------------- Useful Derived Values ---------------------

Robot.TotalReach = ...
    Robot.UpperArm + ...
    Robot.Forearm + ...
    Robot.Wrist + ...
    Robot.Gripper;

end