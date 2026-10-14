% Simscape(TM) Multibody(TM) version: 24.1

% This is a model data file derived from a Simscape Multibody Import XML file using the smimport function.
% The data in this file sets the block parameter values in an imported Simscape Multibody model.
% For more information on this file, see the smimport function help page in the Simscape Multibody documentation.
% You can modify numerical values, but avoid any other changes to this file.
% Do not add code to this file. Do not edit the physical units shown in comments.

%%%VariableName:smiData


%============= RigidTransform =============%

%Initialize the RigidTransform structure array by filling in null values.
smiData.RigidTransform(30).translation = [0.0 0.0 0.0];
smiData.RigidTransform(30).angle = 0.0;
smiData.RigidTransform(30).axis = [0.0 0.0 0.0];
smiData.RigidTransform(30).ID = "";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(1).translation = [0 0 30.000000000000028];  % mm
smiData.RigidTransform(1).angle = 0;  % rad
smiData.RigidTransform(1).axis = [0 0 0];
smiData.RigidTransform(1).ID = "B[Dummy_Gripper_V3-1:-:Payload_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(2).translation = [3.2862601528904634e-14 4.8494541715626838e-13 15.000000000000355];  % mm
smiData.RigidTransform(2).angle = 3.1415926535897922;  % rad
smiData.RigidTransform(2).axis = [1 -5.5511151231257827e-17 -2.0816681711721685e-16];
smiData.RigidTransform(2).ID = "F[Dummy_Gripper_V3-1:-:Payload_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(3).translation = [-9.7999999999986933 315.81939234382048 190.72026706693646];  % mm
smiData.RigidTransform(3).angle = 1.8173375283554096;  % rad
smiData.RigidTransform(3).axis = [-0.44291598658587306 -0.44291598658586939 -0.77951963262853663];
smiData.RigidTransform(3).ID = "B[Assem1^Robot_Arm_Assembly_V3-1:-:Dummy_Gripper_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(4).translation = [9.7000000000000348 9.6999999999975834 19.999999999997957];  % mm
smiData.RigidTransform(4).angle = 1.5707963267948912;  % rad
smiData.RigidTransform(4).axis = [-2.4336433109598568e-15 3.0126149050995004e-15 1];
smiData.RigidTransform(4).ID = "F[Assem1^Robot_Arm_Assembly_V3-1:-:Dummy_Gripper_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(5).translation = [0 19.999999999999989 0];  % mm
smiData.RigidTransform(5).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(5).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(5).ID = "B[Shoulder_Pivot_V3-1:-:Link 1_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(6).translation = [2.1888135172949625e-14 164.99999999999977 6.4663393570004236e-15];  % mm
smiData.RigidTransform(6).angle = 3.0300319070410433;  % rad
smiData.RigidTransform(6).axis = [0.055838297982312109 0.70600357098191746 -0.70600357098191724];
smiData.RigidTransform(6).ID = "F[Shoulder_Pivot_V3-1:-:Link 1_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(7).translation = [0 35 19.999999999999996];  % mm
smiData.RigidTransform(7).angle = 3.1415926535897931;  % rad
smiData.RigidTransform(7).axis = [1 0 0];
smiData.RigidTransform(7).ID = "B[Shoulder_Pivot_V3-1:-:Link 2_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(8).translation = [-145 -4.2632564145606011e-14 19.999999999999659];  % mm
smiData.RigidTransform(8).angle = 3.1415926535897905;  % rad
smiData.RigidTransform(8).axis = [0.34963742847370638 -0.93688508826338679 -4.9960036108132034e-16];
smiData.RigidTransform(8).ID = "F[Shoulder_Pivot_V3-1:-:Link 2_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(9).translation = [0 0 0];  % mm
smiData.RigidTransform(9).angle = 0;  % rad
smiData.RigidTransform(9).axis = [0 0 0];
smiData.RigidTransform(9).ID = "B[Link 1_V3-1:-:]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(10).translation = [0 0 0];  % mm
smiData.RigidTransform(10).angle = 0;  % rad
smiData.RigidTransform(10).axis = [0 0 0];
smiData.RigidTransform(10).ID = "F[Link 1_V3-1:-:]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(11).translation = [-135.00000000000006 0 -14.999999999999993];  % mm
smiData.RigidTransform(11).angle = 0;  % rad
smiData.RigidTransform(11).axis = [0 0 0];
smiData.RigidTransform(11).ID = "B[Link 3_V3-1:-:Link 2_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(12).translation = [150.00000000000014 2.2737367544323206e-13 -15.000000000004377];  % mm
smiData.RigidTransform(12).angle = 3.1415926535897913;  % rad
smiData.RigidTransform(12).axis = [-0.95371695074823315 -0.30070579950425358 -2.0313611903688411e-15];
smiData.RigidTransform(12).ID = "F[Link 3_V3-1:-:Link 2_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(13).translation = [15.000000000000849 264.99796662522755 149.02826917849799];  % mm
smiData.RigidTransform(13).angle = 2.0943951023931895;  % rad
smiData.RigidTransform(13).axis = [-0.57735026918962706 -0.57735026918962384 0.57735026918962651];
smiData.RigidTransform(13).ID = "B[Assem1^Robot_Arm_Assembly_V3-1:-:Link 3_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(14).translation = [134.99999999999741 3.7836400679225335e-12 -15.000000000002686];  % mm
smiData.RigidTransform(14).angle = 3.1415926535897873;  % rad
smiData.RigidTransform(14).axis = [-0.3355312381509562 0.94202908034990429 -4.7184478546569143e-16];
smiData.RigidTransform(14).ID = "F[Assem1^Robot_Arm_Assembly_V3-1:-:Link 3_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(15).translation = [0 35 19.999999999999996];  % mm
smiData.RigidTransform(15).angle = 3.1415926535897931;  % rad
smiData.RigidTransform(15).axis = [1 0 0];
smiData.RigidTransform(15).ID = "B[Shoulder_Pivot_V3-1:-:Dummy_Motor_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(16).translation = [5.6843418860808015e-14 92.399999999999665 -5.5067062021407764e-14];  % mm
smiData.RigidTransform(16).angle = 2.0943951023931962;  % rad
smiData.RigidTransform(16).axis = [0.57735026918962606 -0.57735026918962595 0.5773502691896254];
smiData.RigidTransform(16).ID = "F[Shoulder_Pivot_V3-1:-:Dummy_Motor_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(17).translation = [165.00000000000003 -9.7999999999999758 -12.400000000000002];  % mm
smiData.RigidTransform(17).angle = 0;  % rad
smiData.RigidTransform(17).axis = [0 0 0];
smiData.RigidTransform(17).ID = "B[Link 2_V3-1:-:Dummy_Motor_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(18).translation = [-310.12154431601766 60.000000000000767 4.546179830180364];  % mm
smiData.RigidTransform(18).angle = 2.094395102393197;  % rad
smiData.RigidTransform(18).axis = [-0.57735026918962629 -0.57735026918962473 -0.57735026918962629];
smiData.RigidTransform(18).ID = "F[Link 2_V3-1:-:Dummy_Motor_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(19).translation = [135.00000000000011 0 -15.000000000000007];  % mm
smiData.RigidTransform(19).angle = 0;  % rad
smiData.RigidTransform(19).axis = [0 0 0];
smiData.RigidTransform(19).ID = "B[Link 3_V3-1:-:Dummy_Motor_V3-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(20).translation = [1.8900436771218665e-12 65.000000000003382 -4.0749625895841746e-12];  % mm
smiData.RigidTransform(20).angle = 2.0943951023931935;  % rad
smiData.RigidTransform(20).axis = [0.57735026918962506 -0.57735026918962806 0.57735026918962418];
smiData.RigidTransform(20).ID = "F[Link 3_V3-1:-:Dummy_Motor_V3-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(21).translation = [165.00000000000003 9.7999999999999758 15.000000000000004];  % mm
smiData.RigidTransform(21).angle = 1.8041124150158794e-16;  % rad
smiData.RigidTransform(21).axis = [1 0 0];
smiData.RigidTransform(21).ID = "B[Link 2_V3-1:-:Dummy_Motor_V3-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(22).translation = [15.663690759945318 44.99999999999855 8.6999305616079852];  % mm
smiData.RigidTransform(22).angle = 2.0943951023931926;  % rad
smiData.RigidTransform(22).axis = [0.57735026918962473 -0.57735026918962606 0.57735026918962651];
smiData.RigidTransform(22).ID = "F[Link 2_V3-1:-:Dummy_Motor_V3-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(23).translation = [0 54.999999999999993 0];  % mm
smiData.RigidTransform(23).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(23).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(23).ID = "B[Dummy_Motor_V3-3:-:Link 3_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(24).translation = [-135.00000000000017 7.2830630415410269e-14 -35.000000000002927];  % mm
smiData.RigidTransform(24).angle = 3.14159265358979;  % rad
smiData.RigidTransform(24).axis = [-1 3.6244555119035006e-30 -2.3910678612574187e-15];
smiData.RigidTransform(24).ID = "F[Dummy_Motor_V3-3:-:Link 3_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(25).translation = [0 0 0];  % mm
smiData.RigidTransform(25).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(25).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(25).ID = "B[Shoulder_Pivot_V3-1:-:Dummy_Motor_V3-4]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(26).translation = [0 50 0];  % mm
smiData.RigidTransform(26).angle = 2.0943951023931948;  % rad
smiData.RigidTransform(26).axis = [0.57735026918962562 -0.57735026918962629 0.57735026918962551];
smiData.RigidTransform(26).ID = "F[Shoulder_Pivot_V3-1:-:Dummy_Motor_V3-4]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(27).translation = [0 50.000000000000014 0];  % mm
smiData.RigidTransform(27).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(27).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(27).ID = "B[Dummy_Motor_V3-4:-:Link 1_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(28).translation = [0 144.99999999999977 0];  % mm
smiData.RigidTransform(28).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(28).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(28).ID = "F[Dummy_Motor_V3-4:-:Link 1_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(29).translation = [1.0547118733938987e-12 290.76936136595134 164.38519638148358];  % mm
smiData.RigidTransform(29).angle = 2.7639142117839195;  % rad
smiData.RigidTransform(29).axis = [-0.69407295162415539 -0.69407295162415061 -0.19111639293235008];
smiData.RigidTransform(29).ID = "AssemblyGround[Assem1^Robot_Arm_Assembly_V3-1:Link 4_V3-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(30).translation = [0 0 0];  % mm
smiData.RigidTransform(30).angle = 0;  % rad
smiData.RigidTransform(30).axis = [0 0 0];
smiData.RigidTransform(30).ID = "RootGround[Link 1_V3-1]";


%============= Solid =============%
%Center of Mass (CoM) %Moments of Inertia (MoI) %Product of Inertia (PoI)

%Initialize the Solid structure array by filling in null values.
smiData.Solid(10).mass = 0.0;
smiData.Solid(10).CoM = [0.0 0.0 0.0];
smiData.Solid(10).MoI = [0.0 0.0 0.0];
smiData.Solid(10).PoI = [0.0 0.0 0.0];
smiData.Solid(10).color = [0.0 0.0 0.0];
smiData.Solid(10).opacity = 0.0;
smiData.Solid(10).ID = "";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(1).mass = 0.25;  % kg
smiData.Solid(1).CoM = [0 17.600000000000001 0];  % mm
smiData.Solid(1).MoI = [50.867291666666674 49.781250000000007 50.867291666666674];  % kg*mm^2
smiData.Solid(1).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(1).color = [0.79607843137254897 0.82352941176470584 0.93725490196078431];
smiData.Solid(1).opacity = 1;
smiData.Solid(1).ID = "Dummy_Motor_V3*:*J4 Motor";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(2).mass = 0.40000000000000002;  % kg
smiData.Solid(2).CoM = [0 22.865617859026198 0];  % mm
smiData.Solid(2).MoI = [133.40508688251424 123.62977676217261 133.40508688251424];  % kg*mm^2
smiData.Solid(2).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(2).color = [0.79607843137254897 0.82352941176470584 0.93725490196078431];
smiData.Solid(2).opacity = 1;
smiData.Solid(2).ID = "Dummy_Motor_V3*:*J3 Motor";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(3).mass = 0.21533834042522604;  % kg
smiData.Solid(3).CoM = [0.51847838939084334 0 0];  % mm
smiData.Solid(3).MoI = [52.094881665187735 1626.1106450133645 1626.3628058607308];  % kg*mm^2
smiData.Solid(3).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(3).color = [0.89803921568627454 0.91764705882352937 0.92941176470588238];
smiData.Solid(3).opacity = 1;
smiData.Solid(3).ID = "Link 3_V3*:*Default<As Machined>";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(4).mass = 1.3745054617181209;  % kg
smiData.Solid(4).CoM = [0 12.676685374079444 0];  % mm
smiData.Solid(4).MoI = [5889.6522952289051 7432.070303833877 5889.6522952289024];  % kg*mm^2
smiData.Solid(4).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(4).color = [0.89803921568627454 0.91764705882352937 0.92941176470588238];
smiData.Solid(4).opacity = 1;
smiData.Solid(4).ID = "Link 1_V3*:*Default<As Machined>";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(5).mass = 0.23512439651881373;  % kg
smiData.Solid(5).CoM = [0.62937836678884185 0 0];  % mm
smiData.Solid(5).MoI = [56.950032006263129 2121.1807145181324 2121.7618036744184];  % kg*mm^2
smiData.Solid(5).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(5).color = [0.89803921568627454 0.91764705882352937 0.92941176470588238];
smiData.Solid(5).opacity = 1;
smiData.Solid(5).ID = "Link 2_V3*:*Default<As Machined>";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(6).mass = 0.5;  % kg
smiData.Solid(6).CoM = [0 25.282926190320257 0];  % mm
smiData.Solid(6).MoI = [201.10962532007608 187.3643534285153 201.10962532007608];  % kg*mm^2
smiData.Solid(6).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(6).color = [0.79607843137254897 0.82352941176470584 0.93725490196078431];
smiData.Solid(6).opacity = 1;
smiData.Solid(6).ID = "Dummy_Motor_V3*:*J1_J2 Motor";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(7).mass = 0.029388478345740016;  % kg
smiData.Solid(7).CoM = [0 11.15062131723051 0];  % mm
smiData.Solid(7).MoI = [9.8818301333553933 10.389849312881505 7.1157874574180147];  % kg*mm^2
smiData.Solid(7).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(7).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(7).opacity = 1;
smiData.Solid(7).ID = "Shoulder_Pivot_V3*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(8).mass = 0.40000000000000002;  % kg
smiData.Solid(8).CoM = [0 0 30.000000000000007];  % mm
smiData.Solid(8).MoI = [107.95977011494277 410.71839080459785 359.59770114942546];  % kg*mm^2
smiData.Solid(8).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(8).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(8).opacity = 1;
smiData.Solid(8).ID = "Dummy_Gripper_V3*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(9).mass = 0.25;  % kg
smiData.Solid(9).CoM = [0 0 0];  % mm
smiData.Solid(9).MoI = [37.5 37.5 37.5];  % kg*mm^2
smiData.Solid(9).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(9).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(9).opacity = 1;
smiData.Solid(9).ID = "Payload_V3*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(10).mass = 0.050291558558444888;  % kg
smiData.Solid(10).CoM = [0.16444594078276964 0 0];  % mm
smiData.Solid(10).MoI = [12.165399704501171 26.506821734163399 26.455355784357682];  % kg*mm^2
smiData.Solid(10).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(10).color = [0.89803921568627454 0.91764705882352937 0.92941176470588238];
smiData.Solid(10).opacity = 1;
smiData.Solid(10).ID = "Link 4_V3*:*Default<As Machined>";


%============= Joint =============%
%X Revolute Primitive (Rx) %Y Revolute Primitive (Ry) %Z Revolute Primitive (Rz)
%X Prismatic Primitive (Px) %Y Prismatic Primitive (Py) %Z Prismatic Primitive (Pz) %Spherical Primitive (S)
%Constant Velocity Primitive (CV) %Lead Screw Primitive (LS)
%Position Target (Pos)

%Initialize the CylindricalJoint structure array by filling in null values.
smiData.CylindricalJoint(3).Rz.Pos = 0.0;
smiData.CylindricalJoint(3).Pz.Pos = 0.0;
smiData.CylindricalJoint(3).ID = "";

smiData.CylindricalJoint(1).Rz.Pos = 133.58082201741033;  % deg
smiData.CylindricalJoint(1).Pz.Pos = 0;  % mm
smiData.CylindricalJoint(1).ID = "[Shoulder_Pivot_V3-1:-:Dummy_Motor_V3-1]";

smiData.CylindricalJoint(2).Rz.Pos = -59.109245489359161;  % deg
smiData.CylindricalJoint(2).Pz.Pos = 0;  % mm
smiData.CylindricalJoint(2).ID = "[Dummy_Motor_V3-3:-:Link 3_V3-1]";

smiData.CylindricalJoint(3).Rz.Pos = -36.25499311109705;  % deg
smiData.CylindricalJoint(3).Pz.Pos = 0;  % mm
smiData.CylindricalJoint(3).ID = "[Dummy_Motor_V3-4:-:Link 1_V3-1]";


%Initialize the PlanarJoint structure array by filling in null values.
smiData.PlanarJoint(3).Rz.Pos = 0.0;
smiData.PlanarJoint(3).Px.Pos = 0.0;
smiData.PlanarJoint(3).Py.Pos = 0.0;
smiData.PlanarJoint(3).ID = "";

%This joint has been chosen as a cut joint. Simscape Multibody treats cut joints as algebraic constraints to solve closed kinematic loops. The imported model does not use the state target data for this joint.
smiData.PlanarJoint(1).Rz.Pos = 87.349458442054782;  % deg
smiData.PlanarJoint(1).Px.Pos = 0;  % mm
smiData.PlanarJoint(1).Py.Pos = 0;  % mm
smiData.PlanarJoint(1).ID = "[Link 2_V3-1:-:Dummy_Motor_V3-1]";

%This joint has been chosen as a cut joint. Simscape Multibody treats cut joints as algebraic constraints to solve closed kinematic loops. The imported model does not use the state target data for this joint.
smiData.PlanarJoint(2).Rz.Pos = 94.109245489356823;  % deg
smiData.PlanarJoint(2).Px.Pos = 0;  % mm
smiData.PlanarJoint(2).Py.Pos = 0;  % mm
smiData.PlanarJoint(2).ID = "[Link 2_V3-1:-:Dummy_Motor_V3-3]";

%This joint has been chosen as a cut joint. Simscape Multibody treats cut joints as algebraic constraints to solve closed kinematic loops. The imported model does not use the state target data for this joint.
smiData.PlanarJoint(3).Rz.Pos = -62.7893034669586;  % deg
smiData.PlanarJoint(3).Px.Pos = 0;  % mm
smiData.PlanarJoint(3).Py.Pos = 0;  % mm
smiData.PlanarJoint(3).ID = "[Shoulder_Pivot_V3-1:-:Dummy_Motor_V3-4]";


%Initialize the RevoluteJoint structure array by filling in null values.
smiData.RevoluteJoint(1).Rz.Pos = 0.0;
smiData.RevoluteJoint(1).ID = "";

smiData.RevoluteJoint(1).Rz.Pos = -83.435406214313645;  % deg
smiData.RevoluteJoint(1).ID = "[Link 3_V3-1:-:Dummy_Motor_V3-2]";

