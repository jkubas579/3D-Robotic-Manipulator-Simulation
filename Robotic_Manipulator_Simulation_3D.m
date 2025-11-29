%==========================================================================
% Group:      Group #15 
% Course:     EMEE 4602 Introduction To Robotics
% Assignment: Final Project Code
% File:       Robotic_Manipulator_Simulation_3D
%==========================================================================

%==========================================================================
% File Description:
%==========================================================================
% This file has the purpose of generating a robotic simulation of a 3D
% robotic manipulator that constists of constant length and mass links that
% are connected by a spherical shoulder joint and an additional elbow
% joint. To help control this manipulator in 3D space, there are four
% independent sliders that control the angles of each of these joints. This
% is to help prove the initial application and range of this type of
% manipulator.
%==========================================================================

%==========================================================================
% Variable Clearing
%==========================================================================
clc; clear
%==========================================================================

%==========================================================================
% Main Function Call
%==========================================================================
% Calling of the main functionality of this script
Run_3D_Robotic_Manipulator_Simulation()
%==========================================================================

%==========================================================================
% Main Function Logic
%==========================================================================
% Run main function logic to generate and control 3D robotic simulator
function Run_3D_Robotic_Manipulator_Simulation()
% Set some robotic confugration constants
linkLengths = [1, 1];
initialConfiguraitons = [0, 0, 0, 0];
jointConfigurations = initialConfiguraitons;

% Set some parameters that we will use to help create our simulation image
simulationFigure = figure(Name="3D Robotic Manipulator Simulation",NumberTitle="off");
simulationAxes = axes("Parent", simulationFigure, "Position", [0.1 0.35 0.8 0.65]);

% Generate the robotic model that will be used for testing and simualting
robotSimulation = generateRoboticManipulator();

% Set initial configuration of robotic manipulator
updateRobotConfiguration()

% Create shoulder roll adjustment slider so that we can adjust shoulder
% roll angle
shoulderRollText = uicontrol("Parent", simulationFigure, ...
                             "Style", "text", ...
                             "Units", "normalized", ...
                             "FontSize", 13, ...
                             "Position", [0.005 0.202 0.09 0.035], ...
                             "String", "Shoulder Roll");
shoulderRollValue = uicontrol("Parent", simulationFigure, ...
                              "Style", "text", ...
                              "Units", "normalized", ...
                              "FontSize", 13, ...
                              "Position", [0.905 0.205 0.09 0.03], ...
                              "BackgroundColor", "#545955", ...
                              "String", "0");
shoulderRollSlider = uicontrol("Parent", simulationFigure, ...
                               "Style", "slider", ...
                               "Units", "normalized", ...
                               "Position", [0.1 0.20 0.8 0.04], ...
                               "Min", -pi, ...
                               "Max", pi/2, ...
                               "Value", jointConfigurations(1), ...
                               "Callback", @(src, event) updateJointConfiguration("Shoulder_Roll", src.Value));

% Create shoulder pitch adjustment slider so that we can adjust shoulder
% pitch angle
shoulderPitchText = uicontrol("Parent", simulationFigure, ...
                              "Style", "text", ...
                              "Units", "normalized", ...
                              "FontSize", 13, ...
                              "Position", [0.005 0.152 0.09 0.035], ...
                              "String", "Shoulder Pitch");
shoulderPitchValue = uicontrol("Parent", simulationFigure, ...
                               "Style", "text", ...
                               "Units", "normalized", ...
                               "FontSize", 13, ...
                               "Position", [0.905 0.155 0.09 0.03], ...
                               "BackgroundColor", "#545955", ...
                               "String", "0");
shoulderPitchSlider = uicontrol("Parent", simulationFigure, ...
                                "Style", "slider", ...
                                "Units", "normalized", ...
                                "Position", [0.1 0.15 0.8 0.04], ...
                                "Min", -pi, ...
                                "Max", pi, ...
                                "Value", jointConfigurations(2), ...
                                "Callback", @(src, event) updateJointConfiguration("Shoulder_Pitch", src.Value));


% Create shoulder yaw adjustment slider so that we can adjust shoulder yaw
% angle
shoulderYawText = uicontrol("Parent", simulationFigure, ...
                            "Style", "text", ...
                            "Units", "normalized", ...
                            "FontSize", 13, ...
                            "Position", [0.005 0.102 0.09 0.035], ...
                            "String", "Shoulder Yaw");
shoulderYawValue = uicontrol("Parent", simulationFigure, ...
                             "Style", "text", ...
                             "Units", "normalized", ...
                             "FontSize", 13, ...
                             "Position", [0.905 0.105 0.09 0.03], ...
                             "BackgroundColor", "#545955", ...
                             "String", "0");
shoulderYawSlider = uicontrol("Parent", simulationFigure, ...
                              "Style", "slider", ...
                              "Units", "normalized", ...
                              "Position", [0.1 0.10 0.8 0.04], ...
                              "Min", -pi, ...
                              "Max", pi/2, ...
                              "Value", jointConfigurations(3), ...
                              "Callback", @(src, event) updateJointConfiguration("Shoulder_Yaw", src.Value));

% Create elbow adjustment slider so that we can adjust elbow angle
elbowlText = uicontrol("Parent", simulationFigure, ...
                       "Style", "text", ...
                       "Units", "normalized", ...
                       "FontSize", 13, ...
                        "Position", [0.005 0.052 0.09 0.035], ...
                       "String", "Elbow");
elbowValue = uicontrol("Parent", simulationFigure, ...
                       "Style", "text", ...
                       "Units", "normalized", ...
                       "FontSize", 13, ...
                       "Position", [0.905 0.055 0.09 0.03], ...
                       "BackgroundColor", "#545955", ...
                       "String", "0");
elbowSlider = uicontrol("Parent", simulationFigure, ...
                        "Style", "slider", ...
                        "Units", "normalized", ...
                        "Position", [0.1 0.05 0.8 0.04], ...
                        "Min", 0, ...
                        "Max", pi, ...
                        "Value", jointConfigurations(4), ...
                        "Callback", @(src, event) updateJointConfiguration("Elbow", src.Value));

% Create reset button to restore initial robot configuration
resetButton = uicontrol("Parent", simulationFigure, ...
                        "Style", "pushbutton", ...
                        "Units", "normalized", ...
                        "FontSize", 13, ...
                        "Position", [0.905 0.25 0.09 0.04], ...
                        "BackgroundColor", "#545955", ...
                        "String", "Reset", ...
                        "Callback", @(src, event) resetJointConfiguration());

%==========================================================================
% Miscellaneous Nested Functions
%==========================================================================
% Function that generates our initial robotic manipulator chain
function roboticManipulator = generateRoboticManipulator()
% Create the initial robotic manipulator tree
roboticManipulator = rigidBodyTree("MaxNumBodies", 7, "DataFormat", "row");

% Create varaible to hold our base name
fixedBaseName = roboticManipulator.BaseName;

% Create variables to hold our variable body and joint names
shoulderRollBodyName   = "Shoulder_Roll_Body";
shoulderPitchBodyName  = "Shoulder_Pitch_Body";
shoulderYawBodyName    = "Shoulder_Yaw_Body";
elbowBodyName          = "Elbow_Body";
shoulderRollJointName  = "Shoulder_Roll_Joint";
shoulderPitchJointName = "Shoulder_Pitch_Joint";
shoulderYawJointName   = "Shoulder_Yaw_Joint";
elbowJointName         = "Elbow_Joint";

% Create variables to hold our fixed body and joint names
upperArmBodyName     = "Upper_Arm_Body";
foreArmBodyName      = "Fore_Arm_Body";
endEffectorBodyName  = "End_Effector_Body";
upperArmJointName    = "Upper_Arm_Joint";
foreArmJointName     = "Fore_Arm_Joint";
endEffectorJointName = "End_Effector_Joint";

% Create and add shoulder roll joint to robotic model
shoulderRollBody = rigidBody(shoulderRollBodyName);
shoulderRollJoint = rigidBodyJoint(shoulderRollJointName, "revolute");
shoulderRollJoint.JointAxis = [1 0 0];
setFixedTransform(shoulderRollJoint, eye(4))
shoulderRollBody.Joint = shoulderRollJoint;
addBody(roboticManipulator, shoulderRollBody, fixedBaseName)

% Create and add shoulder pitch joint to robotic model
shoulderPitchBody = rigidBody(shoulderPitchBodyName);
shoulderPitchJoint = rigidBodyJoint(shoulderPitchJointName, "revolute");
shoulderPitchJoint.JointAxis = [0 1 0];
setFixedTransform(shoulderPitchJoint, eye(4))
shoulderPitchBody.Joint = shoulderPitchJoint;
addBody(roboticManipulator, shoulderPitchBody, shoulderRollBodyName)

% Create and add shoulder yaw joint to robotic model
shoulderYawBody = rigidBody(shoulderYawBodyName);
shoulderYawJoint = rigidBodyJoint(shoulderYawJointName, "revolute");
shoulderYawJoint.JointAxis = [0 0 1];
setFixedTransform(shoulderYawJoint, eye(4))
shoulderYawBody.Joint = shoulderYawJoint;
addBody(roboticManipulator, shoulderYawBody, shoulderPitchBodyName)

% Create and add link that is connected to spherical shoulder joint to
% robotic model
upperArmBody = rigidBody(upperArmBodyName);
upperArmJoint = rigidBodyJoint(upperArmJointName, "fixed");
setFixedTransform(upperArmJoint, trvec2tform([linkLengths(1) 0 0]))
upperArmBody.Joint = upperArmJoint;
addBody(roboticManipulator, upperArmBody, shoulderYawBodyName)

% Create and add elbow joint to robotic model
elbowBody = rigidBody(elbowBodyName);
elbowJoint = rigidBodyJoint(elbowJointName, "revolute");
elbowJoint.JointAxis = [0 0 1];
setFixedTransform(elbowJoint, eye(4))
elbowBody.Joint = elbowJoint;
addBody(roboticManipulator, elbowBody, upperArmBodyName)

% Create and add link that is connected to elbow to robotic model
foreArmBody = rigidBody(foreArmBodyName);
foreArmJoint = rigidBodyJoint(foreArmJointName, "fixed");
setFixedTransform(foreArmJoint, trvec2tform([linkLengths(2) 0 0]))
foreArmBody.Joint = foreArmJoint;
addBody(roboticManipulator, foreArmBody, elbowBodyName)

% Create and add end effector to robotic model
endEffectorBody = rigidBody(endEffectorBodyName);
endEffectorJoint = rigidBodyJoint(endEffectorJointName, "fixed");
setFixedTransform(endEffectorJoint, eye(4))
endEffectorBody.Joint = endEffectorJoint;
addBody(roboticManipulator, endEffectorBody, foreArmBodyName)
end

% Function that updates specified joint configuration
function updateJointConfiguration(jointName, jointValue)
% Check for joint name being changed and update that value
if(jointName == "Shoulder_Roll")
    jointConfigurations(1) = jointValue;
    shoulderRollValue.String = num2str(jointValue);
elseif(jointName == "Shoulder_Pitch")
    jointConfigurations(2) = jointValue;
    shoulderPitchValue.String = num2str(jointValue);
elseif(jointName == "Shoulder_Yaw")
    jointConfigurations(3) = jointValue;
    shoulderYawValue.String = num2str(jointValue);
elseif(jointName == "Elbow")
    jointConfigurations(4) = jointValue;
    elbowValue.String = num2str(jointValue);
end

% Call update robot configuration function to get new robot model
updateRobotConfiguration();
end

% Function that resets joint configurations back to inital state
function resetJointConfiguration()
% Restore initial configurations for robot
jointConfigurations = initialConfiguraitons;
updateRobotConfiguration();

% Restore initial configurations for value text
shoulderRollValue.String = num2str(jointConfigurations(1));
shoulderPitchValue.String = num2str(jointConfigurations(2));
shoulderYawValue.String = num2str(jointConfigurations(3));
elbowValue.String = num2str(jointConfigurations(4));

% Restore initial configurations for sliders

shoulderRollSlider.Value = jointConfigurations(1);
shoulderPitchSlider.Value = jointConfigurations(2);
shoulderYawSlider.Value = jointConfigurations(3);
elbowSlider.Value = jointConfigurations(4);
end

% Function that updates the robotic manipulator's configuration
function updateRobotConfiguration() 
% Create object that will allow use to update robot configuration
startinConfiguration = homeConfiguration(robotSimulation);

% Store joint configurations into robot configuration object
startinConfiguration(1) = jointConfigurations(1);
startinConfiguration(2) = jointConfigurations(2);
startinConfiguration(3) = jointConfigurations(3);
startinConfiguration(4) = jointConfigurations(4);

% Show new robot manipulator configuration
show(robotSimulation, startinConfiguration, "Parent", simulationAxes);

% Calcualte axis limits from link lengths
axisLimits = linkLengths(1) + linkLengths(2) + 0.5;

% Set axis limits for manipulator graph
xlim([-axisLimits axisLimits])
ylim([-axisLimits axisLimits])
zlim([-axisLimits axisLimits])
end
%==========================================================================
end
%==========================================================================