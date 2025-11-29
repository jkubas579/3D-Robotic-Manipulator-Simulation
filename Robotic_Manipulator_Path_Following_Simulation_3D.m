%==========================================================================
% Group:      Group #15 
% Course:     EMEE 4602 Introduction To Robotics
% Assignment: Final Project Code
% File:       Robotic_Manipulator_Path_Following_Simulation_3D
%==========================================================================

%==========================================================================
% File Description:
%==========================================================================
% This file has the purpose of generating a robotic simulation of a 3D
% robotic manipulator that constists of constant length and mass links that
% are connected by a spherical shoulder joint and an additional elbow
% joint. To help control this manipulator in 3D space, we choose a desired
% elbow and end effector trajectories and calcaulte the necessary angle
% trajcetories using an inverse kinematic model based on this manipulator.
% This trajectory is then plotted on our robotic manipulator simulation
% figure.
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
Run_3D_Robotic_Manipulator_Path_Following_Simulation()
%==========================================================================

%==========================================================================
% Main Function Logic
%==========================================================================
% Run main function logic to generate and control 3D robotic simulator
function Run_3D_Robotic_Manipulator_Path_Following_Simulation()
% Before starting, first need to suppress compuation warnings
warning("off", "all");

% Set some robotic confugration constants
linkLengths = [1, 1];
shoudlerCoordinates = [0 0 0];
startingElbowCoordinates = [linkLengths(1) 0 0];
startingEndEffectorCoordinates = [(linkLengths(1) + linkLengths(2)) 0 0]; 
initialJointConfiguraitons = [0, 0, 0, 0];

% Set some parameters that will store final elbow and end effector position
% locations
finalElbowCoordinates = [cos(pi/4) -sin(pi/4) sin(pi/4)];
finalEndEffectorCoordinates = [(cos(pi/4) + 1) -sin(pi/4) sin(pi/4)];

% Set some parameters to take into account the number of time steps the
% manipulator will move
moveTime = 2;% time to move
numberOfSteps = 50; %number of points 
timeArray = linspace(0, moveTime, numberOfSteps); %time array

% Create variables to hold our joint coordinates
elbowCoordinateMatrix = zeros(numberOfSteps, 3);
endEffectorCoordinateMatrix = zeros(numberOfSteps, 3);

% Create variables to hold joint information
jointAngleMatrix = zeros(numberOfSteps, 4);
jointConfigurations = initialJointConfiguraitons;

% Set some parameters that we will use to help create our simulation image
simulationFigure = figure(Name="3D Robotic Manipulator Simulation",NumberTitle="off");
simulationAxes = axes("Parent", simulationFigure);
shading interp;
grid on;
hold on;
view(145, 25)

% Generate the robotic and inverse kinematic models that will be used for
% testing and simualting
robotSimulation = generateRoboticManipulator();
iverseKinematicModel = inverseKinematics("RigidBodyTree", robotSimulation);

% Set initial configuration of robotic manipulator
updateRobotConfiguration()

% Pause the program for five seconds
pause(2);

% Set print statement to let user know that we have begun to calculate
% joint angles based on inverse kinematic model
fprintf('Beginning Inverse Kinematic Joint Calculation : %d Stpes\n', numberOfSteps);

% Create a loop that goes through each time step and calculates the
% cooresponding joint angles
for step = 1:numberOfSteps
    % Print statement that tells user what calculation step we are on
    fprintf('Inverse Kinematic Joint Calcualtion : [%d/%d]\n', step, numberOfSteps);

    % Calculate xyz positions based on time step for elbow joint
    elbowPositionX = startingElbowCoordinates(1) + ((finalElbowCoordinates(1) - startingElbowCoordinates(1)) * (timeArray(step) / moveTime));
    elbowPositionY = startingElbowCoordinates(2) + ((finalElbowCoordinates(2) - startingElbowCoordinates(2)) * (timeArray(step) / moveTime));
    elbowPositionZ = startingElbowCoordinates(3) + ((finalElbowCoordinates(3) - startingElbowCoordinates(3)) * (timeArray(step) / moveTime));

    % Store elbow coorindates within vector
    elbowCoordinateMatrix(step, :) = [elbowPositionX elbowPositionY elbowPositionZ];

    % Calculate xyz positions based on time step for end effector
    endEffectorPositionX = startingEndEffectorCoordinates(1) + ((finalEndEffectorCoordinates(1) - startingEndEffectorCoordinates(1)) * (timeArray(step) / moveTime));
    endEffectorPositionY = startingEndEffectorCoordinates(2) + ((finalEndEffectorCoordinates(2) - startingEndEffectorCoordinates(2)) * (timeArray(step) / moveTime));
    endEffectorPositionZ = startingEndEffectorCoordinates(3) + ((finalEndEffectorCoordinates(3) - startingEndEffectorCoordinates(3)) * (timeArray(step) / moveTime));

    % Store elbow coorindates within vector
    endEffectorCoordinateMatrix(step, :) = [endEffectorPositionX endEffectorPositionY endEffectorPositionZ];

    % Go through and calculate each of the joint solutions for each of
    % these time steps
    jointAngleMatrix(step, :) = calculateJointAngles(shoudlerCoordinates, elbowCoordinateMatrix(step, :), endEffectorCoordinateMatrix(step, :));
end

fprintf('\nBeginning Manipulator Adjustment Process : %d Stpes\n', numberOfSteps);

% Create a loop that updates current joint configurations with one at given
% time step and then update manipulator based on these new joint values
for step = 1:numberOfSteps
    % Print statement that tells user what configuration display step we
    % are on
    fprintf('Manipulator Configuration Display : [%d/%d]\n', step, numberOfSteps);

    % Set joint angles for this specified time step and update
    % configuration that is being displayed
    jointConfigurations = jointAngleMatrix(step, :);
    updateRobotConfiguration()
    pause(0.005)
end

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

% Function that will perform inverse kinematics and return solved joint
% angles for wanted shoulder, elbow, and end effector positions
function jointAngles = calculateJointAngles(shoulderCoordinates, elbowCoordinates, endEffectorCoordinates)
% Generate some vectors that will be used during these calculations
zUnitVector = [0 0 1];
upperArmVector = elbowCoordinates - shoulderCoordinates;
foreArmVector = endEffectorCoordinates - elbowCoordinates;

% Generate the x axis vector that will point out of the end effector
endEffectorVectorX = foreArmVector;
endEffectorVectorXMagnitued = norm(endEffectorVectorX);
endEffectorVectorXNormalized = endEffectorVectorX / endEffectorVectorXMagnitued;

% Generate the z axis vector that will be perpindicular to the robotic
% manipulator's plane
endEffectorVectorZ = cross(upperArmVector, foreArmVector);
endEffectorVectorZMagnitued = norm(endEffectorVectorZ);

%  Given the case where the x axis of the end effector and of the
%  elbow joint are parallel, the cross product of these two vectors will be
%  0. In this case, we need to choose a different vector to complete our
%  frame creation. When this happens we will use the global unit z axis
if endEffectorVectorZMagnitued < 1e-6
    endEffectorVectorZ = zUnitVector;
    endEffectorVectorZMagnitued = norm(endEffectorVectorZ);
end

% Complete generating the final versions of the z and y axes for the end
% effector
endEffectorVectorZNormalized = endEffectorVectorZ / endEffectorVectorZMagnitued;
endEffectorVectorYNormalized = cross(endEffectorVectorZ, endEffectorVectorX);

% We will use these axes to generate a rotation matrix and then a
% transformation matrix to then be passed to our inverse kinematic solver
% as a target position and orientation
rotationMatrix = [endEffectorVectorXNormalized' endEffectorVectorYNormalized' endEffectorVectorZNormalized'];
transformationMatrix = tform(se3(rotationMatrix, endEffectorCoordinates));

% Set some additional inverse kinematic parameters and input them into
% inverse kinematic model
poseWeights = [1 1 1 1 1 1];
endEffectorName = robotSimulation.BodyNames{end};
[calcaultedJointAngles, solutionInformation] = iverseKinematicModel(endEffectorName, transformationMatrix, poseWeights, jointConfigurations);

% With solved inverse kinematic model, return joint angles found as
% solution to this manipulator step
jointAngles = calcaultedJointAngles;
end

% Function that generates sphere based on specified configuraitons
function updateJointSphere(sphereRadius, jointCoordinates)
% Store inital spherical values for joint sphere
[jointSphereX, jointSphereY, jointSphereZ] = sphere();

% Update these values to reflect given radius and joint coorindate values
jointSphereX = (sphereRadius * jointSphereX) + jointCoordinates(1);
jointSphereY = (sphereRadius * jointSphereY) + jointCoordinates(2);
jointSphereZ = (sphereRadius * jointSphereZ) + jointCoordinates(3);

% Create our blue color matrix to shade in our sphere
sphereDataDimensions = size(jointSphereX);
blueColorMatrix = zeros(sphereDataDimensions(1), sphereDataDimensions(2), 3);
blueColorMatrix(:, :, 3) = ones(sphereDataDimensions);

% Plot the sphere in our manipulator graph
surf(jointSphereX, jointSphereY, jointSphereZ, blueColorMatrix, ...
     "EdgeColor","none", ...
     "Parent", simulationAxes)
end

% Function that updates the robotic manipulator's configuration
function updateRobotConfiguration()
% Given that we are using hold above, we need to first do a clear of the
% graph
cla;

% Create object that will allow use to update robot configuration
robotConfiguration = homeConfiguration(robotSimulation);

% Store joint configurations into robot configuration object
robotConfiguration(1) = jointConfigurations(1);
robotConfiguration(2) = jointConfigurations(2);
robotConfiguration(3) = jointConfigurations(3);
robotConfiguration(4) = jointConfigurations(4);

% Show new robot manipulator configuration
show(robotSimulation, robotConfiguration, "Parent", simulationAxes);

% With above solution, use it to get the transformation matrices for our
% applicable joints
elbowTransformationMatrix = getTransform(robotSimulation, robotConfiguration, "Elbow_Body");
endEffectorTransformationMatrix = getTransform(robotSimulation, robotConfiguration, "End_Effector_Body"); 

% With these matrices, pull out the position coordinates to use down below
elbowCoordinates = elbowTransformationMatrix(1:3, 4);
endEffectorCoordinates = endEffectorTransformationMatrix(1:3, 4);

% Set some constant parameters for our spheres and lines
sphereRadius = 0.1;
linkLineWidth = 4;

% Create or update our joint spheres
updateJointSphere(sphereRadius, shoudlerCoordinates);
updateJointSphere(sphereRadius, elbowCoordinates);
updateJointSphere(sphereRadius, endEffectorCoordinates);

% Generate the link lines that will connect our joint spheres
plot3([shoudlerCoordinates(1) elbowCoordinates(1) endEffectorCoordinates(1)], ...
      [shoudlerCoordinates(2) elbowCoordinates(2) endEffectorCoordinates(2)], ...
      [shoudlerCoordinates(3) elbowCoordinates(3) endEffectorCoordinates(3)], ...
      "LineWidth", linkLineWidth, "Color", "red", "LineStyle", "-");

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