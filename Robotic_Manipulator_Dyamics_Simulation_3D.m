%==========================================================================
% Group:      Group #15 
% Course:     EMEE 4602 Introduction To Robotics
% Assignment: Final Project Code
% File:       Robotic_Manipulator_Dynamics_Simulation_3D
%==========================================================================

%==========================================================================
% File Description:
%==========================================================================
% This file has the purpose of generating a robotic simulation of a 3D
% robotic manipulator that constists of constant length and mass links that
% are connected by a spherical shoulder joint and an additional elbow
% joint. This manipulator is controlled through the use of robotic
% dynamics. This is to simulate the robots motion under both a gravity
% force and a constanat downward force on its end effector. After the end
% effector goal location is choosen and used with the inverse kinematic
% model, these values are iteratively put througt the dyamics equations to
% eventually get to this final position. This again is shown on our robotic
% image.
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
Run_3D_Robotic_Manipulator_Dynamics_Simulation()
%==========================================================================

%==========================================================================
% Main Function Logic
%==========================================================================
% Run main function logic to generate and control 3D robotic simulator
function Run_3D_Robotic_Manipulator_Dynamics_Simulation()
% Before starting, first need to suppress compuation warnings
warning("off", "all");

% Set some parameters to take into account the number of time steps the
% manipulator will move
moveTime = 2;
numberOfSteps = 200;
timeArray = linspace(0, moveTime, numberOfSteps);

% Set some robotic configuration parameters
linkLengths = [1 1];
linkMasses = [1 1];
linkCenterOfMasses = [(linkLengths(1) / 2) (linkLengths(2) / 2)];
linkInertiases = [((1/3) * linkMasses(1) * (linkLengths(1)^2)) ((1/3) * linkMasses(2) * (linkLengths(2)^2))];

% Set some starting coordinate parameters for our shoulder and end effector 
% joints (will remain constant)
shoudlerCoordinates = [0 0 0];
initialEndEffectorCoordinates = [(linkLengths(1) + linkLengths(2)) 0 0];

% Arm Circle Trajectory
armCircleCoordinateMatrix = [ 1.0   -1.5   0.0;
                              0.5   -1.5   0.5;
                              0.0   -1.5   1.0;
                             -0.5   -1.5   0.5;
                             -1.0   -1.5   0.0;
                             -0.5   -1.5  -0.5;
                              0.0   -1.5  -1.0;
                              0.5   -1.5  -0.5;
                              1.0   -1.5   0.0
                              1.0   -1.5   0.0
                              0.5   -1.5   0.5
                              0.0   -1.5   1.0
                             -0.5   -1.5   0.5
                             -1.0   -1.5   0.0
                             -0.5   -1.5  -0.5
                              0.0   -1.5  -1.0
                              0.5   -1.5  -0.5
                              1.0   -1.5   0.0];

% Across Body Trajectory
accrossBodyCoordinateMatrix = [0.5   1.5  0.0;
                               0.5   1.0  0.0;
                               0.5   0.0  0.0;
                               0.5  -1.0  0.0;
                               0.0  -1.9  0.0;
                               0.5  -1.0  0.0;
                               0.5   0.0  0.0;
                               0.5   1.0  0.0;
                               0.5   1.5  0.0;
                               0.5   1.5  0.0;
                               0.5   1.0  0.0;
                               0.5   0.0  0.0;
                               0.5  -1.0  0.0;
                               0.0  -1.9  0.0;
                               0.5  -1.0  0.0;
                               0.5   0.0  0.0;
                               0.5   1.0  0.0;
                               0.5   1.5  0.0];

% Arm Raise Trajectory
armRaiseCoordinateMatrix = [1.5  -0.5   0.0;
                            1.0  -0.5   1.0;
                            0.5  -0.5   1.5;
                            1.0  -0.5   1.0;
                            1.5  -0.5   0.0;
                            1.0  -0.5  -1.0;
                            1.5  -0.5   0.0;
                            1.0  -0.5   1.0;
                            0.5  -0.5   1.5;
                            1.0  -0.5   1.0;
                            1.5  -0.5   0.0;
                            1.0  -0.5  -1.0;
                            1.5  -0.5   0.0];

% Create variable to hold joint coordinate end points for end effector
endEffectorCoordinateMatrix = armCircleCoordinateMatrix;

% Create a matrix that will store all of the position reached by the end
% effector
desiredEndEffectorCoordinateMatrix = zeros(size(endEffectorCoordinateMatrix, 1) * numberOfSteps, 3);
actualEndEffectorCoordinateMatrix = zeros(size(endEffectorCoordinateMatrix, 1) * numberOfSteps, 3);

% Set some inital joint state variables
initialJointConfiguraitons = [0 0 0 0];
initialJointVelocities = [0 0 0 0];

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
updateRobotConfiguration(initialJointConfiguraitons)

% Pause the program for two seconds to generate robotic image
pause(2);

% Set a print statement to let user know that we are starting to update the
% joint configuration image
fprintf('\nBeginning Manipulator Adjustment Process\n');

% Create outer loop that goes through each end effector coordinate goal
for coorindates = 1:size(endEffectorCoordinateMatrix, 1)
% Have additional print statement to print out what tracking stage we are
% on
fprintf('\nAdjustment Process Stage #%d : %d Stpes\n', coorindates, numberOfSteps);

% Store starting end effector coordinates for this iteration
startingEndEffectorCoordinates = zeros(1, 3);
if (coorindates == 1)
    startingEndEffectorCoordinates = initialEndEffectorCoordinates;
else
    startingEndEffectorCoordinates = endEffectorCoordinateMatrix((coorindates - 1), :);
end

% Store final end effector coorindates for this iteration
finalEndEffectorCoordinates = endEffectorCoordinateMatrix(coorindates, :);

% With inverse model made above, generate desired joint angles based on
% final end effector location
poseWeights = [1 1 1 5 5 5];
endEffectorName = robotSimulation.BodyNames{end};
transformationMatrix = trvec2tform(finalEndEffectorCoordinates);
desiredJointConfiguraitons = iverseKinematicModel(endEffectorName, transformationMatrix, poseWeights, initialJointConfiguraitons);

% Generate the gains that will be used in our controller
[Kp, Ki, Kd] = generateJointGains(initialJointConfiguraitons);

% Perform an additional scaling of these gains
Kp = Kp * 10;
Kd = Kd * 10;
Ki = Ki * 10;

% Set vectors that will be used during the integration of our acceleration
% and velocity calculations
calculatedJointAngles = initialJointConfiguraitons;
calcaultedJointVelocities = initialJointVelocities;

% Set some varaibles to hold previous joint error information
previousJointConfiguraitonError = zeros(1, 4);
previousjointConfiguraitonErrorIntegral = zeros(1, 4);

% Run for loop to update our joint configuration based on manipualtor
% dynamics
for step = 1:numberOfSteps
    % Print statement that tells user what configuration display step we
    % are on
    fprintf('Manipulator Configuration Display : [%d/%d]\n', step, numberOfSteps);

    % Update configuration that is being displayed
    updateRobotConfiguration(calculatedJointAngles);

    % Generate components of robotic manipuator's dynamic equations
    robotMassMatrix = massMatrix(robotSimulation, calculatedJointAngles);
    robotCoriolisMatrix = velocityProduct(robotSimulation, calculatedJointAngles, calcaultedJointVelocities);
    robotGravityVector =  gravityTorque(robotSimulation, calculatedJointAngles);
    robotJacobianMatrix = geometricJacobian(robotSimulation, calculatedJointAngles, "End_Effector_Body");
    robotForceVector = [0 0 0 0 0 5];

    % Calculate joint error and its corresponding integral and derivative
    % values
    jointConfiguraitonError = desiredJointConfiguraitons - calculatedJointAngles;
    jointConfiguraitonErrorDerivative = (jointConfiguraitonError - previousJointConfiguraitonError) / (moveTime / numberOfSteps);
    jointConfiguraitonErrorIntegral = max(min(previousjointConfiguraitonErrorIntegral + (jointConfiguraitonError * (moveTime / numberOfSteps)), 2), -2);

    % Generate a vector for our torque controller
    robotTorqueVector = (Kp .* jointConfiguraitonError) + (Ki .* jointConfiguraitonErrorIntegral) + (Kd .* jointConfiguraitonErrorDerivative) + robotGravityVector + (robotJacobianMatrix' * robotForceVector')';

    % Use above elements to help calculate for our joint acceleraitons,
    % velocities, and angle values
    calculatedJointAccelerations = (robotMassMatrix^-1) * ((-robotCoriolisMatrix') - robotGravityVector' - (robotJacobianMatrix' * robotForceVector') + robotTorqueVector');
    calcaultedJointVelocities = calcaultedJointVelocities + (calculatedJointAccelerations' * (moveTime / numberOfSteps));
    calculatedJointAngles = calculatedJointAngles + (calcaultedJointVelocities * (moveTime / numberOfSteps));

    % Store current end effector location to use for plotting later
    endEffectorTransofrmationMatrix = getTransform(robotSimulation, calculatedJointAngles, "End_Effector_Body");
    actualEndEffectorCoordinateMatrix(((coorindates - 1) * numberOfSteps) + step, :) = endEffectorTransofrmationMatrix(1:3, 4)';

    % Calculate what current end effector position should be
    endEffectorPositionX = startingEndEffectorCoordinates(1) + ((finalEndEffectorCoordinates(1) - startingEndEffectorCoordinates(1)) * (timeArray(step) / moveTime));
    endEffectorPositionY = startingEndEffectorCoordinates(2) + ((finalEndEffectorCoordinates(2) - startingEndEffectorCoordinates(2)) * (timeArray(step) / moveTime));
    endEffectorPositionZ = startingEndEffectorCoordinates(3) + ((finalEndEffectorCoordinates(3) - startingEndEffectorCoordinates(3)) * (timeArray(step) / moveTime));

    % Store elbow coorindates within vector
    desiredEndEffectorCoordinateMatrix(((coorindates - 1) * numberOfSteps) + step, :) = [endEffectorPositionX endEffectorPositionY endEffectorPositionZ];

    % Store previous error to use for next iteration
    previousJointConfiguraitonError = jointConfiguraitonError;
    previousjointConfiguraitonErrorIntegral = jointConfiguraitonErrorIntegral;

    % Allow for a slight pause between iterations
    pause(0.005)
end

% Store final calculated joint configurations and velocities to be used as
% first step in next iteration
initialJointConfiguraitons = calculatedJointAngles;
initialJointVelocities = calcaultedJointVelocities;
end

% With all of the tracking complete, print out all of the tracking
% statistics onto the manipulator figure
plotManipulatorTrajectories();

% Create variable to store all error values
endEffectorPercentError = zeros(1, size(endEffectorCoordinateMatrix, 1) * numberOfSteps);

% Create loop that goes through and generates error values for each step
for step = 1:(size(endEffectorCoordinateMatrix, 1) * numberOfSteps)
    % Store variables to be used during calculations
    actualEndEffectorCoordinates = actualEndEffectorCoordinateMatrix(step, :);
    desiredEndEffectorCoordinates = desiredEndEffectorCoordinateMatrix(step, :);

    % Calculate the error between our desired and calcaulted coordinates and
    % get its magnitude
    errorEndEffectorCoordinates = actualEndEffectorCoordinates - desiredEndEffectorCoordinates;
    errorEndEffectorMagnitude = sqrt((errorEndEffectorCoordinates(1)^2) + (errorEndEffectorCoordinates(2)^2) + (errorEndEffectorCoordinates(3)^2));

    % Calcualte the desired magnitude
    desiredEndEffectorMagnitude = sqrt((desiredEndEffectorCoordinates(1)^2) + (desiredEndEffectorCoordinates(2)^2) + (desiredEndEffectorCoordinates(3)^2));

    % Calculate the percent error at this particular step
    endEffectorPercentError(step) = (errorEndEffectorMagnitude / desiredEndEffectorMagnitude) * 100;
end

% Calcaulte the mean absoulte percentage error for the particular
% trajectory that is being used
meanAbsolutePercentageError = sum(endEffectorPercentError) / size(endEffectorPercentError, 2);

% Print out this average percent error value
fprintf('\nMean Absolute Percentage Error : %.2f', meanAbsolutePercentageError);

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
shoulderRollJoint.PositionLimits = [-(3*pi)/4 pi/2];
setFixedTransform(shoulderRollJoint, eye(4))
shoulderRollBody.Joint = shoulderRollJoint;
addBody(roboticManipulator, shoulderRollBody, fixedBaseName)

% Create and add shoulder pitch joint to robotic model
shoulderPitchBody = rigidBody(shoulderPitchBodyName);
shoulderPitchJoint = rigidBodyJoint(shoulderPitchJointName, "revolute");
shoulderPitchJoint.JointAxis = [0 1 0];
shoulderPitchJoint.PositionLimits = [-pi (3*pi)/4];
setFixedTransform(shoulderPitchJoint, eye(4))
shoulderPitchBody.Joint = shoulderPitchJoint;
addBody(roboticManipulator, shoulderPitchBody, shoulderRollBodyName)

% Create and add shoulder yaw joint to robotic model
shoulderYawBody = rigidBody(shoulderYawBodyName);
shoulderYawJoint = rigidBodyJoint(shoulderYawJointName, "revolute");
shoulderYawJoint.JointAxis = [0 0 1];
shoulderYawJoint.PositionLimits = [-pi pi/2];
setFixedTransform(shoulderYawJoint, eye(4))
shoulderYawBody.Joint = shoulderYawJoint;
addBody(roboticManipulator, shoulderYawBody, shoulderPitchBodyName)

% Create and add link that is connected to spherical shoulder joint to
% robotic model
upperArmBody = rigidBody(upperArmBodyName);
upperArmJoint = rigidBodyJoint(upperArmJointName, "fixed");
setFixedTransform(upperArmJoint, trvec2tform([linkLengths(1) 0 0]))
upperArmBody.Joint = upperArmJoint;
upperArmBody.Mass = linkMasses(1);
upperArmBody.CenterOfMass = [linkCenterOfMasses(1) 0 0];
upperArmBody.Inertia = [0 linkInertiases(1) linkInertiases(1) 0 0 0];
addBody(roboticManipulator, upperArmBody, shoulderYawBodyName)

% Create and add elbow joint to robotic model
elbowBody = rigidBody(elbowBodyName);
elbowJoint = rigidBodyJoint(elbowJointName, "revolute");
elbowJoint.JointAxis = [0 0 1];
elbowJoint.PositionLimits = [0 pi];
setFixedTransform(elbowJoint, eye(4))
elbowBody.Joint = elbowJoint;
addBody(roboticManipulator, elbowBody, upperArmBodyName)

% Create and add link that is connected to elbow to robotic model
foreArmBody = rigidBody(foreArmBodyName);
foreArmJoint = rigidBodyJoint(foreArmJointName, "fixed");
setFixedTransform(foreArmJoint, trvec2tform([linkLengths(2) 0 0]))
foreArmBody.Joint = foreArmJoint;
foreArmBody.Mass = linkMasses(2);
foreArmBody.CenterOfMass = [linkCenterOfMasses(2) 0 0];
foreArmBody.Inertia = [0 linkInertiases(2) linkInertiases(2) 0 0 0];
addBody(roboticManipulator, foreArmBody, elbowBodyName)

% Create and add end effector to robotic model
endEffectorBody = rigidBody(endEffectorBodyName);
endEffectorJoint = rigidBodyJoint(endEffectorJointName, "fixed");
setFixedTransform(endEffectorJoint, eye(4))
endEffectorBody.Joint = endEffectorJoint;
addBody(roboticManipulator, endEffectorBody, foreArmBodyName)

% Set the gravity properity for this manipulator
roboticManipulator.Gravity = [0 0 -9.81];
end

% Create a function that generates our controller gains
function [Kp, Ki, Kd] = generateJointGains(jointConfigurations)
% Generate the vectors that will store our joint gain values
Kp = zeros(1, 4);
Ki = zeros(1, 4);
Kd = zeros(1, 4);

% Genereate a mass matrix for our given joint configuration
robotMatrix = massMatrix(robotSimulation, jointConfigurations);
jointInertias = diag(robotMatrix);

% Create a for loop that iterates through each of our joint variables
for jointNumber = 1:4
    % Create a controller laplace variable to use below
    s = tf("s");

    % Genereate the simplied plant for our manipulator to be used for our
    % controller calculation
    manipulatorPlant = 1 / (jointInertias(jointNumber) * (s^2));
    manipulatorController = pidtune(manipulatorPlant, "PID");
    
    % Store our tuned PID gains
    Kp(jointNumber) = manipulatorController.Kp;
    Ki(jointNumber) = manipulatorController.Ki;
    Kd(jointNumber) = manipulatorController.Kd;
end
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
function updateRobotConfiguration(jointConfigurations)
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

% Function that plots both desired and true end effector trajectories
function plotManipulatorTrajectories()
% Plot the desired trajectory for the manipuator
plot3([initialEndEffectorCoordinates(1), endEffectorCoordinateMatrix(:, 1)'], ...
      [initialEndEffectorCoordinates(2), endEffectorCoordinateMatrix(:, 2)'], ...
      [initialEndEffectorCoordinates(3), endEffectorCoordinateMatrix(:, 3)'], ...
      "LineWidth", 2, "Color", "white", "LineStyle", "--");

% Plot the trajectory actually taken by the manipulator
plot3([actualEndEffectorCoordinateMatrix(:, 1)'], ...
      [actualEndEffectorCoordinateMatrix(:, 2)'], ...
      [actualEndEffectorCoordinateMatrix(:, 3)'], ...
      "LineWidth", 2, "Color", "blue", "LineStyle", "-");

% Plot a legend to tell user which  lines are which
legend("Desired Trajectory", "Actual Trajectory");
end
%==========================================================================
end
%==========================================================================