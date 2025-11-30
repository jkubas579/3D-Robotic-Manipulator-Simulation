%==========================================================================
% Group:      Group #15 
% Course:     EMEE 4602 Introduction To Robotics
% Assignment: Final Project Code
% File:       Robotic_Manipulator_Coordinate_Sphere_3D
%==========================================================================

%==========================================================================
% File Description:
%==========================================================================
% This file has the purpose of generating a general coordinate sphere that
% is the size of our known radius for our manipulator (can change if
% needed). In this sphere are several evenly spaced coordinate values that
% represent where the manipulator is able to reach. To select a coordiate
% and get its cooresponding x, y, and z infromation, the user will need to
% zoom into the sphere and then select these points. Once this is done,
% this data can then be used in the dynamics script to help generate
% trajectories for the manipulator that is being tested.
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
Run_3D_Robotic_Manipulator_Coordinate_Sphere()
%==========================================================================

%==========================================================================
% Main Function Logic
%==========================================================================
% Run main function logic to generate coordinate sphere
function Run_3D_Robotic_Manipulator_Coordinate_Sphere()
% Set some constant parameters for our general coordinate sphere
sphereRadius = 2;
coorindateSpacing = 0.5;
coordinateRange = (-sphereRadius):coorindateSpacing:sphereRadius;

% Set some parameters that we will use to help create our sphere image
sphereFigure = figure(Name="3D Robotic Manipulator Coordinate Sphere",NumberTitle="off");
sphereAxes = axes("Parent", sphereFigure);
xlabel("X");
ylabel("Y");
zlabel("Z");
grid on;
hold on;
axis equal;
view(145, 25)

% Store inital spherical values for joint sphere
[coordinateSphereX, coordinateSphereY, coordinateSphereZ] = sphere(100);

% Update these values to reflect given radius and joint coorindate values
coordinateSphereX = sphereRadius * coordinateSphereX;
coordinateSphereY = sphereRadius * coordinateSphereY;
coordinateSphereZ = sphereRadius * coordinateSphereZ;

% Plot the sphere in our manipulator graph
coorindateSphre = surf(coordinateSphereX, coordinateSphereY, coordinateSphereZ, ...
                       "FaceAlpha", 0.05, ...
                       "EdgeAlpha", 0.05, ...
                       "FaceColor", "#545955", ...
                       "Parent", sphereAxes);
coorindateSphre.HitTest = "off";

% Create numerous points ranging wihtin general sphere radius
[xCoordinates, yCoordinates, zCoordinates] = ndgrid(coordinateRange, coordinateRange, coordinateRange);

% Flatten each of these coorindates into matrices
xCoordinates = xCoordinates(:);
yCoordinates = yCoordinates(:);
zCoordinates = zCoordinates(:);

% Distance of points from origin
pointDistance = sqrt((xCoordinates.^2) + (yCoordinates.^2) + (zCoordinates.^2));

% Extract elements on the end of the sphere because these are not usable
% values
xCoordinates = xCoordinates(pointDistance < sphereRadius);
yCoordinates = yCoordinates(pointDistance < sphereRadius);
zCoordinates = zCoordinates(pointDistance < sphereRadius);

% Then plot all of these points onto the sphere image
scatter3(xCoordinates, yCoordinates, zCoordinates, "filled");

% Then we need to provide a way to display these data points if user is
% interested
dataCursorModeObject = datacursormode(sphereFigure);
dataCursorModeObject.Enable = "on";
dataCursorModeObject.SnapToDataVertex = "on";
dataCursorModeObject.DisplayStyle = "datatip";
end