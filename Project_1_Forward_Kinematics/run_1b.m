%% Boilerplace stuff
clc
clear all
close all

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Part 2.1: Write the function T = twist2T(S,theta)
S = [0; 0; 1; 0; 0; 0];
theta = pi/2;
T = twist2T(S,theta);

disp('Test 1: Pure Z-axis Rotation');

% Expected Result: A 90-degree rotation matrix around the Z-axis
T_expected_rot = [[0, -1, 0, 0];
                  [1,  0, 0, 0];
                  [0,  0, 1, 0];
                  [0,  0, 0, 1]];

% Actual Result from function
T_actual_rot = twist2T(S, theta);

% Validation
disp('Expected Transformation:');
disp(T_expected_rot);
disp('Actual Transformation:');
disp(T_actual_rot);

disp('Test 2: Pure X-axis Translation');

S_tran = [0; 0; 0; 1; 0; 0]; 
theta_tran = 5; 

% Expected Result: A translation of 5 units along the X-axis
T_expected_tran = [[1, 0, 0, 5];
                    [0, 1, 0, 0];
                    [0, 0, 1, 0];
                    [0, 0, 0, 1]];

% Actual Result from function
T_actual_tran = twist2T(S_tran, theta_tran);

% Validation
disp('Expected Transformation:');
disp(T_expected_tran);
disp('Actual Transformation:');
disp(T_actual_tran);

%% Define robot geometry stuff
% Robot parameters
L1 = 0.089;
L2 = 0.425;
L3 = 0.392;
L4 = 0.095;
L5 = 0.082;
L6 = 0.020;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 2.2 Find M for all the joints as well as the omegas. You should also
% calculate the associated velocities
script_define_M

% 2.3 Find the body-frame twists.
script_define_B

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 2.4 Write the Forward Kinematics Function
% Do a few of these. How will you show the transformation matrices?
thetalist = [0,0,0,0,0,0];
T = ForwardKinematics(M0E, B_list, thetalist);

disp('Test 1: Home Position');
T_actual_1 = ForwardKinematics(M0E, B_list, thetalist);
disp('Calculated T at home:'); disp(T_actual_1);
disp('Expected T (M0E):'); disp(M0E);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 2.5 Complete the drawRobot function and show at least 6 different poses
% Single function to draw the robot that also does the FK calculations
% inside
thetalist = [0,0,0,0,0,0];
drawRobot(M0E, M05,M04,M03,M02,M01, B_list, thetalist)
configureWindow();
saveFigureAsImage('pose_1')
close all

%Rotating base by pi/2
thetalist_1 = [pi/2, 0, 0, 0, 0, 0];
figure;
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist_1);
configureWindow();
saveFigureAsImage('pose_2');
close all;

% Bending the shoulder
thetalist_2 = [0, pi/4, 0, 0, 0, 0];
figure;
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist_2);
configureWindow();
saveFigureAsImage('pose_3');
close all;

% Bending the shoulder and elbow
thetalist_3 = [0, -pi/4, -pi/3, 0, 0, 0];
figure;
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist_3);
configureWindow();
saveFigureAsImage('pose_4');
close all;

% Reaching something
thetalist_4 = [pi/2, -pi/6, pi/6, 0, -pi/4, 0];
figure;
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist_4);
configureWindow();
saveFigureAsImage('pose_5');
close all;

% pose 6
thetalist_5 = [pi/6, -pi/3, 0, 0, pi/4, 0];
figure;
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist_5);
configureWindow();
saveFigureAsImage('pose_6');
close all;

% pose 7
thetalist_6 = [pi/4, -pi/4, -pi/2, 0, 3*pi/4, 0];
figure;
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist_6);
configureWindow();
saveFigureAsImage('pose_7');
close all;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% 2.6 Have the robot move smoothly from one joint configuration to another
thetalist_1 = [0,0,0,0,0,0];
thetalist_2 = [pi/4, -pi/4, -pi/2, 0, 3*pi/4, 0];

filename = 'robot_animation.mp4';
figure;
video_init
for(tt = 0:1:100)
    t = tt/100;
    theta_for_this_time_step = thetalist_1 + t * (thetalist_2 - thetalist_1);
    cla;
    drawRobot(M0E, M05, M04, M03, M02, M01, B_list, theta_for_this_time_step);
    configureWindow();
    video_addFrame
end
video_end;
