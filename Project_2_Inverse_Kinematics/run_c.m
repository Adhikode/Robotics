%% Boilerplace stuff
clc
clear all
close all

%% Define robot geometry stuff
% Robot parameters
L1=0.089;
L2 = 0.425;
L3=0.392;
L4 = 0.095;
L5 = 0.082;
L6 = 0.020;

% Starting positions
M0E = [eye(3),[L5+L6;0;L1+L2+L3+L4];[0,0,0,1]];
M05 = [eye(3),[L5;0;L1+L2+L3+L4];[0,0,0,1]];
M04 = [eye(3),[0;0;L1+L2+L3+L4];[0,0,0,1]];
M03 = [eye(3),[0;0;L1+L2+L3];[0,0,0,1]];
M02 = [eye(3),[0;0;L1+L2];[0,0,0,1]];
M01 = [eye(3),[0;0;L1];[0,0,0,1]];
 
% Find the body-frame twists. I personally find it most intuitive to split
% these into two separate varables, but maybe that won't be the case for
% you. Do whatever makes the most sense for your understanding of the
% material
omegas = [ 0, 0, 1;
            0, 1, 0;
            0, 1, 0;
            0, 1, 0;
            0, 0, 1;
            1, 0, 0];
            

% For the body frame 
vels =  [   0,          L5+L6,  0;...
            L2+L3+L4,   0,      -(L5+L6);...
            L3+L4,      0,      -(L5+L6);...
            L4,         0,      -(L5+L6);...
            0,          L5+L6,  0;...
            0,          0,      0];
        
% Assemble Body twists
B_list = [];
for ii = 1:6
    B_list = [B_list, [omegas(ii,:)';vels(ii,:)']];
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Set the target
R = [   0, -1, 0;...
        1,  0, 0;...
        0,  0, 1];
p = [0;0;0.5];
Tdesired = [R,p;0, 0, 0, 1];

% Run IK to get the angles for the desired location
thetalist = InverseKinematics(B_list, M0E,Tdesired);

%Validating IK
T_check = ForwardKinematics(M0E, B_list, thetalist);
disp('Target pose (Tdesired):');
disp(Tdesired);
disp('Pose from FK at solution (T_check):');
disp(T_check);

T_err = invertT(T_check) * Tdesired;
disp('Error transform:');            
disp(T_err);
fprintf('Pose error magnitude: %e\n', norm(logm(T_err), 'fro'));

% Single function to draw the robot that also does the FK calculations
% inside
figure; clf; grid on; axis equal; view(3);
configureWindow();   % if this is part of your setup
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, thetalist);

%Setting up an unreachable target
Rmax = L2 + L3 + L4 + L5 + L6;

p_bad = [0; 0; (L1 + Rmax + 0.5)];
R_bad = eye(3);
T_bad = [R_bad, p_bad; 0 0 0 1];

theta_bad = InverseKinematics(B_list, M0E, T_bad);
T_bad_check = ForwardKinematics(M0E, B_list, theta_bad);

T_err_bad = invertT(T_bad_check) * T_bad;
se3_bad   = logm(T_err_bad);
eR = norm([se3_bad(3,2); se3_bad(1,3); se3_bad(2,1)]);
eV = norm(se3_bad(1:3,4));
fprintf('Unreachable test: eR=%.3e  eV=%.3e\n', eR, eV);

% Visualization 
figure(99); clf; hold on; grid on; axis equal; view(3);
drawRobot(M0E, M05, M04, M03, M02, M01, B_list, theta_bad);
drawCsys3D(T_bad, 0.1);  % target frame
scatter3(p_bad(1), p_bad(2), p_bad(3), 120, 'r', 'filled');
text(p_bad(1), p_bad(2), p_bad(3), ' Target', 'Color','r','FontSize',10);
title('Best-effort pose for unreachable target');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Write code here for the animation. Reference the code provided in
% previous assignments

% Movement between two points
R_start = eye(3);
p_start = [0.2; 0.1; 1.0];
T_start = [R_start, p_start; 0 0 0 1];

R_goal  = [0 -1 0; 1 0 0; 0 0 1];  % 90 deg about z
p_goal  = [0.3; -0.2; 1.0];
T_goal  = [R_goal, p_goal; 0 0 0 1];

N = 100;
T_rel = invertT(T_start) * T_goal;
[STheta, ~] = TToTwist(T_rel);   

T_list = cell(N+1,1);
for k = 0:N
    s = k / N;
    T_list{k+1} = T_start * twist2T(STheta, s);
end
theta_snapshots = cell(3,1);
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ---------- March through waypoints with IK (3-input only) ----------
figure(2); clf; grid on; axis equal; view(3);
if exist('configureWindow','file'), configureWindow(); end
for k = 1:(N+1)
    cla;
    theta_sol = InverseKinematics(B_list, M0E, T_list{k});  % 3-arg IK
    drawRobot(M0E, M05, M04, M03, M02, M01, B_list, theta_sol);
    title(sprintf('Iterations %d/%d', k-1, N));
    drawnow;
    if k==1, theta_snapshots{1} = theta_sol; end
    if k==round(N/2), theta_snapshots{2} = theta_sol; end
    if k==N+1, theta_snapshots{3} = theta_sol; end
end

figure(10); clf; grid on; view(3); hold on;
drawRobot(M0E,M05,M04,M03,M02,M01,B_list,theta_snapshots{1});
drawCsys3D(T_list{1}, 0.1);
title('Home Pose ');

figure(11); clf; grid on; view(3); hold on;
drawRobot(M0E,M05,M04,M03,M02,M01,B_list,theta_snapshots{2});
drawCsys3D(T_list{round(N/2)}, 0.1);
title('Check Pose ');

figure(12); clf; grid on; view(3); hold on;
drawRobot(M0E,M05,M04,M03,M02,M01,B_list,theta_snapshots{3});
drawCsys3D(T_list{end}, 0.1);
title('End Pose');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% ---------- Extra Credit: Warm-start IK to fix elbow flipping ----------
theta_snapshots_warm = cell(3,1);
figure(3); clf; grid on; axis equal; view(3);
if exist('configureWindow','file'), configureWindow(); end

theta_prev = zeros(size(B_list,2),1);   % starting guess

for k = 1:(N+1)
    cla;
    theta_sol = InverseKinematics(B_list, M0E, T_list{k}, theta_prev); % warm start
    theta_prev = theta_sol;
    
    drawRobot(M0E, M05, M04, M03, M02, M01, B_list, theta_sol);
    title(sprintf('Warm-start IK %d/%d', k-1, N));
    drawnow;

    if k==1, theta_snapshots_warm{1} = theta_sol; end
    if k==round(N/2), theta_snapshots_warm{2} = theta_sol; end
    if k==N+1, theta_snapshots_warm{3} = theta_sol; end
end

figure(13); clf; grid on; view(3); hold on;
drawRobot(M0E,M05,M04,M03,M02,M01,B_list,theta_snapshots_warm{1});
drawCsys3D(T_list{1}, 0.1);
title('Home Pose');

figure(14); clf; grid on; view(3); hold on;
drawRobot(M0E,M05,M04,M03,M02,M01,B_list,theta_snapshots_warm{2});
drawCsys3D(T_list{round(N/2)}, 0.1);
title('Check Pose');

figure(15); clf; grid on; view(3); hold on;
drawRobot(M0E,M05,M04,M03,M02,M01,B_list,theta_snapshots_warm{3});
drawCsys3D(T_list{end}, 0.1);
title('End Pose');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ---------- Extra Credit: Joint Velocities ----------
theta_traj = zeros(N+1, size(B_list,2));
theta_prev = zeros(size(B_list,2),1);

for k = 1:(N+1)
    theta_sol = InverseKinematics(B_list, M0E, T_list{k}, theta_prev);
    theta_traj(k,:) = theta_sol(:).';
    theta_prev = theta_sol;
end

% Define timing
Tf = 5;                       
t  = linspace(0, Tf, N+1);     
dt = t(2) - t(1);             
n  = size(theta_traj,2);       

% Numerical differentiation for joint velocities
dtheta_traj = zeros(N+1, n);
for k = 2:N
    dtheta_traj(k,:) = (theta_traj(k+1,:) - theta_traj(k-1,:)) / (2*dt);
end
dtheta_traj(1,:)   = (theta_traj(2,:) - theta_traj(1,:)) / dt;
dtheta_traj(end,:) = (theta_traj(end,:) - theta_traj(end-1,:)) / dt;

figure; clf; hold on; grid on;
for i = 1:n
    plot(t, dtheta_traj(:,i), 'LineWidth', 1.8);
end
xlabel('Time [s]');
ylabel('Joint velocity [rad/s]');
title('Joint Velocities vs Time for Waypoint-to-Waypoint Motion');
legend(arrayfun(@(i) sprintf('\\dot{\\theta}_{%d}',i), 1:n, 'UniformOutput', false), ...
       'Location','best');
