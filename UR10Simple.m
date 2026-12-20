%% UR10 parcel sorting | Run this whole file in MATLAB Online
% No toolbox or other input file needed. Set saveFiles=false for screen only.
% The first blue pick was sampled at 15.60 s in Parcel Sorting.ttt.
% The working copy converted the vision image buffer to a string before reading pixels.
clear; clc
saveFiles = true;
if saveFiles
    folder = tempname(pwd);
    mkdir(folder)
    diary(fullfile(folder,'Results.txt'))
    stopLog = onCleanup(@() diary('off'));
end
%% 1. Standard Denavit-Hartenberg parameters
% Approximate scene geometry. Each row is [a (m), alpha (deg), d (m), offset (deg)].
% theta = recorded joint angle + offset
DH = [0        -90  0.109000   90
      0.612098   0  0         -90
      0.572202   0  0           0
      0         90  0.163891   90
      0        -90  0.115700    0
      0          0  0.084696  -90];
disp('1. UR10 standard DH parameters')
disp(array2table([(1:6)' DH],'VariableNames',{'Joint','a_m','alpha_deg','d_m','Offset_deg'}))

%% 2. Forward kinematics | six recorded angles to sensor pose
q = [1.7692311579362; 0.0051630665938425; -1.8971999568275;
     0.32111202598147; 1.5707964203411; -0.02777465238923]; % radians
[T,points] = forwardPose(q,DH);
disp('2. First blue pick at 15.60 s')
fprintf('Recorded joint angles (deg): '); fprintf(' %.3f',rad2deg(q)); fprintf('\n')
disp('Calculated world-to-sensor matrix. Last column gives position in metres.')
disp(T)

%% 3. Inverse kinematics | measured sensor pose to six joint angles
% The suction sensor and the pad are different points. Use the sensor throughout.
target = [ 0.224212726 -0.974540129 -0.000436899 -0.425592722
          -0.974540213 -0.224212777  0.000070012 -0.256545092
          -0.000166188  0.000410078 -0.999999902  0.398063362
           0            0            0            1];
guess = deg2rad([100;0;-105;20;90;0]); % nearby starting pose
solution = inversePose(guess,target,DH);
disp('3. One numerical IK solution for the recorded sensor target')
fprintf('Calculated angles (deg): '); fprintf(' %.3f',rad2deg(solution)); fprintf('\n')

%% 4. Compare the FK prediction with the measured sensor position
xyz = 1000*T(1:3,4); recorded = 1000*target(1:3,4);
disp('4. Sensor position in world coordinates')
disp(table(["X";"Y";"Z"],xyz,recorded,abs(xyz-recorded), ...
    'VariableNames',{'Axis','MATLAB_mm','CoppeliaSim_mm','AbsError_mm'}))
fprintf('3D position difference: %.3f mm\n',norm(xyz-recorded))

%% 5. Recorded suction pad height minima near pick and place
% Times estimate transfers only. They exclude the return to the conveyor.
pick = [15.60 29.35 42.90]; place = [21.95 35.25 49.15];
transfer = place-pick;
disp('5. Estimated pick-to-place times from the simulation')
fprintf('Blue 1 to Intercity: %.2f s\nBlue 2 to Intercity: %.2f s\nRed 3 to Local: %.2f s\n',transfer)
fprintf('Mean transfer time: %.2f s\n',mean(transfer))

%% 6. Joint positions from the DH model
fig = figure('Color','w','Position',[60 60 780 540]);
plot3(points(1,:),points(2,:),points(3,:),'-o','Color',[.08 .28 .49], ...
    'LineWidth',3,'MarkerFaceColor','w','MarkerSize',7); hold on
scatter3(xyz(1)/1000,xyz(2)/1000,xyz(3)/1000,90,[.85 .32 .09],'filled')
axis equal; grid on; view(32,23)
xlabel('World X (m)'); ylabel('World Y (m)'); zlabel('World Z (m)')
title('UR10 at the first blue parcel pick | 15.60 s')
legend('DH frame origins','Suction sensor','Location','best')
if saveFiles
    exportgraphics(fig,fullfile(folder,'UR10Pick.png'),'Resolution',180)
    clear stopLog
    fprintf('Saved Results.txt and UR10Pick.png in %s\n',folder)
end

%% Helper functions
function [T,P] = forwardPose(q,DH)
% World-aligned base on joint 1 axis, then six standard DH transforms.
T = eye(4); T(1:3,4) = [-1.100;-0.225;0.019];
P = zeros(3,8); P(:,1) = T(1:3,4);
for i = 1:6
    a = DH(i,1); alpha = deg2rad(DH(i,2)); d = DH(i,3);
    theta = q(i)+deg2rad(DH(i,4));
    c = cos(theta); s = sin(theta); C = cos(alpha); S = sin(alpha);
    A = [c -s*C  s*S a*c
         s  c*C -c*S a*s
         0  S    C   d
         0  0    0   1];
    T = T*A;
    P(:,i+1) = T(1:3,4);
end
% Fixed transform from the UR10 connection to the suction sensor.
T = T*[0 -1 0 0.000184044;1 0 0 -0.000068592;0 0 1 0.075835085;0 0 0 1];
P(:,8) = T(1:3,4);
end

function q = inversePose(q,target,DH)
% Damped least squares. Estimate how each joint changes the pose, then
% adjust the six angles together to reduce the position and rotation error.
h = 1e-6;
for iteration = 1:60
    e = poseError(q,target,DH);
    if norm(e)<1e-8, return; end
    J = zeros(12,6);
    for j = 1:6
        test = q; test(j) = test(j)+h;
        J(:,j) = (poseError(test,target,DH)-e)/h;
    end
    q = q - (J'*J + 1e-5*eye(6))\(J'*e);
end
error('IK did not converge. Check the target and initial guess.')
end

function e = poseError(q,target,DH)
D = forwardPose(q,DH)-target;
% Weight rotation entries by 0.2 m to balance them with position errors.
e = [D(1:3,4);0.2*reshape(D(1:3,1:3),9,1)];
end
