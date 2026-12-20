%% UR10 parcel sorting | Run this whole file in MATLAB Online
% No toolbox or other input file needed. Set saveFiles=false for screen only.
% The first blue pick was sampled at 15.60 s in Parcel Sorting.ttt.
% The working copy converted the vision image buffer to a string before reading pixels.
clc; format short g
saveFiles = true;
if saveFiles
    folder = tempname(pwd); % Separate output for every run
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
disp('a = link length, alpha = twist, d = link offset, theta = q + angular offset.')
disp('At zero pose the long links are approximately vertical. Dimensions in metres:')
disp('d1 = 0.128000 - 0.019000 = 0.109000')
disp('a2 = 0.740098 - 0.128000 = 0.612098')
disp('a3 = 1.312300 - 0.740098 = 0.572202')

%% 2. Forward kinematics | six recorded angles to sensor pose
q = [1.7692311579362; 0.0051630665938425; -1.8971999568275;
     0.32111202598147; 1.5707964203411; -0.02777465238923]; % radians
thetaDeg = rad2deg(q)+DH(:,4);
joint = (1:6)';
disp(array2table([joint DH rad2deg(q) thetaDeg], ...
    'VariableNames',{'Joint','a_m','alpha_deg','d_m','Offset_deg','q_deg','theta_deg'}))
disp('2. Forward kinematics at the first blue parcel pick (15.60 s)')
disp('Ai = RotZ(theta) * TransZ(d) * TransX(a) * RotX(alpha)')
disp('c = cos(theta), s = sin(theta), C = cos(alpha), S = sin(alpha)')
disp('     [ c  -s*C   s*S   a*c ]')
disp('Ai = [ s   c*C  -c*S   a*s ]')
disp('     [ 0    S     C     d  ]')
disp('     [ 0    0     0     1  ]')
fprintf('Joint 1: theta = %.6f + 90 = %.6f deg\n',rad2deg(q(1)),thetaDeg(1))
fprintf('A1(1,3) = sin(theta1) * sin(alpha1) = %.6f * (-1) = %.6f\n', ...
    sind(thetaDeg(1)),-sind(thetaDeg(1)))
[T,points,Aall,base,tool] = forwardPose(q,DH);
for i = 1:6
    fprintf('\nA%d   theta = %.6f deg, alpha = %.0f deg\n',i,thetaDeg(i),DH(i,2))
    showMatrix(Aall(:,:,i))
end
disp('World to base (m)'); showMatrix(base)
disp('Connection to suction sensor (m)'); showMatrix(tool)
disp('T = base * A1 * A2 * A3 * A4 * A5 * A6 * tool')
showMatrix(T)
disp('T(1:3,1:3) gives rotation. T(1:3,4) gives world X, Y, Z in metres.')
disp('Graph points from the last column of each cumulative transform')
frames = ["Base";"DH 1";"DH 2";"DH 3";"DH 4";"DH 5";"DH 6";"Sensor"];
disp(table(frames,points(1,:)',points(2,:)',points(3,:)', ...
    'VariableNames',{'Frame','X_m','Y_m','Z_m'}))
assert(norm(points(:,8)-T(1:3,4))<1e-10)

%% 3. Inverse kinematics | measured sensor pose to six joint angles
% The suction sensor and the pad are different points. Use the sensor throughout.
target = [ 0.224212726 -0.974540129 -0.000436899 -0.425592722
          -0.974540213 -0.224212777  0.000070012 -0.256545092
          -0.000166188  0.000410078 -0.999999902  0.398063362
           0            0            0            1];
guess = deg2rad([100;0;-105;20;90;0]); % nearby starting pose
disp('3. Recorded CoppeliaSim target including orientation and position (m)')
showMatrix(target)
disp('Damped least squares: e = model minus target, with rotation weighted by 0.2 m.')
disp('Solve (J^T J + 0.00001 I) delta = -J^T e, then q_next = q + delta.')
disp('The starting guess is chosen manually. Other valid joint solutions may exist.')
[solution,updates] = inversePose(guess,target,DH);
fit = forwardPose(solution,DH);
fprintf('IK updates: %d. Sensor position residual: %.8f mm\n', ...
    updates,1000*norm(fit(1:3,4)-target(1:3,4)))
disp(array2table([joint rad2deg(guess) rad2deg(q) rad2deg(solution) rad2deg(solution-q)], ...
    'VariableNames',{'Joint','Guess_deg','Recorded_deg','IK_deg','IKminusRecorded_deg'}))
disp('One numerical IK solution for the recorded sensor target')
fprintf('Calculated angles (deg): '); fprintf(' %.3f',rad2deg(solution)); fprintf('\n')

%% 4. Compare the FK prediction with the measured sensor position
xyz = 1000*T(1:3,4); recorded = 1000*target(1:3,4);
disp('4. Compare FK at the recorded angles with CoppeliaSim. Both use the sensor.')
disp('3D difference = sqrt(dx^2 + dy^2 + dz^2). This checks model agreement at one pose.')
disp(table(["X";"Y";"Z"],xyz,recorded,abs(xyz-recorded), ...
    'VariableNames',{'Axis','MATLAB_mm','CoppeliaSim_mm','AbsError_mm'}))
fprintf('3D position difference: %.3f mm\n',norm(xyz-recorded))

%% 5. Recorded suction pad height minima near pick and place
% Times estimate transfers only. They exclude the return to the conveyor.
pick = [15.60 29.35 42.90]; place = [21.95 35.25 49.15];
transfer = place-pick;
disp('5. Estimated pick-to-place times from the simulation')
disp(table(["Blue 1";"Blue 2";"Red 3"],["Intercity";"Intercity";"Local"], ...
    pick',place',transfer','VariableNames',{'Parcel','Destination','Pick_s','Place_s','Transfer_s'}))
disp('Transfer = place - pick. Pad height minima estimate these times, excluding return and waiting.')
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
function showMatrix(M)
M(abs(M)<0.5e-6)=0; % Round only the displayed copy.
fprintf('  %11.6f %11.6f %11.6f %11.6f\n',M.')
end

function [T,P,Aall,base,tool] = forwardPose(q,DH)
% World-aligned base on joint 1 axis, then six standard DH transforms.
T = eye(4); T(1:3,4) = [-1.100;-0.225;0.019];
base = T; Aall = zeros(4,4,6); P = zeros(3,8); P(:,1) = T(1:3,4);
for i = 1:6
    a = DH(i,1); alpha = deg2rad(DH(i,2)); d = DH(i,3);
    theta = q(i)+deg2rad(DH(i,4));
    c = cos(theta); s = sin(theta); C = cos(alpha); S = sin(alpha);
    A = [c -s*C  s*S a*c
         s  c*C -c*S a*s
         0  S    C   d
         0  0    0   1];
    Aall(:,:,i) = A;
    T = T*A;
    P(:,i+1) = T(1:3,4);
end
% Fixed transform from the UR10 connection to the suction sensor.
tool = [0 -1 0 0.000184044;1 0 0 -0.000068592;0 0 1 0.075835085;0 0 0 1];
T = T*tool; P(:,8) = T(1:3,4);
end

function [q,updates] = inversePose(q,target,DH)
% Damped least squares. Estimate how each joint changes the pose, then
% adjust the six angles together to reduce the position and rotation error.
h = 1e-6;
for updates = 0:60
    e = poseError(q,target,DH);
    if norm(e)<1e-8, return; end
    if updates==60, break; end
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

