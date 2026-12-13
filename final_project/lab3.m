clear;
clc;
close all;

setenv("ROS_DOMAIN_ID","6")
setenv("ROS_LOCALHOST_ONLY", "1")


addpath('~/rdkdc_ws/src/rdkdc/ur5e_interface')
type = 'ur5';
ur = ur5_interface();
pause(2);

q1 = [0; -1.57; 0; -1.57; 0; 0];
q2 = [0.3; -1.2; 0.6; -1.0; 0.5; 0.2];
q3 = [0.5; -1.0; 0.8; -1.2; 0.7; 0.4];

%% FK
disp('Part A: Forward kinematics');
fwdKinToolFrame = tf_frame('base_link', 'fwdKinToolFrame', eye(4));
pause(2);
poses = [q1, q2,q3];
for i = 1:size(poses,2)
    q = poses(:,i);
    gst = urFwdKin(q, type);
    fwdKinToolFrame.move_frame('base_link', gst);
    duration = max(10, max(abs(q - reshape(ur.get_current_joints(),6,1)))/0.2);
    ur.move_joints(q, duration);
    pause(duration + 1);
    gst_ros = ur.get_current_transformation('base_link','tool0');
    disp('Computed transformation:');
    disp(gst);
    disp('ROS2 transformation:');
    disp(gst_ros);
    fprintf('FK error: %.12e\n', norm(gst-gst_ros,'fro'));
    input('Press Enter after checking the frames in RVIZ: ', 's');
end

%% Body Jacobian
disp('Part B: Body Jacobian');
q = q2;
J = urBodyJacobian(q, type);
gst = urFwdKin(q, type);
h = 1e-6;
Japprox = zeros(6,6);
for i = 1:6
    dq = zeros(6,1);
    dq(i) = h;
    dg = (urFwdKin(q+dq,type) - urFwdKin(q-dq,type))/(2*h);
    X = FINV(gst)*dg;
    W = (X(1:3,1:3)-X(1:3,1:3)')/2;
    Japprox(:,i) = [W(3,2); W(1,3); W(2,1); X(1:3,4)];
end
disp(J);
fprintf('Jacobian error: %.12e\n', norm(Japprox-J));

%% Manipulability
disp('Part C: Manipulability');
theta3 = linspace(-pi/4,pi/4,201);
measures = {'sigmamin','detjac','invcond'};
labels = {'\sigma_{min}(J)','|det(J)|','\sigma_{min}/\sigma_{max}'};
mu = zeros(3,length(theta3));
for i = 1:length(theta3)
    q = q2;
    q(3) = theta3(i);
    J = urBodyJacobian(q,type);
    for j = 1:3
        mu(j,i) = manipulability(J,measures{j});
    end
end
for j = 1:3
    figure(j);
    plot(theta3,mu(j,:),'LineWidth',2);
    xline(0,'--r',LineWidth=2);
    grid on;
    xlabel('\theta_3 (rad)','FontSize',18);
    ylabel(labels{j},'FontSize',18);
end
exportgraphics(figure(1),'manip1.png','Resolution',300);
exportgraphics(figure(2),'manip2.png','Resolution',300);
exportgraphics(figure(3),'manip3.png','Resolution',300);

%% Unnormalized twist
disp('Part D: getXi');
g = {[0 -1 0 0; 1 0 0 0; 0 0 1 0; 0 0 0 1], ...
     [0 -1 0 0.3; 1 0 0 -0.2; 0 0 1 0.5; 0 0 0 1]};
for i = 1:numel(g)
    xi = getXi(g{i});
    disp("xi: ");
    disp(xi);
    w = xi(1:3);
    v = xi(4:6);
    W = [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0];
    xi_hat = [W v; 0 0 0 0];
    disp("xi_hat: ");
    disp(xi_hat);
    fprintf('Reconstruction error: %.12e\n', norm(expm(xi_hat)-g{i},'fro'));
end

%% Resolved-rate control
disp('Part E.1: Successful convergence');
ur.move_joints(q2,10);
pause(11);
gdesired = urFwdKin(q3,type);
K = 0.5;
finalerr = urRRcontrol(gdesired,K,ur,type);
fprintf('Final positional error: %.8f cm\n',finalerr);
input('Press Enter after checking the final pose in RVIZ: ','s');

%% Singularity
disp('Part E.2: Singularity abort');
q = q2;
q(3) = 0.001;
ur.move_joints(q,10);
pause(11);
finalerr = urRRcontrol(gdesired,K,ur,type);
fprintf('Singularity test return value: %.0f\n',finalerr);
assert(finalerr == -1, 'Expected singularity abort.');