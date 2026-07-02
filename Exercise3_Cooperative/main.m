% =========================================================================
% STUDENTS:
% 1. Lidia Loubar    (ID: 5989908)
% 2. Ghomrani Amani  (ID: 6237068)
% =========================================================================

function main()
%Add path
addpath('./simulation_scripts');
addpath('./tools')
addpath('./icat')
addpath('./tasks')
clc;clear;close all;

%Simulation Parameters
dt = 0.005;
end_time = 20;

% Initialize Franka Emika Panda Model
model = load("panda.mat");

%Simulation Setup
real_robot = false;

%Initiliaze panda_arm() Class, specifying the base offset w.r.t World Frame
arm1=panda_arm(model,eye(4));

%TO DO: TRANSFORMATION MATRIX FROM WORLD FRAME TO RIGHT ARM BASE FRAME
wRb2=rotation(0,0,pi);
wob2=[1.06;-0.01;0];
wTb2 =[wRb2 wob2;0 0 0 1];
arm2=panda_arm(model,wTb2);
arm2.q(7)=arm2.q(7)-pi/2; % Because the object is super small and this helps reach the object without jamming the other robot in the begining

%Initialize Cooperative Simulator Class
coop_system=coop_sim(dt,arm1,arm2,end_time);

%Define Object Shape and origin Frame
obj_length = 0.06;
w_obj_pos = [0.5; 0; 0.59];
w_obj_ori = rotation(0,0,0);

% Define Grasp Orientations for check
R_goal_L = rotation(pi,-pi/9,0);
R_goal_R = rotation(pi,pi/9,0);         % nominal right grasp
%R_goal_R = rotation(pi,pi/9,0.9);      % STRESS: extra tool-roll to drive right q7 hard to its limit

%Set goal frames for left and right arm, based on object frame
%TO DO: Set arm goal frame based on object frame.
arm1.setGoal(w_obj_pos,w_obj_ori,w_obj_pos-[obj_length/2 ; 0 ;0], R_goal_L);
arm2.setGoal(w_obj_pos,w_obj_ori,w_obj_pos+[obj_length/2; 0 ;0], R_goal_R);

%Define Object goal frame (Cooperative Motion)
wTog=[rotation(0,0,0) [0.60; 0.40; 0.48]; 0 0 0 1];       % normal goal (used for stress-via-grasp)
%wTog=[rotation(0,0,0) [0.60; 0.40; 0.18]; 0 0 0 1];      % STRESS via low goal (altitude) - alternative
w_obj_goal_pos=wTog(1:3,4);
w_obj_goal_ori=wTog(1:3,1:3);

arm1.set_obj_goal(wTog)
arm2.set_obj_goal(wTog)

dist_to_obj_goal=999; %% initializing as any big number
errL_p = 999;
errR_p = 999;

% Orientation Error check (Angle difference in radians)
errL_o = 999;
errR_o=999;

nc_jl_L = zeros(7,1);
nc_alt_L = 0;
nc_jl_R = zeros(7,1);
nc_alt_R = 0;


current_phase = "none";
last_phase = "none";

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%TO DO: Create two action manager objects to manage the tasks of a single
%manipulator (one for the non-cooperative and one for the cooperative steps
%of the algorithm)

% 3. Task and Action Manager Initialization
% Safety Tasks (Highest Priority)

jl_L = TaskJointLimits("L", "JL_L"); % Joint limits
jl_R = TaskJointLimits("R", "JL_R");
min_alt_L = TaskEEAltitude("L", "Alt_L"); % 15cm
min_alt_R = TaskEEAltitude("R", "Alt_R");

% Operational Tasks
left_tool_task = tool_task("L", "LT");
right_tool_task = tool_task("R", "RT");

coop_task_L = track_coop_vel("L", "Coop_L");
coop_task_R = track_coop_vel("R", "Coop_R");


tasks_set_looger_left={coop_task_L,jl_L,min_alt_L,left_tool_task};
tasks_set_looger_right={coop_task_R,jl_R,min_alt_R,right_tool_task};

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%unified list of tasks for non cooperative phase for each manipulator so that we can switch
unified_hirercy_left_arm_nc={jl_L,min_alt_L,left_tool_task};   %nc stands for non cooperative
unified_hirercy_right_arm_nc={jl_R,min_alt_R,right_tool_task}; %nc stands for non cooperative

reaching_tasks_left_arm={jl_L,min_alt_L,left_tool_task};
reaching_tasks_right_arm={jl_R,min_alt_R,right_tool_task};

% Hierarchy definition
% Phase 1: Safety > Reach
action_reach_L = ActionManager();
action_reach_L.setUnifiedTaskList(unified_hirercy_left_arm_nc);
action_reach_L.addAction("left_arm_reach",reaching_tasks_left_arm);

action_reach_R = ActionManager();
action_reach_R.setUnifiedTaskList(unified_hirercy_right_arm_nc);
action_reach_R.addAction("right_arm_reach",reaching_tasks_right_arm);

%%%%%%% COOP ACTION MANAGERS & TASKS %%%%%%%
% Phase 2 and 3: Coop Velocity  (Priority 1) > Safety

%left
unified_hirercy_left_arm_coop={coop_task_L,jl_L,min_alt_L};
left_arm_moving_object_tasks={coop_task_L,jl_L,min_alt_L};
left_arm_stopping_tasks={min_alt_L};

action_coop_L = ActionManager();
action_coop_L.setUnifiedTaskList(unified_hirercy_left_arm_coop);
action_coop_L.addAction("coop_motion",left_arm_moving_object_tasks);
action_coop_L.addAction("stop",left_arm_stopping_tasks);

%right
unified_hirercy_right_arm_coop={coop_task_R,jl_R,min_alt_R};
right_arm_moving_object_tasks={coop_task_R,jl_R,min_alt_R};
right_arm_stopping_tasks={min_alt_R};

action_coop_R = ActionManager();
action_coop_R.setUnifiedTaskList(unified_hirercy_right_arm_coop);
action_coop_R.addAction("coop_motion",right_arm_moving_object_tasks);
action_coop_R.addAction("stop",right_arm_stopping_tasks);


% simulation

robot_udp = UDP_interface(real_robot);

logger_left = SimulationLogger(ceil(end_time/dt)+1, arm1,1,tasks_set_looger_left);
logger_right = SimulationLogger(ceil(end_time/dt)+1, arm2,2,tasks_set_looger_right);

% --- Main Simulation Loop ---
for t = 0:dt:end_time

    dist_between_tools=norm(coop_system.left_arm.wTt(1:3,4) - coop_system.right_arm.wTt(1:3,4));
    x_dot_star = zeros(6,1);

    [ql, qr] = robot_udp.udp_receive(t);

    if real_robot==true % Only in real setup, assign current robot configuration as initial configuration
        coop_system.left_arm.q=ql;
        coop_system.right_arm.q=qr;
    end
    coop_system.update_full_kinematics();


    if dist_to_obj_goal < 0.02 || t > 18 % PHASE 3: STOP after reaching the goal

        action_coop_R.setCurrentAction("stop");
        action_coop_L.setCurrentAction("stop");
        current_phase = "STOP";

        feasible_coop_vel=zeros(14,1);
        xt_dot_a=zeros(6,1);
        xt_dot_b=zeros(6,1);

        ql_dot = action_coop_L.computeICAT(coop_system); % Setting velocities toward zero for left arm
        qr_dot = action_coop_R.computeICAT(coop_system); % .................................. right arm

        nc_jl_L = diag(jl_L.effectiveA);
        nc_alt_L = min_alt_L.effectiveA(1,1);
        nc_jl_R = diag(jl_R.effectiveA);
        nc_alt_R = min_alt_R.effectiveA(1,1);

        %%% STARTING COOPERATIVE MOTION PHASE %%%
        % PHASE 2: MOVE OBJECT %%%% COOPERATIVELY %%%
    elseif (errL_p < 0.02 && errR_p < 0.02 && errL_o < 0.05 && errR_o < 0.05)
        % getting the center between the two tools as the new object position
        action_coop_R.setCurrentAction("coop_motion");
        action_coop_L.setCurrentAction("coop_motion");
        current_phase = "coop";

        current_obj_pos = (coop_system.left_arm.wTt(1:3,4) + coop_system.right_arm.wTt(1:3,4)) / 2;
        dist_to_obj_goal = norm(current_obj_pos- w_obj_goal_pos);

        % 1. Reference Generator: Desired motion for the object

        % I am using the same gain as in the tasktool just so I don't
        % have to make another task that I have to pass this reference vel
        % the idea is that the reference generated by the tasktool should
        % be the same as the desired object vel . and then when the TPIK solves we get a xdot
        % that each robot can do respecting the safety then we see what
        % the robot can do relative to the x_dot_star to calculate the
        % weights and compute a coop that will be used . then this
        % velocity is passed to the robots to try to track

        K_obj = 1;
        x_dot_star=zeros(6,1);
        x_dot_star(4:6)= K_obj * (w_obj_goal_pos - current_obj_pos); % Cartesian error
        x_dot_star(1:3)=Saturate(x_dot_star(1:3), 0.3);
        x_dot_star(4:6)=Saturate(x_dot_star(4:6), 0.3);

        arm1.setGoal(w_obj_goal_pos,w_obj_goal_ori,w_obj_goal_pos-[obj_length/2 ; 0 ;0], R_goal_L);
        arm2.setGoal(w_obj_goal_pos,w_obj_goal_ori,w_obj_goal_pos+[obj_length/2; 0 ;0], R_goal_R);

        % 2. Non-Cooperative Step: Solve TPIK as if independent
        ql_dot_nc = action_reach_L.computeICAT(coop_system);
        qr_dot_nc = action_reach_R.computeICAT(coop_system);

        % before they are overwritten I need to see them
        nc_jl_L = diag(jl_L.effectiveA);
        nc_alt_L = min_alt_L.effectiveA(1,1);
        nc_jl_R = diag(jl_R.effectiveA);
        nc_alt_R = min_alt_R.effectiveA(1,1);

        % 3. Evaluate Cartesian velocities
        xt_dot_a = arm1.wJt * ql_dot_nc;
        xt_dot_b = arm2.wJt * qr_dot_nc;

        % Compute individual motion space matrices (H = J * pinv(J))
        Ha = arm1.wJt * pinv(arm1.wJt);
        Hb = arm2.wJt * pinv(arm2.wJt);

        % 4. Define the constraint matrix C using the H matrices
        C = [Ha, -Hb];

        % 5. Coordination Policy: Weighted average tool frame velocity
        mu_0=0.01; % to prevent dividing by zero
        mu_a = mu_0 + norm(x_dot_star - xt_dot_a);
        mu_b = mu_0 + norm(x_dot_star - xt_dot_b);
        xt_dot_coop = (1/(mu_a + mu_b)) * (mu_a * xt_dot_a + mu_b * xt_dot_b);

        % 6. Compute the feasible cooperative velocity
        % Apply the projection (I - C#C) and the motion space diag(Ha, Hb)

        combined_xt = [xt_dot_coop; xt_dot_coop];
        Hab = blkdiag(Ha, Hb);
        feasible_coop_vel = Hab * (eye(12) - pinv(C)*C) * combined_xt; %

        % 7. Pass results to TPIK
        coop_task_L.xdotbar=feasible_coop_vel(1:6);
        coop_task_R.xdotbar=feasible_coop_vel(7:12);

        ql_dot = action_coop_L.computeICAT(coop_system);
        qr_dot = action_coop_R.computeICAT(coop_system);

    else % PHASE 1: REACH OBJECT

        feasible_coop_vel=zeros(14,1);
        current_phase = "Reach";

        % Phase Logic needed calculations
        % calculating whether or not we reached the object to switch to
        % cooperative motion

        errL_p = norm(coop_system.left_arm.wTt(1:3,4) - (w_obj_pos - [obj_length/2; 0; 0]));
        errR_p = norm(coop_system.right_arm.wTt(1:3,4) - (w_obj_pos + [obj_length/2; 0; 0]));

        % Orientation Error check (Angle difference in radians)
        % Note: trace(R_curr' * R_goal) computes cos(theta)

        errL_o = acos(max(-1, min(1, (trace(coop_system.left_arm.wTt(1:3,1:3)' * R_goal_L) - 1) / 2)));
        errR_o = acos(max(-1, min(1, (trace(coop_system.right_arm.wTt(1:3,1:3)' * R_goal_R) - 1) / 2)));

        action_reach_R.setCurrentAction("right_arm_reach");
        action_reach_L.setCurrentAction("left_arm_reach");

        ql_dot = action_reach_L.computeICAT(coop_system);
        qr_dot = action_reach_R.computeICAT(coop_system);

        % For plotting purposes
        nc_jl_L = diag(jl_L.effectiveA);
        nc_alt_L = min_alt_L.effectiveA(1,1);
        nc_jl_R = diag(jl_R.effectiveA);
        nc_alt_R = min_alt_R.effectiveA(1,1);

        xt_dot_a=arm1.wJt * ql_dot;
        xt_dot_b=arm2.wJt * qr_dot;

    end

    if ~strcmp(current_phase, last_phase)
        logger_left.addEvent(t, current_phase);
        logger_right.addEvent(t, current_phase);
        last_phase = current_phase;
    end

    % Integration and Logging
    coop_system.sim(ql_dot, qr_dot);
    robot_udp.send(t, coop_system);
    logger_left.update(coop_system.time, coop_system.loopCounter,x_dot_star,feasible_coop_vel(1:6),xt_dot_a,dist_between_tools,nc_jl_L, nc_alt_L);
    logger_right.update(coop_system.time, coop_system.loopCounter,x_dot_star,feasible_coop_vel(7:12),xt_dot_b,dist_between_tools,nc_jl_R, nc_alt_R);
    SlowdownToRealtime(dt);
end

logger_left.plotAll();
logger_right.plotAll();
end
