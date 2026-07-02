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
end_time = 35;

% Initialize Franka Emika Panda Model
model = load("panda.mat");

%Simulation Setup
real_robot = false;

%Initiliaze panda_arm() Class
arm1=panda_arm(model,eye(4));
wRb2=rotation(0,0,pi);
wob2=[1.06;-0.01;0];
wTb2 =[wRb2 wob2;0 0 0 1];
arm2=panda_arm(model,wTb2);

%arm2.q(7)=arm2.q(7)-pi/2; only to speed things up 

%Initialize Bimanual Simulator Class
bm_sim=bimanual_sim(dt,arm1,arm2,end_time);

%Define Object Shape and origin Frame
obj_length = 0.10;
w_obj_pos = [0.5 0 0.59]';
w_obj_ori = rotation(0,0,0);

% Define Grasp Orientations for check
R_goal_L = rotation(pi,-pi/6,0);
R_goal_R = rotation(pi,pi/6,0);         % nominal right grasp
%R_goal_R = rotation(pi,pi/6,0.9);      % STRESS: extra tool-roll to preload right q7 toward its limit

%Set goal frames for left and right arm
arm1.setGoal(w_obj_pos,w_obj_ori,w_obj_pos-[obj_length/2 ; 0 ;0], R_goal_L);
arm2.setGoal(w_obj_pos,w_obj_ori,w_obj_pos+[obj_length/2; 0 ;0], R_goal_R);

%Define Object goal frame
wTog=[rotation(0,0,0) [0.65; -0.35; 0.28]; 0 0 0 1]; % normal goal
%wTog=[rotation(0,0,0) [0.3; -0.6; 0.12]; 0 0 0 1]; % stress test: low + far reach
w_obj_goal_pos=wTog(1:3,4);
arm1.set_obj_goal(wTog)
arm2.set_obj_goal(wTog)
x_dot_object=zeros(6,1);

%Define Tasks
left_tool_task=tool_task("L","LT");
right_tool_task=tool_task("R","RT");
joint_limits_task=TaskJointLimits("joint_limits",bm_sim);
left_tool_altitude_task=TaskEEAltitude("L","left_tool_altitude");
right_tool_altitude_task=TaskEEAltitude("R","right_tool_altitude");
constraint_task=BimanualRigidConstraintTask(); 

% --- ACTION DEFINITIONS ---
go_to_grasp={joint_limits_task,left_tool_altitude_task,right_tool_altitude_task,left_tool_task,right_tool_task};
move_to_goal={constraint_task,joint_limits_task,left_tool_altitude_task,right_tool_altitude_task,left_tool_task};
% Final Phase: Deactivate manipulation, keep safety active
stop_motion={left_tool_altitude_task,right_tool_altitude_task};

%Load Action Manager Class
unified_list_of_tasks={constraint_task,joint_limits_task,left_tool_altitude_task,right_tool_altitude_task,left_tool_task,right_tool_task};

actionManager = ActionManager();
actionManager.setUnifiedTaskList(unified_list_of_tasks);
actionManager.addAction("move_to_grasp",go_to_grasp);
actionManager.addAction("move_to_goal",move_to_goal);
actionManager.addAction("stop_motion",stop_motion);

actionManager.setCurrentAction("move_to_grasp")

robot_udp=UDP_interface(real_robot);
logger=SimulationLogger(ceil(end_time/dt)+1,bm_sim,actionManager);

% --- Main simulation Loop ---
for t = 0:dt:end_time
    [ql,qr] = robot_udp.udp_receive(t);
    if real_robot == true 
        bm_sim.left_arm.q = ql;
        bm_sim.right_arm.q = qr;
    end
    
    bm_sim.update_full_kinematics();

    % Get current action name to check state
    current_state = char(actionManager.action_names{actionManager.currentAction});
    
    % --- Transition A: move_to_grasp -> move_to_goal ---
    if strcmp(current_state, "move_to_grasp")
        % 1. Position Error check
        errL_p = norm(bm_sim.left_arm.wTt(1:3,4) - (w_obj_pos - [0.06; 0; 0]));
        errR_p = norm(bm_sim.right_arm.wTt(1:3,4) - (w_obj_pos + [0.06; 0; 0]));
        
        % 2. Orientation Error check (Angle difference in radians)
        errL_o = acos(max(-1, min(1, (trace(bm_sim.left_arm.wTt(1:3,1:3)' * R_goal_L) - 1) / 2)));
        errR_o = acos(max(-1, min(1, (trace(bm_sim.right_arm.wTt(1:3,1:3)' * R_goal_R) - 1) / 2)));
        
        % Transition threshold: 2cm position and approx 3 deg (0.04 rad) orientation
        if (errL_p < 0.01 && errR_p < 0.01 && errL_o < 0.04 && errR_o < 0.04)

            current_obj_pos = (bm_sim.left_arm.wTt(1:3,4) + bm_sim.right_arm.wTt(1:3,4)) / 2; 
            K_obj = 0.25; 
            x_dot_object(4:6)= K_obj * (w_obj_goal_pos - current_obj_pos); % Cartesian error  


            actionManager.setCurrentAction("move_to_goal");
            logger.addEvent(t, 'Coop Start');
            
            % Update Tool Tasks to move towards the object goal position wTog
            arm1.setGoal(arm1.wTog(1:3,4), arm1.wTog(1:3,1:3), arm1.wTog(1:3,4)-obj_length/2, R_goal_L);
            fprintf('Grasp achieved at t=%.2f. Starting cooperative move.\n', t);
        end
    end

    % --- Transition B: move_to_goal -> stop_motion ---
    if strcmp(current_state, "move_to_goal")
        current_obj_pos = (bm_sim.left_arm.wTt(1:3,4) + bm_sim.right_arm.wTt(1:3,4)) / 2; 
        K_obj = 0.25; 
        x_dot_object(4:6)= K_obj * (w_obj_goal_pos - current_obj_pos); % Cartesian error  
        obj_err = norm(bm_sim.left_arm.wTt(1:3,4) - (wTog(1:3,4) - [obj_length/2; 0; 0])); 
        
        if (obj_err < 0.02)
            actionManager.setCurrentAction("stop_motion");
            logger.addEvent(t, 'Stop');
            fprintf('Goal reached at t=%.2f. Entering safety stop.\n', t);
        end
    end

    [q_dot] = actionManager.computeICAT(bm_sim);
   
    bm_sim.sim(q_dot);
    robot_udp.send(t, bm_sim)
    logger.update(bm_sim.time, bm_sim.loopCounter,x_dot_object)
    SlowdownToRealtime(dt);
end

% Logging plots
action=1; tasks=[1,2];
logger.plotAll(action,tasks);



end
