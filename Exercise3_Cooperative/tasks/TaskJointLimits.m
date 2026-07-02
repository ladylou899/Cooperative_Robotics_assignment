classdef TaskJointLimits < Task
    properties
        q_min   % Vector of 7 minimum limits for one arm
        q_max   % Vector of 7 maximum limits for one arm
        gain = 0.2;
        buffer = 0.1; % Activation buffer in radians 
    end
    
    methods
        function obj = TaskJointLimits(robot_ID, task_name)
            obj.ID = robot_ID;
            obj.task_name = task_name;
        end

        function updateReference(obj, robot_system)
            % Select the correct arm based on ID 
            if strcmp(obj.ID, 'L')
                q_curr = robot_system.left_arm.q;
                robot  = robot_system.left_arm;
            else
                q_curr = robot_system.right_arm.q;
                robot  = robot_system.right_arm;
            end
            
            % Compute the "push back" toward the safe joint center
            q_center = (robot.jlmin + robot.jlmax) / 2;
            ref_vel = obj.gain * (q_center - q_curr); 
            
            % Map 7x1 reference velocity to the 14x1 task reference space
            obj.xdotbar = zeros(7, 1);
            obj.xdotbar(1:7) = ref_vel;

        end
        
        function updateJacobian(obj, robot_system)

                obj.J = [eye(7)];
        end
        
        function updateActivation(obj, robot_system)
            % Activation is only calculated for the 7 joints of the specified arm
            act_arm = zeros(7, 1);
            
            % Select the correct arm based on ID 
            if strcmp(obj.ID, 'L')
                q_curr = robot_system.left_arm.q;
                robot  = robot_system.left_arm;
            else
                q_curr = robot_system.right_arm.q;
                robot  = robot_system.right_arm;
            end

            for i = 1:7
                % Smooth activation using Bell-Shaped functions 
                a_min = DecreasingBellShapedFunction(robot.jlmin(i), robot.jlmin(i) + obj.buffer, 0, 1, q_curr(i));
                a_max = IncreasingBellShapedFunction(robot.jlmax(i) - obj.buffer, robot.jlmax(i), 0, 1, q_curr(i));
                act_arm(i) = max(a_min, a_max);
            end

            obj.A = diag(act_arm); 
        end
    end
end