classdef TaskJointLimits < Task
    properties
        q_min % Vector of 14 minimum limits
        q_max % Vector of 14 maximum limits
        gain = 1.5;
        buffer = 0.1; % Radians from the limit to start activating
    end
    
    methods
        function obj = TaskJointLimits(task_name, robot_system)
            % Format: [Left_Arm(1:7), Right_Arm(1:7)]

            obj.task_name=task_name;
            panda_min = robot_system.left_arm.jlmin;
            panda_max = robot_system.left_arm.jlmax;
            
            obj.q_min = [panda_min, panda_min];
            obj.q_max = [panda_max, panda_max];
        end

        function updateReference(obj, robot_system)
            q_center = (obj.q_min + obj.q_max) / 2;
            % Indices 1 to 7 for Left Arm
            obj.xdotbar(1:7, 1) = obj.gain * (q_center(1:7)' - robot_system.left_arm.q); 
            % Indices 8 to 14 for Right Arm
            obj.xdotbar(8:14, 1) = obj.gain * (q_center(8:14)' - robot_system.right_arm.q);
        end
        
        function updateJacobian(obj, robot_system)
            % The Jacobian is identity because task space = joint space
            obj.J = eye(14);
        end
        
        function updateActivation(obj, robot_system)
            act = zeros(14, 1);
            % Left Arm: joints 1-7
            for i = 1:7
                a_min = DecreasingBellShapedFunction(obj.q_min(i), obj.q_min(i) + obj.buffer, 0, 1, robot_system.left_arm.q(i));
                a_max = IncreasingBellShapedFunction(obj.q_max(i) - obj.buffer, obj.q_max(i), 0, 1, robot_system.left_arm.q(i));
                act(i) = max(a_min, a_max);

                a_min = DecreasingBellShapedFunction(obj.q_min(i+7), obj.q_min(i+7) + obj.buffer, 0, 1, robot_system.right_arm.q(i));
                a_max = IncreasingBellShapedFunction(obj.q_max(i+7) - obj.buffer, obj.q_max(i+7), 0, 1, robot_system.right_arm.q(i));
                act(i+7) = max(a_min, a_max);
            end

            obj.A = diag(act);
            %obj.A
        end

    end
end