classdef TaskEEAltitude < Task
    properties
        min_alt = 0.15; % Required 15 cm threshold 
        gain = 0.5;
    end
    
    methods
        function obj = TaskEEAltitude(robot_ID,taskID)
            obj.ID = robot_ID;
            obj.task_name=taskID;
        end

        function updateReference(obj, robot_system)
            % Retrieve current Z coordinate from the transformation matrices
            if(obj.ID=='L')
                robot=robot_system.left_arm;
            elseif(obj.ID=='R')
                robot=robot_system.right_arm;    
            end
            
            current_z=robot.wTt(3,4);
            % Proportional reference to drive the robot away from the table surface
            obj.xdotbar = obj.gain * (obj.min_alt - current_z);
        end
        
        function updateJacobian(obj, robot_system)
            % Extract the linear Z-component from the Jacobian because we
            % only care about moving in the vertical direction now

            if(obj.ID=='L')
                robot=robot_system.left_arm;
            elseif(obj.ID=='R')
                robot=robot_system.right_arm;    
            end

            if (obj.ID=='L')
                J_tool = robot.wJt; % Left arm 6x7 Jacobian
                obj.J = [J_tool(6,:), zeros(1,7)]; % Map to the first 7 DOFs
            else
                J_tool = robot.wJt; % Right arm 6x7 Jacobian
                obj.J = [zeros(1,7), J_tool(6,:)]; % Map to the last 7 DOFs
            end
        end
        
        function updateActivation(obj, robot_system)
            % Activation using a buffer zone (e.g., starts activating at 20cm height)
            if(obj.ID=='L')
                robot=robot_system.left_arm;
            elseif(obj.ID=='R')
                robot=robot_system.right_arm;    
            end
            

            z = robot.wTt(3,4);

            obj.A = DecreasingBellShapedFunction(obj.min_alt, obj.min_alt + 0.05, 0, 1, z);
        end
    end
end