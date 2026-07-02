classdef track_coop_vel < Task   
    % Tool position control for a single arm
    properties

    end

    methods
        function obj=track_coop_vel(robot_ID,taskID)
            obj.ID=robot_ID;
            obj.task_name=taskID;
        end
        function updateReference(obj, robot_system)

        end
        function updateJacobian(obj,robot_system)


            if(obj.ID=='L') 
                 robot=robot_system.left_arm;
            else
                 robot=robot_system.right_arm;
            end
            
            tool_jacobian=robot.wJt;
            obj.J=tool_jacobian;


            % Save the end effector velocity for plotting
            robot.xdot=tool_jacobian*robot.qdot;

        end

        function updateActivation(obj, robot_system)
            obj.A = eye(6);
        end
    end
end