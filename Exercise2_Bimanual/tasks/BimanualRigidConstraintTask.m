classdef BimanualRigidConstraintTask < Task
    properties
        % No specific properties needed as it's a relative constraint
    end
    
    methods
        function updateReference(obj, robot_system)
            % The desired relative velocity is zero to maintain rigidity
            obj.xdotbar = zeros(6, 1); 
        end
        
        function updateJacobian(obj, robot_system)
            % J_L and J_R should be 6x7 matrices provided by the robot model 
            % We construct the 6x14 bimanual Jacobian
            obj.J = [robot_system.left_arm.wJt, -robot_system.right_arm.wJt];
        end
        
        function updateActivation(obj, robot_system)
            % This task is typically fully active once the grasp is established
            obj.A = eye(6);
        end
    end
end