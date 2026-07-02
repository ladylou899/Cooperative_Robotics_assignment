classdef ActionManager < handle
    properties
        actions = {}        % cell array of actions (each action = stack of tasks)
        action_names = {}   % cell array of names corresponding to actions
        unifiedTaskList = {} % Master priority order 
        
        currentAction = 1   % Index of active action
        previousAction = 1  % Index of previous action for transitions
        
        transitionStartTime
        transitionDuration = 1 % Seconds for alpha-blending
        
        empty={}
    end

    methods
        function obj = ActionManager()
            obj.transitionStartTime = tic;
        end

        function setUnifiedTaskList(obj, list)
            obj.unifiedTaskList = list; 
        end

        function addAction(obj, action_name, taskStack)
            obj.actions{end+1} = taskStack;
            obj.action_names{end+1} = char(action_name);
            
            if length(obj.actions) == 1
                obj.currentAction = 1;
                obj.previousAction = 1;
            end
        end

        function setCurrentAction(obj, action_name)
            % Convert input to char for exact comparison
            target = char(action_name);
            
            % Find index using exact string comparison
            idx = find(strcmp(obj.action_names, target));
            
            if ~isempty(idx)
                if obj.currentAction ~= idx % This helped me when I call in the loop setCurrentAction that the transition is not restarted each time by
                    obj.previousAction = obj.currentAction;
                    obj.currentAction = idx;
                    obj.transitionStartTime = tic; 
                    fprintf('[DEBUG] INTERNAL STATE CHANGE: Index %d (%s) is now active.\n', idx, target);
                end
            else
                % Robust error reporting
                available_actions = strjoin(cellfun(@char, obj.action_names, 'UniformOutput', false), ', ');
                error('Action "%s" not found. Available: [%s]', target, available_actions);
            end
        end

        function [ydotbar] = computeICAT(obj, coop_system)
            % 1. Calculate smooth transition progress (alpha)
            elapsed = toc(obj.transitionStartTime);
            %alpha = min(elapsed / obj.transitionDuration, 1.0);
            
            ydotbar = zeros(7, 1);
            Qp = eye(7);
            
            % Periodic Debugging
            %if mod(coop_system.loopCounter, 100) == 0
                %fprintf('[DEBUG] Time: %.2f | Active Action: %s | Alpha: %.2f\n', ...
                 %   coop_system.time, char(obj.action_names{obj.currentAction}), alpha);
            %end
            
            for i = 1:length(obj.unifiedTaskList)
                task = obj.unifiedTaskList{i};
                
                if obj.previousAction==1 && obj.currentAction==1

                    isInOld = any(cellfun(@(x) x == task, obj.empty));
                    isInNew = any(cellfun(@(x) x == task, obj.actions{obj.currentAction}));
                else
                    isInOld = any(cellfun(@(x) x == task, obj.actions{obj.previousAction}));
                    isInNew = any(cellfun(@(x) x == task, obj.actions{obj.currentAction}));
                end

                % Binary transition check
                if isa(task, 'track_coop_vel')
                    if isInNew 
                        w = 1.0; % Requirement: binary transition 
                    else
                        w = 0.0; % 
                    end
                else
                    % Smooth alpha-blending logic
                    if isInOld && isInNew,      w = 1.0;
                    elseif ~isInOld && isInNew, w = IncreasingBellShapedFunction(0, obj.transitionDuration , 0, 1, elapsed);
                    elseif isInOld && ~isInNew
                        

                        w =DecreasingBellShapedFunction(0,obj.transitionDuration ,0,1,elapsed);
                    else,                        w = 0.0;
                    end
                end

                if w > 0
                    task.updateReference(coop_system);
                    task.updateJacobian(coop_system);
                    task.updateActivation(coop_system);
                    
                    task.effectiveA = task.A * w;
                    [Qp, ydotbar] = iCAT_task(task.effectiveA, task.J, Qp, ydotbar, ...
                                               task.xdotbar, 1e-4, 0.01, 10); 
                end
            end
            % Residual damping
            [~, ydotbar] = iCAT_task(eye(7), eye(7), Qp, ydotbar, zeros(7,1), 1e-4, 0.01, 10);
        end
    end
end