classdef SimulationLogger < handle
    properties
        ID, t, q, qdot, robot, tasks_set
        atual_arm_xdot, obj_desire_vel, coop_vel, non_coop_vel 
        dist_tools      
        
        % Final Execution Step Activations
        act_joint_limits 
        act_altitude     
        
        % Non-Cooperative Step Activations 
        act_jl_nc
        act_alt_nc
        
        phase_events = struct('t', {}, 'label', {}) 
    end
    
    methods
        function obj = SimulationLogger(maxLoops, robot, arm_id, tasks_set)
            obj.robot = robot; 
            obj.ID = arm_id;
            obj.tasks_set = tasks_set; 
            
            obj.t = zeros(1, maxLoops);
            obj.q = zeros(7, maxLoops); 
            obj.qdot = zeros(7, maxLoops);
            obj.atual_arm_xdot = zeros(6, maxLoops);
            obj.obj_desire_vel = zeros(6, maxLoops);
            obj.non_coop_vel = zeros(6, maxLoops);
            obj.coop_vel = zeros(6, maxLoops);
            obj.dist_tools = zeros(1, maxLoops);
            
            % Initialize activation histories
            obj.act_joint_limits = ones(7, maxLoops); % Default to 1 (inactive)
            obj.act_altitude = ones(1, maxLoops);
            obj.act_jl_nc = ones(7, maxLoops);
            obj.act_alt_nc = ones(1, maxLoops);
        end
        
        function update(obj, t, loop, obj_des, coop, non_coop, dist, nc_jl, nc_alt)
            obj.t(loop) = t;
            obj.q(:, loop) = obj.robot.q;
            obj.qdot(:, loop) = obj.robot.qdot;
            
            if isempty(obj_des); obj_des = zeros(6,1); end
            if isempty(coop); coop = zeros(6,1); end
            if isempty(non_coop); non_coop = zeros(6,1); end
            
            obj.obj_desire_vel(:, loop) = obj_des;
            obj.coop_vel(:, loop) = coop;
            obj.non_coop_vel(:, loop) = non_coop;
            obj.atual_arm_xdot(:, loop) = obj.robot.wJt * obj.robot.qdot;
            obj.dist_tools(loop) = dist;
            
            % Save the Non-Cooperative (NC) activations passed from main
            obj.act_jl_nc(:, loop) = nc_jl;
            obj.act_alt_nc(loop) = nc_alt;
            
            % Save the Final Execution activations directly from handles
            for i = 1:length(obj.tasks_set)
                task = obj.tasks_set{i};
                if isempty(task.effectiveA)
                    act_diag = ones(size(task.A, 1), 1);
                else
                    act_diag = diag(task.effectiveA);
                end
                
                if isa(task, 'TaskJointLimits')
                    obj.act_joint_limits(:, loop) = act_diag;
                elseif isa(task, 'TaskEEAltitude')
                    obj.act_altitude(loop) = act_diag(1);
                end
            end
        end
        
        function addEvent(obj, time, label)
            obj.phase_events(end+1).t = time;
            obj.phase_events(end).label = label;
        end
        
        function plotAll(obj)
            last_idx = find(obj.t > 0, 1, 'last');
            if isempty(last_idx); last_idx = 1; end
            t_plot = obj.t(1:last_idx);
            m_idx = 1:max(1, floor(length(t_plot)/30)):length(t_plot);
            colors = [1 0 0; 0 0.8 0; 0 0 1];

            % 1. Intent Analysis: Desired (o) vs Independent (-)
            f1 = obj.renderComparison('Intent Analysis', obj.obj_desire_vel, obj.non_coop_vel, 'Desired (*)', 'Independent', t_plot, last_idx, m_idx, colors);

            % 2. Coordination Analysis: Independent (o) vs Coordinated (-)
            %obj.renderComparison('Coordination Analysis', obj.non_coop_vel, obj.coop_vel, 'Independent', 'Coordinated', t_plot, last_idx, m_idx, colors);

            % 3. Execution Analysis: Coordinated (o) vs independent (-) with Activations
            f2 = obj.renderExecutionWithSafety(t_plot, last_idx, m_idx, colors);

            % 4. Constraint & Safety Check: Distance vs. Both Activations
            f3 = figure('Color', 'w', 'Name', ['Constraint & Safety - Arm ', num2str(obj.ID)]);

            subplot(2,1,1); hold on;
            plot(t_plot, obj.act_alt_nc(1:last_idx), 'r--', 'LineWidth', 1.2, 'DisplayName', 'Alt nc');
            plot(t_plot, obj.act_altitude(1:last_idx), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Alt coop');
            plot(t_plot, max(obj.act_jl_nc(:, 1:last_idx)), 'm--', 'LineWidth', 1.2, 'DisplayName', 'JL NC');
            plot(t_plot, max(obj.act_joint_limits(:, 1:last_idx)), 'c-', 'LineWidth', 1.5, 'DisplayName', ' JL when tracking coop');

            obj.drawPhaseMarkers(); grid on; ylabel('Activation'); ylim([-0.1 1.1]);
            title(['Arm ', num2str(obj.ID), ': Safety Activation Conflict (Independent vs Execution)']);
            legend('Location', 'northeastoutside');

            subplot(2,1,2);
            plot(t_plot, obj.dist_tools(1:last_idx), 'k', 'LineWidth', 2);
            obj.drawPhaseMarkers(); grid on; ylabel('Dist [m]'); xlabel('Time [s]');
            title('Inter-Tool Distance (Rigid Body Constraint Check)');
            yline(0.06, 'r--', 'Object Length (0.06m)', 'LineWidth', 1.5);

            % Resize all figures before saving to avoid legend clipping
            set(f1, 'Position', [100, 100, 1200, 800]);
            set(f2, 'Position', [100, 100, 1200, 800]);
            set(f3, 'Position', [100, 100, 1200, 800]);

            % Auto-save all figures as PNG
            prefix = ['arm' num2str(obj.ID) '_'];
            exportgraphics(f1, [prefix 'plot_1_intent_analysis.png'],      'Resolution', 150);
            exportgraphics(f2, [prefix 'plot_2_execution_analysis.png'],   'Resolution', 150);
            exportgraphics(f3, [prefix 'plot_3_constraint_safety.png'],    'Resolution', 150);
            fprintf('Arm %d plots saved as PNG in the current folder.\n', obj.ID);
        end

        function fig = renderExecutionWithSafety(obj, t_p, l_i, m_i, clrs)
            fig = figure('Color', 'w', 'Name', ['Execution Analysis - Arm ', num2str(obj.ID)]);
            
            % Subplot 1: Angular Velocity (w)
            subplot(4,1,1); hold on;
            for i = 1:3
                plot(t_p, obj.non_coop_vel(i, 1:l_i), 'o', 'Color', clrs(i,:), 'MarkerIndices', m_i, 'MarkerSize', 4);
                plot(t_p, obj.coop_vel(i, 1:l_i), '-', 'Color', clrs(i,:), 'LineWidth', 1.8);
            end
            grid on; ylabel('Angular [w]'); title(['Arm ', num2str(obj.ID), ': independent (o) vs Coordinated (-)']);
            obj.createCustomLegend('o', '-', 'independent','Coordinated',  clrs);

            % Subplot 2: Linear Velocity (v)
            subplot(4,1,2); hold on;
            for i = 1:3
                plot(t_p, obj.non_coop_vel(i+3, 1:l_i), 'o', 'Color', clrs(i,:), 'MarkerIndices', m_i, 'MarkerSize', 4);
                plot(t_p, obj.coop_vel(i+3, 1:l_i), '-', 'Color', clrs(i,:), 'LineWidth', 1.8);
            end
            grid on; ylabel('Linear [v]');
            obj.createCustomLegend('o', '-','independent', 'Coordinated', clrs);

            % Subplot 3: Activation level (Final Execution step)
            subplot(4,1,3); hold on;
            plot(t_p, obj.act_joint_limits(:, 1:l_i), 'LineWidth', 1);
            plot(t_p, obj.act_altitude(1:l_i), 'k--', 'LineWidth', 2);
            obj.drawPhaseMarkers();
            grid on; ylabel('Activation'); ylim([-0.1 1.1]); xlabel('Time [s]');
            title('Execution Step Safety Activations');
            legend('q1','q2','q3','q4','q5','q6','q7','Altitude', 'Location', 'northeastoutside');

            subplot(4,1,4);
            plot(t_p, obj.dist_tools(1:l_i), 'k', 'LineWidth', 2);
            obj.drawPhaseMarkers(); grid on; ylabel('Dist [m]'); xlabel('Time [s]');
            title('Inter-Tool Distance (Rigid Body Constraint Check)');
            yline(0.06, 'r--', 'Object Length (0.06m)', 'LineWidth', 1.5);

        end

        function fig = renderComparison(obj, tag, ref, res, l_ref, l_res, t_p, l_i, m_i, clrs)
            fig = figure('Color', 'w', 'Name', [tag, ' - Arm ', num2str(obj.ID)]);
            for sub = 1:2
                subplot(2,1,sub); hold on;
                
                % Use IF/ELSE to handle labels and ranges safely
                if sub == 1
                    range = 1:3;
                    y_lbl = 'Angular [w]';
                else
                    range = 4:6;
                    y_lbl = 'Linear [v]';
                end
                
                for i = 1:3
                    idx = range(i);
                    plot(t_p, ref(idx, 1:l_i), 'o', 'Color', clrs(i,:), 'MarkerIndices', m_i, 'MarkerSize', 4);
                    plot(t_p, res(idx, 1:l_i), '-', 'Color', clrs(i,:), 'LineWidth', 1.8);
                end
                obj.drawPhaseMarkers(); grid on; ylabel(y_lbl);
                if sub == 1; title(['Arm ', num2str(obj.ID), ': ', l_ref, ' (o) vs ', l_res, ' (-)']); else; xlabel('Time [s]'); end
                obj.createCustomLegend('o', '-', l_ref, l_res, clrs);
            end
        end

        function createCustomLegend(~, s1, s2, l1, l2, clrs)
            h = [];
            h(1) = plot(nan, nan, s1, 'Color', [0.3 0.3 0.3], 'MarkerSize', 6);
            h(2) = plot(nan, nan, s2, 'Color', [0.3 0.3 0.3], 'LineWidth', 1.5);
            h(3) = plot(nan, nan, '-', 'Color', clrs(1,:), 'LineWidth', 2);
            h(4) = plot(nan, nan, '-', 'Color', clrs(2,:), 'LineWidth', 2);
            h(5) = plot(nan, nan, '-', 'Color', clrs(3,:), 'LineWidth', 2);
            legend(h, {l1, l2, 'X-axis', 'Y-axis', 'Z-axis'}, 'Location', 'northeastoutside', 'FontSize', 8);
        end

        function drawPhaseMarkers(obj)
            for i = 1:length(obj.phase_events)
                xl = xline(obj.phase_events(i).t, '--k', obj.phase_events(i).label, 'HandleVisibility', 'off');
                xl.LabelVerticalAlignment = 'top';
            end
        end
    end
end