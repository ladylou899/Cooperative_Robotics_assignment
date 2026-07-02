classdef SimulationLogger < handle
    properties
        t, ql, qdotl, qr, qdotr, n
        actual_right_arm_xdot, actual_left_arm_xdot, object_desired_vel
        distance_between_tools, constraint_activation
        act_joint_limits, act_altitude_l, act_altitude_r, act_tool_l, act_tool_r
        robot, action_set
        % Property to store transition events
        phase_events = struct('t', {}, 'label', {}) 
    end

    methods
        function obj = SimulationLogger(maxLoops, robotModel, action_set)
            obj.robot = robotModel;
            obj.action_set = action_set;
            obj.t = zeros(1, maxLoops);
            obj.ql = zeros(7, maxLoops);
            obj.qr = zeros(7, maxLoops);
            obj.qdotl = zeros(7, maxLoops);
            obj.qdotr = zeros(7, maxLoops);
            obj.n = length(action_set.actions);
            obj.actual_right_arm_xdot = zeros(6, maxLoops);
            obj.actual_left_arm_xdot = zeros(6, maxLoops);
            obj.object_desired_vel = zeros(6, maxLoops);
            obj.distance_between_tools = zeros(1, maxLoops);
            obj.constraint_activation = zeros(1, maxLoops); 

            obj.act_joint_limits = zeros(14, maxLoops); 
            obj.act_altitude_l = zeros(1, maxLoops);
            obj.act_altitude_r = zeros(1, maxLoops);
            obj.act_tool_l = zeros(6, maxLoops);
            obj.act_tool_r = zeros(6, maxLoops);
        end

        function addEvent(obj, time, label)
            % Record a phase transition time and label
            obj.phase_events(end+1).t = time;
            obj.phase_events(end).label = label;
        end

        function drawPhaseMarkers(obj)
            % Helper to draw vertical lines on the current axis
            for i = 1:length(obj.phase_events)
                xline(obj.phase_events(i).t, '--k', obj.phase_events(i).label, ...
                    'LineWidth', 1.5, 'LabelVerticalAlignment', 'top', 'HandleVisibility', 'off');
            end
        end

        function update(obj, t, loop, object_desired_vel)
            obj.t(loop) = t;
            obj.ql(:, loop) = obj.robot.left_arm.q;
            obj.qr(:, loop) = obj.robot.right_arm.q;
            obj.qdotl(:, loop) = obj.robot.left_arm.qdot;
            obj.qdotr(:, loop) = obj.robot.right_arm.qdot;
            
            % Cartesian Data
            obj.actual_left_arm_xdot(:, loop) = obj.robot.left_arm.wJt * obj.robot.left_arm.qdot;
            obj.actual_right_arm_xdot(:, loop) = obj.robot.right_arm.wJt * obj.robot.right_arm.qdot;
            obj.object_desired_vel(:, loop) = object_desired_vel;
            obj.distance_between_tools(loop) = norm(obj.robot.right_arm.wTt(1:3,4) - obj.robot.left_arm.wTt(1:3,4));
            
            % Task Identification and Activation Recording
            tasks = obj.action_set.unifiedTaskList;
            for i = 1:length(tasks)
                task = tasks{i};
                if isempty(task.effectiveA), continue; end
                activation_diag = diag(task.effectiveA);
                
                if isa(task, 'BimanualRigidConstraintTask')
                    obj.constraint_activation(loop) = activation_diag(1);
                elseif isa(task, 'TaskJointLimits')
                    obj.act_joint_limits(:, loop) = activation_diag;
                elseif isa(task, 'TaskEEAltitude')
                    if strcmp(task.ID, 'L') || contains(task.task_name, 'left')
                        obj.act_altitude_l(loop) = activation_diag(1);
                    else
                        obj.act_altitude_r(loop) = activation_diag(1);
                    end
                elseif isa(task, 'tool_task')
                    if strcmp(task.ID, 'L')
                        obj.act_tool_l(:, loop) = activation_diag;
                    else
                        obj.act_tool_r(:, loop) = activation_diag;
                    end
                end
            end
        end

        function plotAll(obj, action, task)
            idx = find(obj.t > 0, 1, 'last');
            if isempty(idx), idx = 1; end
            t_plot = obj.t(1:idx);
            
            % Legend Labels
            leg_q = {'q_1','q_2','q_3','q_4','q_5','q_6','q_7'};
            leg_qd = {'qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7'};
            colors = [1 0 0; 0 1 0; 0 0 1]; % RGB for X, Y, Z

            % Figure 1: Left Arm Joints
            figure(1); clf;
            subplot(2,1,1); plot(t_plot, obj.ql(:, 1:idx), 'LineWidth', 1.5);
            hold on; obj.drawPhaseMarkers(); grid on; ylabel('pos [rad]');
            legend(leg_q, 'Location', 'northeastoutside'); title('Left Arm Joint Positions');
            subplot(2,1,2); plot(t_plot, obj.qdotl(:, 1:idx), 'LineWidth', 1.5);
            hold on; obj.drawPhaseMarkers(); grid on; ylabel('vel [rad/s]');
            legend(leg_qd, 'Location', 'northeastoutside'); title('Left Arm Joint Velocities');

            % Figure 2: Right Arm Joints
            figure(2); clf;
            subplot(2,1,1); plot(t_plot, obj.qr(:, 1:idx), 'LineWidth', 1.5);
            hold on; obj.drawPhaseMarkers(); grid on; ylabel('pos [rad]');
            legend(leg_q, 'Location', 'northeastoutside'); title('Right Arm Joint Positions');
            subplot(2,1,2); plot(t_plot, obj.qdotr(:, 1:idx), 'LineWidth', 1.5);
            hold on; obj.drawPhaseMarkers(); grid on; ylabel('vel [rad/s]');
            legend(leg_qd, 'Location', 'northeastoutside'); title('Right Arm Joint Velocities');

            % Figure 3: Left Arm Velocity Tracking
            figure(3); clf;
            subplot(2,1,1); hold on;
            h_leg = [];
            for i = 1:3
                h_leg(end+1) = plot(t_plot, obj.actual_left_arm_xdot(i+3, 1:idx), 'Color', colors(i,:), 'LineWidth', 1.5);
                h_leg(end+1) = plot(t_plot, obj.object_desired_vel(i+3, 1:idx), '--', 'Color', colors(i,:), 'LineWidth', 1);
            end
            obj.drawPhaseMarkers(); grid on; ylabel('Linear [m/s]');
            title('Left Arm Linear Velocity: Actual (Solid) vs Desired (Dashed)');
            legend(h_leg, {'Actual Vx','Des Vx','Actual Vy','Des Vy','Actual Vz','Des Vz'}, 'Location', 'northeastoutside');
            subplot(2,1,2); hold on;
            h_leg_w = [];
            for i = 1:3
                h_leg_w(end+1) = plot(t_plot, obj.actual_left_arm_xdot(i, 1:idx), 'Color', colors(i,:), 'LineWidth', 1.5);
                h_leg_w(end+1) = plot(t_plot, obj.object_desired_vel(i, 1:idx), '--', 'Color', colors(i,:), 'LineWidth', 1);
            end
            obj.drawPhaseMarkers(); grid on; ylabel('Angular [rad/s]');
            title('Left Arm Angular Velocity: Actual (Solid) vs Desired (Dashed)');
            legend(h_leg_w, {'Actual wx','Des wx','Actual wy','Des wy','Actual wz','Des wz'}, 'Location', 'northeastoutside');

            % Figure 4: Right Arm Velocity Tracking
            figure(4); clf;
            subplot(2,1,1); hold on;
            h_leg_r = [];
            for i = 1:3
                h_leg_r(end+1) = plot(t_plot, obj.actual_right_arm_xdot(i+3, 1:idx), 'Color', colors(i,:), 'LineWidth', 1.5);
                h_leg_r(end+1) = plot(t_plot, obj.object_desired_vel(i+3, 1:idx), '--', 'Color', colors(i,:), 'LineWidth', 1);
            end
            obj.drawPhaseMarkers(); grid on; ylabel('Linear [m/s]');
            title('Right Arm Linear Velocity: Actual (Solid) vs Desired (Dashed)');
            legend(h_leg_r, {'Actual Vx','Des Vx','Actual Vy','Des Vy','Actual Vz','Des Vz'}, 'Location', 'northeastoutside');
            subplot(2,1,2); hold on;
            h_leg_wr = [];
            for i = 1:3
                h_leg_wr(end+1) = plot(t_plot, obj.actual_right_arm_xdot(i, 1:idx), 'Color', colors(i,:), 'LineWidth', 1.5);
                h_leg_wr(end+1) = plot(t_plot, obj.object_desired_vel(i, 1:idx), '--', 'Color', colors(i,:), 'LineWidth', 1);
            end
            obj.drawPhaseMarkers(); grid on; ylabel('Angular [rad/s]');
            title('Right Arm Angular Velocity: Actual (Solid) vs Desired (Dashed)');
            legend(h_leg_wr, {'Actual wx','Des wx','Actual wy','Des wy','Actual wz','Des wz'}, 'Location', 'northeastoutside');

            % Figure 5: Cooperative Phase Verification
            figure(5); clf;
            subplot(2,1,1);
            plot(t_plot, obj.distance_between_tools(1:idx), 'k', 'LineWidth', 2);
            hold on; obj.drawPhaseMarkers(); grid on; 
            yline(0.1, 'r--', 'Object Length (0.1m)', 'LineWidth', 1.5); 
            ylabel('Distance [m]'); title('Rigid Constraint Verification (Tool Distance)');
            legend('Inter-tool Distance', 'Target (0.1m)', 'Location', 'northeastoutside');
            subplot(2,1,2);
            plot(t_plot, obj.constraint_activation(1:idx), 'b', 'LineWidth', 2);
            hold on; obj.drawPhaseMarkers(); grid on; ylim([-0.1 1.1]);
            ylabel('Activation'); xlabel('Time [s]'); title('Binary Activation of Bimanual Constraint');
            legend('Constraint Task Activation', 'Location', 'northeastoutside');

            % Figure 6: Safety Task Activations
            figure(6); clf;
            subplot(3,1,1);
            plot(t_plot, obj.act_altitude_l(1:idx), 'r', t_plot, obj.act_altitude_r(1:idx), 'b--');
            hold on; obj.drawPhaseMarkers(); grid on; title('Altitude Task Activations');
            legend('Left Arm Altitude', 'Right Arm Altitude', 'Location', 'northeastoutside');
            subplot(3,1,2); plot(t_plot, obj.act_joint_limits(1:7, 1:idx));
            hold on; obj.drawPhaseMarkers(); grid on; title('Left Arm Joint Limit Activations');
            legend(leg_q, 'Location', 'northeastoutside');
            subplot(3,1,3); plot(t_plot, obj.act_joint_limits(8:14, 1:idx));
            hold on; obj.drawPhaseMarkers(); grid on; title('Right Arm Joint Limit Activations');
            legend(leg_q, 'Location', 'northeastoutside');

            % Resize all figures before saving to avoid legend clipping
            for fig_n = 1:6
                set(figure(fig_n), 'Position', [100, 100, 1200, 800]);
            end

            % Auto-save all figures as PNG
            exportgraphics(figure(1), 'plot_1_left_arm_joints.png',       'Resolution', 150);
            exportgraphics(figure(2), 'plot_2_right_arm_joints.png',      'Resolution', 150);
            exportgraphics(figure(3), 'plot_3_left_arm_velocity.png',     'Resolution', 150);
            exportgraphics(figure(4), 'plot_4_right_arm_velocity.png',    'Resolution', 150);
            exportgraphics(figure(5), 'plot_5_constraint.png',            'Resolution', 150);
            exportgraphics(figure(6), 'plot_6_safety_activations.png',    'Resolution', 150);
            fprintf('Plots saved as PNG in the current folder.\n');
        end
    end
end