function copy_stress_plots_to_report()
% Copies the plots from a STRESS-TEST run into ../Report/images/ under
% separate "bm_stress_*" names, so the nominal figures are NOT overwritten.
% Run this in MATLAB right after main() completes a STRESS run
% (goal [0.3, -0.6, 0.12]). Do NOT run copy_plots_to_report for a stress run.

    dest = fullfile('..','Report','images');
    if ~exist(dest,'dir'); mkdir(dest); end

    map = {
        'plot_3_left_arm_velocity.png',  'bm_stress_vel_left.png'
        'plot_4_right_arm_velocity.png', 'bm_stress_vel_right.png'
        'plot_5_constraint.png',         'bm_stress_constraint.png'
        'plot_6_safety_activations.png', 'bm_stress_safety.png'
    };

    for i = 1:size(map,1)
        src = map{i,1};
        if exist(src,'file')
            copyfile(src, fullfile(dest, map{i,2}));
            fprintf('  %s -> Report/images/%s\n', src, map{i,2});
        else
            fprintf('  MISSING: %s (run main() first)\n', src);
        end
    end
    fprintf('Bimanual STRESS figures updated.\n');
end
