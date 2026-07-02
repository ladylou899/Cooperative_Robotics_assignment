function copy_stress_plots_to_report()
% Copies the plots from a STRESS-TEST run into ../Report/images/ under
% separate "coop_stress_*" names, so the nominal figures are NOT overwritten.
% Run this in MATLAB right after main() completes a STRESS run.
% Do NOT run copy_plots_to_report for a stress run.

    dest = fullfile('..','Report','images');
    if ~exist(dest,'dir'); mkdir(dest); end

    map = {
        'arm1_plot_1_intent_analysis.png',    'coop_stress_arm1_intent.png'
        'arm1_plot_2_execution_analysis.png', 'coop_stress_arm1_execution.png'
        'arm1_plot_3_constraint_safety.png',  'coop_stress_arm1_constraint.png'
        'arm2_plot_1_intent_analysis.png',    'coop_stress_arm2_intent.png'
        'arm2_plot_2_execution_analysis.png', 'coop_stress_arm2_execution.png'
        'arm2_plot_3_constraint_safety.png',  'coop_stress_arm2_constraint.png'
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
    fprintf('Cooperative STRESS figures updated.\n');
end
