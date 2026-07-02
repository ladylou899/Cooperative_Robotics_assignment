function copy_plots_to_report()
% Copies the 6 plots used by the report from this folder into
% ../Report/images/ with the filenames the .tex expects.
% Run this in MATLAB right after main() completes a NOMINAL run.
% (For the stress test, do NOT run this - save those plots under
%  separate names so the nominal figures are not overwritten.)

    dest = fullfile('..','Report','images');
    if ~exist(dest,'dir'); mkdir(dest); end

    map = {
        'arm1_plot_1_intent_analysis.png',    'coop_arm1_intent.png'
        'arm1_plot_2_execution_analysis.png', 'coop_arm1_execution.png'
        'arm1_plot_3_constraint_safety.png',  'coop_arm1_constraint.png'
        'arm2_plot_1_intent_analysis.png',    'coop_arm2_intent.png'
        'arm2_plot_2_execution_analysis.png', 'coop_arm2_execution.png'
        'arm2_plot_3_constraint_safety.png',  'coop_arm2_constraint.png'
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
    fprintf('Cooperative report figures updated.\n');
end
