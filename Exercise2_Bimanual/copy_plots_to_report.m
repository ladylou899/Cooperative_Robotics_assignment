function copy_plots_to_report()
% Copies the 4 plots used by the report from this folder into
% ../Report/images/ with the filenames the .tex expects.
% Run this in MATLAB right after main() completes a NOMINAL run.
% (For the stress test, do NOT run this - save those plots under
%  separate names so the nominal figures are not overwritten.)

    dest = fullfile('..','Report','images');
    if ~exist(dest,'dir'); mkdir(dest); end

    map = {
        'plot_3_left_arm_velocity.png',  'bm_plot_vel_left.png'
        'plot_4_right_arm_velocity.png', 'bm_plot_vel_right.png'
        'plot_5_constraint.png',         'bm_plot_constraint.png'
        'plot_6_safety_activations.png', 'bm_plot_safety.png'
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
    fprintf('Bimanual report figures updated.\n');
end
