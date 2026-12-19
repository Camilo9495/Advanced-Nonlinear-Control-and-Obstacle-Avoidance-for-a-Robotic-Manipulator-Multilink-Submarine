function save_fig_pdf(fig, name, varargin)
p = inputParser;
addParameter(p, 'Width', [], @isnumeric);
parse(p, varargin{:});
target_width_cm = p.Results.Width;
out_folder = fullfile(pwd, 'figures_pdf');
if ~exist(out_folder, 'dir'), mkdir(out_folder); end
filepath = fullfile(out_folder, [name '.pdf']);
drawnow;
all_axes = findall(fig, 'Type', 'axes');
for i = 1:numel(all_axes)
    ax = all_axes(i);
    try
        ax.Units = 'normalized';
        outerpos = ax.OuterPosition;
        ti = ax.TightInset;
        ax.Position = [outerpos(1)+ti(1), outerpos(2)+ti(2), ...
                       outerpos(3)-ti(1)-ti(3), outerpos(4)-ti(2)-ti(4)];
    catch
    end
end
if ~isempty(target_width_cm)
    set(fig, 'Units', 'centimeters');
    pos = get(fig, 'Position');
    aspect = pos(4) / pos(3);
    set(fig, 'Position', [pos(1), pos(2), target_width_cm, target_width_cm*aspect]);
    set(fig, 'Units', 'pixels');
end
warn_ids = {
    'MATLAB:print:ContentTypeWarning'
    'MATLAB:print:DepthSortWarning'
    'MATLAB:print:DepthSortFailure'
    'MATLAB:graphics:axis:VectContentWarning'
    'MATLAB:exportgraphics:VectorContentWarning'
    };
prev_states = cell(numel(warn_ids), 1);
for k = 1:numel(warn_ids)
    prev_states{k} = warning('query', warn_ids{k});
    warning('off', warn_ids{k});
end
try
    exportgraphics(fig, filepath, 'ContentType', 'vector', 'BackgroundColor', 'white');
catch
    print(fig, filepath, '-dpdf', '-vector');
end
for k = 1:numel(warn_ids)
    warning(prev_states{k}.state, warn_ids{k});
end
fprintf('  [PDF] %s\n', filepath);
end
