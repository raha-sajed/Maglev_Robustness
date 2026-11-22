function file_path = resolve_controller_file( ...
    project_root, filename)
%RESOLVE_CONTROLLER_FILE Find one active controller file below Controllers.
% Archive folders are intentionally ignored.

controllers_folder = fullfile(project_root, 'Controllers');

matches = dir(fullfile( ...
    controllers_folder, '**', filename));

if isempty(matches)
    error('Required controller file was not found: %s', filename);
end

paths = strings(numel(matches),1);
for index = 1:numel(matches)
    paths(index) = string(fullfile( ...
        matches(index).folder, matches(index).name));
end

normalized_paths = replace(lower(paths), '\', '/');
active_mask = ~contains(normalized_paths, '/archive/');
active_paths = unique(paths(active_mask), 'stable');

if isempty(active_paths)
    error(['File "%s" was found only inside Archive. ', ...
        'A frozen active copy is required.'], filename);
end

if numel(active_paths) > 1
    fprintf('\nMultiple active copies found for %s:\n', filename);
    fprintf('  %s\n', active_paths);
    error(['Keep one active copy outside Archive, or remove ', ...
        'the duplicate from the MATLAB project tree.']);
end

file_path = char(active_paths(1));

end
