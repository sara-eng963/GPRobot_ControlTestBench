function cleanup = openStage01Dependencies(sourceRoot)
%OPENSTAGE01DEPENDENCIES Scope pinned source resolution to a compatibility test.
here = fileparts(mfilename('fullpath'));
manifest = jsondecode(fileread(fullfile(here,'dependency-manifest.json')));
if isfield(manifest,'enforceRevision') && manifest.enforceRevision
    assertSourceRevision(sourceRoot,string(manifest.sourceRevision));
end
oldPath = path;
cleanup = onCleanup(@() path(oldPath));
roots = fullfile(sourceRoot,string(manifest.pathRoots));
assert(all(isfolder(roots)),'Pinned source path roots are missing.');
addpath(roots{:},'-begin');
for group = reshape(manifest.groups,1,[])
    for relative = reshape(string(group.files),1,[])
        file = fullfile(sourceRoot,relative);
        assert(isfile(file),'Pinned dependency missing: %s',file);
        [dir,name,ext] = fileparts(file);
        if ext==".m" && any(strcmpi(dir,roots))
            assert(strcmpi(which(name),file),'A different MATLAB function shadows %s.',file);
        end
    end
    for relative = reshape(string(group.assetRoots),1,[])
        assert(isfolder(fullfile(sourceRoot,relative)),'Pinned asset directory missing: %s',relative);
    end
end
end

function assertSourceRevision(root,expected)
repository = fullfile(root,'.git');
assert(isfolder(repository),'TrajectoryPlanner:SourceCheckout','Use a separate clone of the pinned source repository.');
head = strtrim(string(fileread(fullfile(repository,'HEAD'))));
if startsWith(head,"ref: ")
    ref = extractAfter(head,"ref: ");
    loose = fullfile(repository,ref);
    if isfile(loose)
        head = strtrim(string(fileread(loose)));
    else
        packed = regexp(fileread(fullfile(repository,'packed-refs')), ...
            ['(?m)^([0-9a-f]{40}) ',regexptranslate('escape',char(ref)),'\r?$'],'tokens','once');
        assert(~isempty(packed),'TrajectoryPlanner:SourceRevision','Pinned source HEAD cannot be resolved.');
        head = string(packed{1});
    end
end
assert(head==expected,'TrajectoryPlanner:SourceRevision', ...
    'Source HEAD %s does not match integration pin %s.',head,expected);
end
