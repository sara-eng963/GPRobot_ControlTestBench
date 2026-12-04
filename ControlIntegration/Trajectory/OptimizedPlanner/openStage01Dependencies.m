function cleanup = openStage01Dependencies(sourceRoot)
%OPENSTAGE01DEPENDENCIES Scope pinned source resolution to a compatibility test.
here = fileparts(mfilename('fullpath'));
manifest = jsondecode(fileread(fullfile(here,'dependency-manifest.json')));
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
