function folder=outputFolder(folder)
% Resolve an existing or newly created output directory to an absolute path.
if ~isfolder(folder), mkdir(folder); end
[ok,entry]=fileattrib(folder);
assert(ok && isscalar(entry) && entry.directory,'Expected an output directory: %s.',folder);
folder=string(entry.Name);
end
