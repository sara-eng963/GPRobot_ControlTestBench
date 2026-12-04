function validateStage01Rotations(rotations,id)
%VALIDATESTAGE01ROTATIONS Reject nonfinite, nonorthonormal and reflected frames.
for k = 1:size(rotations,3)
    r = rotations(:,:,k);
    assert(all(isfinite(r),'all') && norm(r.'*r-eye(3),'fro')<=1e-8 && ...
        abs(det(r)-1)<=1e-8,id,'Rotation %d must be a proper 3-by-3 rotation.',k);
end
end
