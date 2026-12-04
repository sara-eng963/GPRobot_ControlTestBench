function checks = verifyStage01Robot(sourceRoot,evidence)
%VERIFYSTAGE01ROBOT Compare the imported target URDF with the pinned robot model.
here = fileparts(mfilename('fullpath'));
targetRoot = fileparts(fileparts(fileparts(here)));
oldPath = path;
restorePath = onCleanup(@() path(oldPath));
sourcePipeline = fullfile(sourceRoot,'Control','Trajectory','Pipeline');
addpath(sourcePipeline,fullfile(targetRoot,'ControlIntegration','Kinematics'),targetRoot,'-begin');
assert(strcmpi(which('loadTrajectoryRobot'),fullfile(sourcePipeline,'loadTrajectoryRobot.m')));
[robot,~,solveSample] = loadTrajectoryRobot();
assert(strcmpi(robot.paths.root,fullfile(sourceRoot,'Final_Architecture')));
urdf = fullfile(targetRoot,'mechanics','URDF_Assembly_Robot_ver2','urdf','URDF_Assembly_Robot_ver2.urdf');
target = importrobot(urdf,'DataFormat','row');
source = robot.model;
cfg = testbench_config();
initText = fileread(fullfile(targetRoot,'ControlIntegration','init_robot.m'));
initialLiteral = regexp(initText,'(?m)^initialQ_deg\s*=\s*\[([^\]]+)\]','tokens','once');
assert(~isempty(initialLiteral),'The target initialQ declaration changed and requires review.');
initial = deg2rad(sscanf(initialLiteral{1},'%f').');
zero = zeros(1,6);
targetTCP = 'tcp';
flange = char(robot.structure.frames.flange);
tol = struct('jointGeometry',1e-12,'fkPosition_m',1e-10,'fkRotation_rad',1e-10, ...
    'jacobianElement',1e-10,'ikPosition_m',1e-5,'ikRotation_rad',1e-4,'ikSeed_rad',1e-4);
if ~isfolder(evidence), mkdir(evidence); end
fid = fopen(fullfile(evidence,'tolerances.json'),'w');
assert(fid>=0,'Cannot write tolerance evidence.');
fwrite(fid,jsonencode(tol,'PrettyPrint',true));
fclose(fid);
sameBodies = strcmp(target.BaseName,source.BaseName) && isequal(target.BodyNames,source.BodyNames);
sameCount = numel(homeConfiguration(target))==6 && numel(homeConfiguration(source))==6;
assert(sameBodies && sameCount,'Robot topology differs. Resolve before running pose comparisons.');

m = numel(source.Bodies);
names = string(source.BodyNames(:));
joint = strings(m,1);
topology = false(m,1);
axisDelta = zeros(m,1);
originDelta = zeros(m,1);
positionLimitDelta = NaN(m,1);
massDelta = zeros(m,1);
comDelta = zeros(m,1);
inertiaDelta = zeros(m,1);
targetLimits = zeros(6,2);
ctrl.kinematics.fixedTransforms = zeros(4,4,6);
ctrl.kinematics.jointAxes = zeros(3,6);
previous = eye(4);
for j = 1:m
    a = target.Bodies{j};
    b = source.Bodies{j};
    joint(j) = string(a.Joint.Name);
    topology(j) = strcmp(a.Parent.Name,b.Parent.Name) && strcmp(a.Joint.Type,b.Joint.Type) ...
        && strcmp(a.Joint.Name,b.Joint.Name);
    axisDelta(j) = norm(a.Joint.JointAxis-b.Joint.JointAxis);
    originDelta(j) = max(norm(a.Joint.JointToParentTransform-b.Joint.JointToParentTransform,'fro'), ...
        norm(a.Joint.ChildToJointTransform-b.Joint.ChildToJointTransform,'fro'));
    massDelta(j) = abs(a.Mass-b.Mass);
    comDelta(j) = norm(a.CenterOfMass-b.CenterOfMass);
    inertiaDelta(j) = norm(a.Inertia-b.Inertia,inf);
    if j<=6
        topology(j) = topology(j) && strcmp(a.Joint.Type,'revolute');
        targetLimits(j,:) = a.Joint.PositionLimits;
        positionLimitDelta(j) = norm(targetLimits(j,:)-robot.params.joints.positionLimits(j,:),inf);
        current = getTransform(target,zero,a.Name);
        ctrl.kinematics.fixedTransforms(:,:,j) = previous\current;
        ctrl.kinematics.jointAxes(:,j) = a.Joint.JointAxis(:)/norm(a.Joint.JointAxis);
        previous = current;
    end
end
ctrl.tool.T_F_TCP = getTransform(target,zero,targetTCP,flange);
tcpDelta = norm(ctrl.tool.T_F_TCP-robot.params.tool.TFlangeTCP,'fro');
bodyChecks = table(names,joint,topology,axisDelta,originDelta,positionLimitDelta,massDelta,comDelta,inertiaDelta, ...
    'VariableNames',{'Body','Joint','TopologyMatches','AxisDelta','OriginTransformFrobeniusDelta', ...
    'PositionLimitDelta_rad','MassDelta_kg','CoMDelta_m','InertiaMaxComponentDelta_kg_m2'});
writetable(bodyChecks,fullfile(evidence,'body-comparison.csv'));
writetable(array2table(ctrl.tool.T_F_TCP),fullfile(evidence,'flange-to-tcp.csv'),'WriteVariableNames',false);

lower = max(targetLimits(:,1),robot.params.joints.positionLimits(:,1)).';
upper = min(targetLimits(:,2),robot.params.joints.positionLimits(:,2)).';
assert(all(lower<upper),'Joint limit intersection is empty.');
fraction = .1+.8*mod((1:20).'*[1 3 5 7 9 11],23)/23;
q = [zero;initial;lower+fraction.*(upper-lower)];
assert(all(q>=lower & q<=upper,'all'),'A comparison pose is outside the common limits.');
labels = ["zero";"initialQ";compose("deterministic-%02d",(1:20).')];
residual = NaN(size(q,1),10);
accepted = false(size(labels));
reason = strings(size(labels));
for k = 1:size(q,1)
    seed = q(k,:);
    a = getTransform(target,seed,targetTCP);
    b = getTransform(source,seed,targetTCP);
    c = controlFK_URDF(ctrl,seed);
    jacTarget = geometricJacobian(target,seed,targetTCP);
    jacSource = geometricJacobian(source,seed,targetTCP);
    jacControl = controlJacobian_URDF(ctrl,seed);
    residual(k,1:6) = [norm(a(1:3,4)-b(1:3,4)),rotationResidual(a,b), ...
        norm(a(1:3,4)-c(1:3,4)),rotationResidual(a,c), ...
        max(abs(jacTarget-jacSource),[],'all'),max(abs(jacControl-jacSource([4:6 1:3],:)),[],'all')];
    analytic = robot.solveIK(a,struct('qSeed',seed));
    residual(k,7) = size(analytic.q,1);
    [solved,info] = solveSample(a,seed);
    accepted(k) = analytic.valid && info.success;
    reason(k) = string(info.message);
    if ~accepted(k), continue; end
    achieved = getTransform(target,solved.',targetTCP);
    residual(k,8:10) = [norm(a(1:3,4)-achieved(1:3,4)),rotationResidual(a,achieved), ...
        max(abs(solved.'-seed))];
end
poses = table(labels,q,'VariableNames',{'Case','Seed_rad'});
poses = [poses,array2table(residual,'VariableNames',{'SourceFKPosition_m','SourceFKRotation_rad', ...
    'TargetControlFKPosition_m','TargetControlFKRotation_rad','ModelJacobianMaxElementDelta', ...
    'TargetControlJacobianMaxElementDelta','AnalyticalBranches','IKRoundTripPosition_m', ...
    'IKRoundTripRotation_rad','IKSeedMaxDelta_rad'})];
poses.IKAccepted = accepted;
poses.IKReason = reason;
writetable(poses,fullfile(evidence,'pose-residuals.csv'));

% Both URDF base inertials are covered by this comparison even though
% rigidBodyTree.Base does not expose the base inertia.
normal = @(file) replace(string(fileread(file)),sprintf('\r\n'),sprintf('\n'));
urdfSameText = normal(urdf)==normal(robot.params.source.urdf);
checks = table(["Joint topology and order";"Axes, signs and origins";"Flange-to-TCP"; ...
    "Configured provisional position limits";"Target initialQ and configuration agree"; ...
    "Source and target model FK";"Target control FK";"Model TCP Jacobians"; ...
    "Target control Jacobian with row ordering";"Pinned analytical IK and branch adapter"], ...
    [all(topology);max(axisDelta)<=tol.jointGeometry && max(originDelta)<=tol.jointGeometry; ...
    tcpDelta<=tol.jointGeometry && strcmp(target.Bodies{end}.Joint.Type,'fixed'); ...
    isequal(targetLimits,cfg.provisionalLimits_rad,robot.params.joints.positionLimits); ...
    isequal(initial,cfg.home_rad);all(residual(:,1)<=tol.fkPosition_m & residual(:,2)<=tol.fkRotation_rad); ...
    all(residual(:,3)<=tol.fkPosition_m & residual(:,4)<=tol.fkRotation_rad); ...
    all(residual(:,5)<=tol.jacobianElement);all(residual(:,6)<=tol.jacobianElement); ...
    all(accepted & residual(:,8)<=tol.ikPosition_m & residual(:,9)<=tol.ikRotation_rad & residual(:,10)<=tol.ikSeed_rad)], ...
    'VariableNames',{'Check','Passed'});
writetable(checks,fullfile(evidence,'robot-checks.csv'));
details = table(tcpDelta,urdfSameText,max(massDelta),max(comDelta),max(inertiaDelta), ...
    'VariableNames',{'FlangeToTcpFrobeniusDelta','UrdfTextMatchesAfterLineEndingNormalization', ...
    'MaxImportedMassDelta_kg','MaxImportedCoMDelta_m','MaxImportedInertiaComponentDelta_kg_m2'});
writetable(details,fullfile(evidence,'model-documentation.csv'));
disp(checks);
end

function angle = rotationResidual(a,b)
r = a(1:3,1:3).'*b(1:3,1:3);
skew = [r(3,2)-r(2,3);r(1,3)-r(3,1);r(2,1)-r(1,2)]/2;
angle = atan2(norm(skew),(trace(r)-1)/2);
end
