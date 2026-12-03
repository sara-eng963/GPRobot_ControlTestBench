function J = controlJacobian(robot,q)
J0 = geometricJacobian(robot.model,q(:).','tcp');
J = J0([4:6 1:3],:);
end
