function T = controlFK(robot,q)
T = getTransform(robot.model,q(:).','tcp');
end
