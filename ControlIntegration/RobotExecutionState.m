classdef RobotExecutionState < Simulink.IntEnumType
    enumeration
        IDLE(0)
        TEACHING(1)
        NO_VALID_PLAN(2)
        APPROACHING(3)
        PLAYBACK(4)
        SETTLING(5)
        COMPLETED(6)
        FAULT(7)
    end
end
