function publishTrajectoryReference(ref,data)
%PUBLISHTRAJECTORYREFERENCE Keep established workspace consumers coherent.
assignin('base','trajectoryReference',ref);
assignin('base','trajectoryData',data);
assignin('base','trajectoryDuration',ref.t(end));
assignin('base','tRef',ref.t);
assignin('base','qRef',ref.q);
assignin('base','qdRef',ref.qd);
assignin('base','qddRef',ref.qdd);
assignin('base','q_ref_ts',timeseries(ref.q.',ref.t));
assignin('base','qd_ref_ts',timeseries(ref.qd.',ref.t));
assignin('base','qdd_ref_ts',timeseries(ref.qdd.',ref.t));
end
