function vars = trip_variables(trip,roads)
% Existing Simulink port names. The speed source is selected by trip_input.
vars.acc_in = timeseries(trip.acc,trip.t);
vars.gyro_in = timeseries(trip.gyro,trip.t);
vars.gps_speed = setinterpmethod(timeseries(trip.speed,trip.t),'zoh');
vars.gps_filter_in = timeseries(zeros(2,3),[0;trip.t(end)]);
vars.r0 = [0 0 0];
vars.v0 = [0 0 0];
vars.theta0 = 0;
vars.gamma0 = 0;
vars.psi0 = -deg2rad(trip.heading);
vars.b_w = trip.bias;
vars.roadData = roads.data;
vars.roadStart = roads.start;
vars.eastStart = roads.origin(1);
vars.northStart = roads.origin(2);
vars.roadStartTime = 0;
vars.manualStopTime = trip.t(end);
end
