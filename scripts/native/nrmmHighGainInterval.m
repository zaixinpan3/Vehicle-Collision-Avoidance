function state=nrmmHighGainInterval(state,acceleration,rate,lateral,tracked,gains,h,count)
%nrmmHighGainInterval Integrate one synchronized GNSS/IMU and radar hold.
% State is [b; m; yaw; B; Q; predicted GNSS; predicted radar] in complex
% planar coordinates. Reset measured positions before each available fix.
% Pass NaN for an unavailable lateral cue. Keep the yaw component real.
%#codegen
    accel=complex(acceleration(1),acceleration(2));
    state=covariantHighGain.integrate(state,accel,rate,lateral,gains,tracked,h,count);
end
