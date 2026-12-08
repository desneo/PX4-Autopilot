function q_nb = CJ_EulerToQuaternionNB(euler_rpy_rad)
%CJ_EULERTOQUATERNIONNB 机体FRD到NED的主动姿态，标量在前[w x y z]。
roll = euler_rpy_rad(1);
pitch = euler_rpy_rad(2);
yaw = euler_rpy_rad(3);
cr = cos(roll/2);  sr = sin(roll/2);
cp = cos(pitch/2); sp = sin(pitch/2);
cy = cos(yaw/2);   sy = sin(yaw/2);
q_nb = [cy*cp*cr + sy*sp*sr; ...
        cy*cp*sr - sy*sp*cr; ...
        cy*sp*cr + sy*cp*sr; ...
        sy*cp*cr - cy*sp*sr];
q_nb = q_nb ./ norm(q_nb);
end
