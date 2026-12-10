// Continuous-time extended Kalman filter for phone or airframe IMU samples,
// derived from the SLAM Web phone example. Body inputs are any right-handed
// frame (a phone's x right, y up, z out of the screen works directly); world
// outputs are ENU with z up (y toward magnetic north once the compass is in).
// Error order: world dv, right-local dtheta with R_true = R*Exp(dtheta), body
// gyro bias, world height dz. Accelerometer bias is not estimated: without
// position aiding it is indistinguishable from tilt.
// Corrections run continuously:
//  - the accelerometer as a gravity reference: weak while the device moves,
//    because a hand's push looks like tilt, and strong once it is still, so a
//    leftover tilt error settles in a fraction of a second;
//  - zero velocity, weighted by how still the device is;
//  - compass heading from the magnetometer (magWeight > 0), using only the
//    field's horizontal direction, so the local dip angle does not matter;
//  - barometric height (baroWeight > 0), relative to the start.
model PhoneMotionEKF "Attitude, velocity and height EKF for phone motion sensors"
  pure function Rates "Covariance rate and error-state correction rate"
    input Real P[10,10];
    input Real R[3,3];
    input Real force[3];
    input Real omega[3];
    input Real velocity[3];
    input Real gravity;
    input Real gravityInformation "Gravity weight over noise density squared";
    input Real velocityInformation "Stationarity over noise density squared";
    input Real headingInformation "Compass weight over noise density squared";
    input Real headingInnovation "Measured minus predicted heading, rad";
    input Real heightInformation "Barometer weight over noise density squared";
    input Real heightInnovation "Barometric minus estimated height, m";
    input Real noise[10] "Process noise density squared, error order";
    output Real dP[10,10];
    output Real dx[10];
  protected
    Real F[10,10];
    Real H[3,10];
    Real h[10] "Heading Jacobian: world yaw error from dtheta";
    Real information[10,10];
    Real gb[3];
    Real residual[10];
    Real raw[10,10];
  algorithm
    // Predicted gravity reaction in body coordinates: R^T * {0,0,g}.
    gb := gravity*{R[3,1],R[3,2],R[3,3]};
    F := fill(0.0,10,10);
    // dv' = -R*skew(force)*dtheta
    F[1:3,4:6] := -R*[0.0,-force[3],force[2]; force[3],0.0,-force[1]; -force[2],force[1],0.0];
    // dtheta' = -skew(omega)*dtheta - dbg
    F[4:6,4:6] := -[0.0,-omega[3],omega[2]; omega[3],0.0,-omega[1]; -omega[2],omega[1],0.0];
    F[4:6,7:9] := -identity(3);
    // dz' = dv_z
    F[10,3] := 1.0;
    // Gravity measurement Jacobian: h = Exp(-dtheta)*gb, so dh/dtheta = skew(gb).
    H := fill(0.0,3,10);
    H[1:3,4:6] := [0.0,-gb[3],gb[2]; gb[3],0.0,-gb[1]; -gb[2],gb[1],0.0];
    // World yaw error: R_true = Exp(R*dtheta)*R, so it is row 3 of R times dtheta.
    h := fill(0.0,10);
    h[4:6] := {R[3,1],R[3,2],R[3,3]};
    information := gravityInformation*transpose(H)*H;
    for i in 1:10 loop
      for j in 1:10 loop
        information[i,j] := information[i,j]+headingInformation*h[i]*h[j];
      end for;
    end for;
    for i in 1:3 loop
      information[i,i] := information[i,i]+velocityInformation;
    end for;
    information[10,10] := information[10,10]+heightInformation;
    residual := gravityInformation*transpose(H)*(force-gb)+headingInformation*headingInnovation*h;
    residual[1:3] := residual[1:3]-velocityInformation*velocity;
    residual[10] := residual[10]+heightInformation*heightInnovation;
    raw := F*P+P*transpose(F)-P*information*P;
    for i in 1:10 loop
      raw[i,i] := raw[i,i]+noise[i];
    end for;
    dP := 0.5*(raw+transpose(raw));
    dx := P*residual;
  end Rates;

  parameter Real gravity(unit="m/s2") = 9.81;
  parameter Real accelTimeConstant(unit="s", min=1e-6) = 0.01
    "Accelerometer prefilter; short, because the EKF does the smoothing";
  parameter Real gyroNoise = 0.01
    "Gyro white noise density, rad/s/sqrt(Hz); covers phone sample jitter";
  parameter Real gyroRateNoise = 0.02
    "Extra gyro noise density per rad/s of rotation: fast turns carry scale, timing and range errors, which must not be learned as bias";
  parameter Real gyroBiasWalk = 2e-4
    "Gyro bias random walk, rad/s2/sqrt(Hz)";
  parameter Real accelNoise = 0.15
    "Accelerometer white noise density in velocity propagation, m/s2/sqrt(Hz)";
  parameter Real gravityNoise = 1.0
    "Gravity-reference noise density while moving, m/s2/sqrt(Hz)";
  parameter Real stillGravityNoise = 0.1
    "Gravity-reference noise density while still, m/s2/sqrt(Hz)";
  parameter Real stillTimeConstant(unit="s", min=1e-6) = 0.1
    "How long the device must be still before it counts as still";
  parameter Real accelGate(unit="m/s2", min=1e-6) = 0.6
    "Specific-force error from g that halves the gravity correction";
  parameter Real zeroVelocityNoise = 0.25
    "Zero-velocity pseudo-measurement noise density, m/s/sqrt(Hz)";
  parameter Real stationaryAccel(unit="m/s2", min=1e-6) = 0.25
    "Specific-force error from g tolerated while still";
  parameter Real stationaryRate(unit="rad/s", min=1e-6) = 0.08
    "Angular rate tolerated while still";
  parameter Real headingNoise = 0.15
    "Compass heading noise density, rad/sqrt(Hz); phone compasses see local magnetic disturbances";
  parameter Real heightNoise = 0.4
    "Barometric height noise density, m/sqrt(Hz)";
  parameter Real heightWalk = 0.01
    "Height process noise density, m/sqrt(s)";
  parameter Real initialRoll(unit="rad") = 0.0
    "Initial roll; a host may set it from the first accelerometer sample";
  parameter Real initialPitch(unit="rad") = 0.0
    "Initial pitch; a host may set it from the first accelerometer sample";
  parameter Real initialYaw(unit="rad") = 0.0
    "Initial yaw; a host may set it from the first compass sample";
  parameter Real initialVelocityStd(unit="m/s") = 0.1;
  parameter Real initialAttitudeStd(unit="rad") = 0.1;
  parameter Real initialBiasStd(unit="rad/s") = 0.02;
  parameter Real initialHeadingStd(unit="rad") = 1.0
    "Initial heading uncertainty about world up; small once a host seeds initialYaw from the compass";
  parameter Real initialHeightStd(unit="m") = 0.05;

  input Real accel[3](each unit="m/s2", start={0, 0, 9.81})
    "Specific force in body coordinates";
  input Real gyro[3](each unit="rad/s", each start=0)
    "Angular velocity in body coordinates";
  input Real mag[3](each start=0)
    "Magnetic field in body coordinates, any units";
  input Real magWeight(start=0) "Compass trust, 0 (no compass) to 1";
  input Real baroHeight(unit="m", start=0) "Barometric height relative to the start";
  input Real baroWeight(start=0) "Barometer trust, 0 (no barometer) to 1";

  output Real position[3](each unit="m") "Position in world ENU coordinates";
  output Real velocity[3](each unit="m/s") "Velocity in world ENU coordinates";
  output Real quaternion[4] "Unit quaternion {w,x,y,z}, body to world";
  output Real filteredAccel[3](each unit="m/s2") "Prefiltered specific force";
  output Real filteredGyro[3](each unit="rad/s") "Bias-corrected angular velocity";
  output Real gyroBias[3](each unit="rad/s") "Estimated gyro bias";
  output Real attitudeStd[3](each unit="rad") "Attitude error standard deviations";
  output Real heightStd(unit="m") "Height error standard deviation";
  output Real headingStd(unit="rad") "Heading (about world up) error standard deviation";
  output Real tiltStd(unit="rad") "Tilt (roll and pitch combined) error standard deviation";
  output Real stationarity "1 when still, 0 when moving";
  output Real gravityWeight "1 when the accelerometer reads only gravity";
  output Real headingInnovation(unit="rad") "Compass minus estimated heading";
protected
  // World up in body coordinates at the start: the heading-error direction.
  parameter Real up0[3] = {-sin(initialPitch), cos(initialPitch)*sin(initialRoll), cos(initialPitch)*cos(initialRoll)};
  parameter Real headingSpread[3,3] = (initialHeadingStd^2-initialAttitudeStd^2)*[up0]*transpose([up0]);
  Real p[3](each start=0.0, each fixed=true);
  Real v[3](each start=0.0, each fixed=true);
  // ZYX: yaw about z, then pitch about y, then roll about x.
  Real q[4](start={cos(initialYaw/2)*cos(initialPitch/2)*cos(initialRoll/2)+sin(initialYaw/2)*sin(initialPitch/2)*sin(initialRoll/2),
    cos(initialYaw/2)*cos(initialPitch/2)*sin(initialRoll/2)-sin(initialYaw/2)*sin(initialPitch/2)*cos(initialRoll/2),
    cos(initialYaw/2)*sin(initialPitch/2)*cos(initialRoll/2)+sin(initialYaw/2)*cos(initialPitch/2)*sin(initialRoll/2),
    sin(initialYaw/2)*cos(initialPitch/2)*cos(initialRoll/2)-cos(initialYaw/2)*sin(initialPitch/2)*sin(initialRoll/2)}, each fixed=true);
  Real bg[3](each start=0.0, each fixed=true);
  Real f[3](start=gravity*{-sin(initialPitch), cos(initialPitch)*sin(initialRoll),
    cos(initialPitch)*cos(initialRoll)}, each fixed=true);
  Real P[10,10](start=diagonal(cat(1, fill(initialVelocityStd^2,3), fill(initialAttitudeStd^2,3),
    fill(initialBiasStd^2,3), {initialHeightStd^2}))
    +[fill(0.0,3,10); fill(0.0,3,3), headingSpread, fill(0.0,3,4); fill(0.0,4,10)], each fixed=true);
  Real qn[4];
  Real R[3,3];
  Real omega[3];
  Real forceError;
  Real stillNow "1 when this instant looks still";
  Real still(start=0.0, fixed=true) "stillNow, smoothed";
  Real magWorld[3];
  Real horizontal "Horizontal share of the field, 0 to 1";
  Real dP[10,10];
  Real dx[10];
equation
  der(f) = (accel-f)/accelTimeConstant;
  omega = gyro-bg;
  qn = q/sqrt(q*q);
  R = [1-2*(qn[3]^2+qn[4]^2), 2*(qn[2]*qn[3]-qn[1]*qn[4]), 2*(qn[2]*qn[4]+qn[1]*qn[3]);
       2*(qn[2]*qn[3]+qn[1]*qn[4]), 1-2*(qn[2]^2+qn[4]^2), 2*(qn[3]*qn[4]-qn[1]*qn[2]);
       2*(qn[2]*qn[4]-qn[1]*qn[3]), 2*(qn[3]*qn[4]+qn[1]*qn[2]), 1-2*(qn[2]^2+qn[3]^2)];
  forceError = sqrt(f*f)-gravity;
  gravityWeight = 1/(1+(forceError/accelGate)^2);
  // A swing passes through moments that look still, so require it to last.
  stillNow = exp(-(forceError/stationaryAccel)^2-(omega*omega)/stationaryRate^2);
  der(still) = (stillNow-still)/stillTimeConstant;
  stationarity = stillNow*still;
  // The field seen through the estimated attitude should point north (+y):
  // its east component, as an angle, is the heading error.
  magWorld = R*mag;
  horizontal = (magWorld[1]^2+magWorld[2]^2)/(mag*mag+1e-12);
  headingInnovation = atan2(magWorld[1], magWorld[2]);
  (dP,dx) = Rates(P,R,f,omega,v,gravity,
    gravityWeight/gravityNoise^2+stationarity/stillGravityNoise^2,
    stationarity/zeroVelocityNoise^2,
    magWeight*horizontal*gravityWeight/headingNoise^2, headingInnovation,
    baroWeight/heightNoise^2, baroHeight-p[3],
    cat(1, fill(accelNoise^2,3), fill(gyroNoise^2+gyroRateNoise^2*(gyro*gyro),3), fill(gyroBiasWalk^2,3), {heightWalk^2}));
  der(P) = dP;

  der(p) = v+{0.0,0.0,dx[10]};
  der(v) = R*f-{0.0,0.0,gravity}+dx[1:3];
  // Right-local attitude correction enters as an extra body rate; the last
  // term pulls the quaternion back to unit length.
  der(q[1]) = -(q[2]*(omega[1]+dx[4])+q[3]*(omega[2]+dx[5])+q[4]*(omega[3]+dx[6]))/2+(1-q*q)*q[1];
  der(q[2]) = (q[1]*(omega[1]+dx[4])+q[3]*(omega[3]+dx[6])-q[4]*(omega[2]+dx[5]))/2+(1-q*q)*q[2];
  der(q[3]) = (q[1]*(omega[2]+dx[5])-q[2]*(omega[3]+dx[6])+q[4]*(omega[1]+dx[4]))/2+(1-q*q)*q[3];
  der(q[4]) = (q[1]*(omega[3]+dx[6])+q[2]*(omega[2]+dx[5])-q[3]*(omega[1]+dx[4]))/2+(1-q*q)*q[4];
  der(bg) = dx[7:9];

  position = p;
  velocity = v;
  quaternion = qn;
  filteredAccel = f;
  filteredGyro = omega;
  gyroBias = bg;
  attitudeStd = {sqrt(max(P[4,4],0.0)), sqrt(max(P[5,5],0.0)), sqrt(max(P[6,6],0.0))};
  heightStd = sqrt(max(P[10,10],0.0));
  // World up in body coordinates picks the heading part of the attitude covariance.
  headingStd = sqrt(max({R[3,1],R[3,2],R[3,3]}*P[4:6,4:6]*{R[3,1],R[3,2],R[3,3]},0.0));
  tiltStd = sqrt(max(P[4,4]+P[5,5]+P[6,6]-headingStd^2,0.0));

  annotation (experiment(StopTime=10, Interval=0.01, Tolerance=1e-8));
end PhoneMotionEKF;
