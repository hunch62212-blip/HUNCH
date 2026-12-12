// Sensors: IMU, sun sensor, encoders, visual odometry, one nose camera (hazards + fiducials), 3 time-of-flight range sensors.
import { assumed, vals } from './types.ts';
import { DEG } from './units.ts';

export const SENSORS = {
  gyroNoise: assumed(0.0004, 'rad/s', 'gyro white noise per sample (V1)'),
  gyroBias: assumed(1.5e-5, 'rad/s', 'initial bias sigma (V1)'),
  gyroBiasWalk: assumed(1e-6, 'rad/s/sqrt(s)', 'bias random walk (V1)'),
  tiltNoise: assumed(0.0009, 'rad', 'accelerometer tilt noise (V1)'),
  sunNoise: assumed(0.004, 'rad', 'sun sensor azimuth noise (V1)'),
  sunRate: assumed(1, 'Hz', 'sun sensor rate'),
  encoderCounts: assumed(4096, 'counts/rev', 'wheel resolver resolution'),
  voNoiseRel: assumed(0.005, '-', 'visual odometry speed noise, fraction of speed'),
  voNoiseAbs: assumed(0.005, 'm/s', 'visual odometry speed noise floor'),
  voRate: assumed(4, 'Hz', 'visual odometry rate (monocular, wheel-odometry scaled)'),
  voBetaSigma: assumed(0.3 * DEG, 'rad', 'visual odometry ground-track (crab) angle noise per fix'),
  // One nose camera (no LiDAR, no stereo pair): hazards from depth-from-motion on the vision computer, fiducials from
  // the same images; three short-range time-of-flight sensors watch the left, right and rear flanks.
  camHfov: assumed(100 * DEG, 'rad', 'single wide-angle nose camera HFOV'),
  camHeight: assumed(5, 'm', 'lens above nominal ground, at deck top + 0.5 m'),
  camAspect: assumed(16 / 9, '-', 'rectilinear sensor aspect ratio'),
  nightRange: assumed(12, 'm', 'usable depth in the headlamp beam only'),
  lampHalfAngle: assumed(0.55, 'rad', 'headlamp cone in the rover model'),
  tofHeight: assumed(0.55, 'm', 'lower proximity mounts at wheel hub height'),
  tofHalfAngle: assumed(6 * DEG, 'rad', 'half width of each short-range beam'),
  camTilt: assumed(-12 * DEG, 'rad', 'camera pitched nose-down (CAD 45_sensors: -12 deg)'),
  hazCamRange: assumed(40, 'm', 'depth-from-motion range at which a rock above climbMax is resolved by one 4K camera 5 m up (about 5 px per 10 cm at 40 m); 25 m was tried and the late swerves at 5 m/s tipped the rover in M6'),
  tofRange: assumed(4, 'm', 'left / right / rear time-of-flight range sensors, full-scale equivalent of the V5 Distance Sensor (2 m on the 1:8 prototype)'),
  fiducialSigma0: assumed(0.004, 'm', 'fiducial lateral sigma at 0 m'),
  fiducialSigmaPerM: assumed(0.0015, 'm/m', 'fiducial lateral sigma growth with range'),
  fiducialYawSigma: assumed(0.15 * DEG, 'rad', 'fiducial yaw sigma'),
  fiducialRange: assumed(30, 'm', 'fiducial detection range'),
  mapCell: assumed(0.5, 'm', 'SLAM height-map cell'),
  mapSize: assumed(256, 'cells', 'rolling map side (128 m)'),
} as const;

export const SN = vals(SENSORS);
