// Sensors: IMU, sun sensor, encoders, visual odometry, LiDAR OS1-32, stereo camera / fiducial.
import { assumed, cited, derived, SRC, vals } from './types.ts';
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
  voRate: assumed(4, 'Hz', 'visual odometry rate (stereo pair)'),
  lidarChannels: cited(32, '-', SRC.OUSTER, 'OS1-32'),
  lidarVfov: cited(42.4 * DEG, 'rad', SRC.OUSTER, '+21.2 .. -21.2 deg (V1 lidarParams)'),
  lidarRange: cited(90, 'm', SRC.OUSTER, '10 % reflectivity, >90 % detection'),
  lidarRate: cited(10, 'Hz', SRC.OUSTER, '1024 x 10 mode'),
  lidarTilt: assumed(-10 * DEG, 'rad', 'head pitched nose-down (V1)'),
  lidarSimCols: assumed(96, '-', 'columns cast per sweep in the sim (of 1024)'),
  lidarSimBeams: assumed(16, '-', 'beams cast per sweep (even/odd interlaced)'),
  lidarNoise: cited(0.03, 'm', SRC.OUSTER, 'range precision 1 sigma'),
  lidarMountX: derived(2.3, 'm', 'V2 envelope: deck top, front-left corner (clear of the module tunnel)'),
  lidarMountY: derived(4.55, 'm', 'deck top + plinth'),
  lidarMountZ: derived(-2.2, 'm', 'outboard of the module envelope'),
  camHfov: cited(90 * DEG, 'rad', SRC.V1, 'stereo pair HFOV'),
  camBaseline: cited(0.18, 'm', SRC.V1),
  camRange: cited(35, 'm', SRC.V1, 'dense depth range'),
  fiducialSigma0: assumed(0.004, 'm', 'fiducial lateral sigma at 0 m'),
  fiducialSigmaPerM: assumed(0.0015, 'm/m', 'fiducial lateral sigma growth with range'),
  fiducialYawSigma: assumed(0.15 * DEG, 'rad', 'fiducial yaw sigma'),
  fiducialRange: assumed(30, 'm', 'fiducial detection range'),
  mapCell: assumed(0.5, 'm', 'SLAM height-map cell'),
  mapSize: assumed(256, 'cells', 'rolling map side (128 m)'),
} as const;

export const SN = vals(SENSORS);
