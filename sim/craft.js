// The two stages, the tower and the ground. Metres, kilograms, newtons, seconds, radians.
// Site axes: +x east, +y up, -z north. The origin is on the ground under the catch point.
// Body axes: +y nose, +x and +z across. Many of these numbers are estimates, not published figures.
export const STEP = 0.01;
export const CONTROL_EVERY = 2;                       // the controller runs every second step: 50 times a second
export const G = 9.81;

export const ENGINE = {
  thrust: 2.45e6,                                     // at full throttle, near sea level
  min_throttle: 0.4,
  start_delay: 0.55,                                  // from the command to the first thrust
  spool: 0.22,                                        // time constant of thrust following throttle
  exhaust: 3240,                                      // m/s; fuel burnt = thrust / exhaust
  gimbal: 0.2618,                                     // 15 degrees
  gimbal_rate: 0.9,
};

/** Engines in a ring: where each sits along body x and z. */
const ring = (count, out, shift) => Array.from({ length: count }, (_, i) => {
  const a = (2 * Math.PI * (i + shift)) / count;
  return [Math.cos(a) * out, -Math.sin(a) * out];
});

export const CRAFT = {
  booster: {
    length: 72.3, com: 27, pins: 64.3, dry: 245000, fuel: 74400,
    gyration2: 440, roll_gyration2: 21, drag: [330, 150, 330], pressure_centre: -3, fins: 620,
    engines: [...ring(3, 1.05, 0.5), ...ring(10, 2.55, 0.5)],
    catch_height: 63.7,
    start: { position: [75, 2540, 105], velocity: [-23.5, -325, -16], nose: [-0.065, 1, 0.045], belly: false, spread: 60, follow: -0.115 },
  },
  ship: {
    length: 52.1, com: 22, pins: 38, dry: 150000, fuel: 31800,
    gyration2: 226, roll_gyration2: 21, drag: [330, 45, 110], pressure_centre: 1.5, fins: 2600,
    engines: ring(3, 1, 0),
    catch_height: 89.9,
    start: { position: [-65, 1471, 40], velocity: [3, -104.4, -6], nose: [0.7071, -0.01, 0.7071], belly: true, spread: 45, follow: -0.05 },
  },
};

/** The tower stands behind the catch point and opens this way. */
export const OPEN_SIDE = [Math.SQRT1_2, 0, Math.SQRT1_2];
export const ACROSS = [Math.SQRT1_2, 0, -Math.SQRT1_2];
/** Hull radius of both stages. */
export const HULL = 4.5;
/** Upright boxes a stage can hit: the middle and half size along x and z, turned by yaw about the vertical, and how high. */
export const SOLIDS = [
  { name: "the tower", at: [-23 * Math.SQRT1_2, -23 * Math.SQRT1_2], half: [4.5, 4.5], yaw: -Math.PI / 4, top: 146 },
  { name: "the other tower", at: [330, -40], half: [4.5, 4.5], yaw: (200 * Math.PI) / 180, top: 146 },
  { name: "the tanks", at: [-97.5, -97], half: [39.2, 51.7], yaw: 0, top: 10 },
  { name: "the tanks", at: [-96.5, -123.5], half: [24.5, 15], yaw: 0, top: 32 },
  { name: "the tanks", at: [445, -45.5], half: [51.7, 39.2], yaw: 0, top: 10 },
  { name: "the tanks", at: [471.5, -44.5], half: [15, 24.5], yaw: 0, top: 32 },
];
/** Empty ground kept for a stage that cannot be caught: the middle and radius. */
export const ZONES = [{ name: "A", at: [190, 200], radius: 90 }, { name: "B", at: [-190, 150], radius: 90 }];
/** What the arms can hold, measured at the pins as they come down on the rails. */
export const CATCH = { along: 3.5, across: 2, sink: 4, drift: 1.8, lean: (4 * Math.PI) / 180, arms: (3 * Math.PI) / 180 };
export const SET_DOWN = { sink: 6, drift: 3, lean: (12 * Math.PI) / 180 };
/** Nothing may come down inside these circles, however gently. */
export const KEEP_OUT = [
  { name: "the pad", at: [0, 0], radius: 60 }, { name: "the other pad", at: [330, -40], radius: 60 },
  { name: "the people at the fence", at: [62, 190], radius: 38 },
];
/** Wind at height h is the wind at the ground times 1 + h / this. */
export const WIND_SCALE = 3500;
/** Seconds before a flight is called off. */
export const LONGEST = 150;

/** What a controller is told about the vehicle and the place before it starts. */
export function brief(stage) {
  const { start, fuel, ...craft } = CRAFT[stage];
  return structuredClone({
    stage, ...craft, full_fuel: fuel, engine: ENGINE, step: STEP * CONTROL_EVERY, wind_scale: WIND_SCALE,
    open_side: OPEN_SIDE, hull: HULL, catch: CATCH, set_down: SET_DOWN, solids: SOLIDS, zones: ZONES, keep_out: KEEP_OUT,
  });
}
