// Physical mechanisms: wheels and rollers that move FUEL only by touching it.
//
// A mechanism is shafts (each turned by a motor through a gear ratio, or an idler) carrying
// wheels (plain rollers and flex wheels, omni wheels, mecanum wheels), mounted on a frame (a robot's
// rigid body, or the world). FUEL are ordinary rigid bodies in the physics world. Each step, every
// wheel touching a FUEL pushes on it through the foam's squeeze and through friction where the two
// surfaces slide, and the FUEL pushes back just as hard on the wheel (slowing its shaft and its
// motor) and on the frame. Nothing else moves FUEL: no paths, no target speeds, no forces from
// nowhere. Grip, speed, stalls and jams come out of that.
//
//   - Foam (FUEL): the measured spring curve (AndyMark's 2026 Scoring Element Testing Report,
//     constants.js): F = k0 xc (e^(x/xc) - 1) for a FUEL squeezed x between two plates, so a
//     contact that dents one side of it by d pushes F(2d); in series with the wheel's own tread
//     (a 30A flex wheel gives too), with damping set for FUEL's bounce.
//   - Contact solve: soft constraints (the spring and damper integrated implicitly, so stiff
//     foam stays stable at the game's 120 Hz) with Coulomb friction, iterated over every contact
//     at once (projected Gauss-Seidel), each impulse applied to the FUEL (moving and spinning it),
//     to the shaft (about its axis) and to the frame (equal and opposite).
//   - Motors: torque from voltage, back-EMF and the stator current limit (drivetrain.js MOTORS),
//     through the gear ratio, against the shaft's inertia (its wheels plus the motor's rotor seen
//     through the ratio), back-EMF integrated implicitly. A motor controller's velocity loop that a
//     120 Hz step can't hold (one step at the current limit overshoots it) runs at the controller's
//     own 1 kHz inside the step (velLoop).
//   - Omni and mecanum wheels (a heuristic for their little rollers): they grip only along one
//     direction in the contact plane (an omni wheel along its rim, a mecanum wheel at its rollers'
//     45 degrees) and roll freely across it (a little rolling friction).
//   - Surfaces: the fixed parts FUEL touch (floors, rails, plates, from the team's CAD as triangle
//     meshes) push through the same foam and friction, so a FUEL squeezes past a tight spot the
//     way a foam ball does instead of jamming like a rigid one.
//   - Arms: a surface or a wheel carried on a swinging arm (an intake on its pivot) moves with the
//     pivot's shaft, and what it touches pushes back on that shaft (its motor, the arm's inertia,
//     a hard stop it's resting on): a FUEL squeezed under an arm's roller lifts the arm as far as
//     the pivot's motor and the arm's weight let it.
import { FUEL } from '../constants.js';
import { MOTORS } from '../drivetrain.js';
import { DAMAGE } from '../fuelDamage.js';

const R = FUEL.radius, MB = FUEL.mass, TAU = 2 * Math.PI;
const IB = 0.4 * MB * R * R;         // solid foam sphere
// (a contact's twisting friction, _solve: 3 pi / 16 of mu a N, on a sub-stepped mechanism's (a shooter's)
// wheels; TWIST=0 in the environment: none, TWIST=full: its surfaces too (the bores and hoods: 2056's
// stream fell by a quarter in play, its feed up the turret held back), TWIST=all: every mechanism's)
const TWIST_ENV = globalThis.process?.env?.TWIST, TWIST_K = (3 * Math.PI) / 16;
const ZETA = 0.25;                    // foam damping ratio (a free FUEL bounces back ~45%)
const MU_FREE = 0.04;                 // an omni/mecanum wheel's rollers across their free direction
// FUEL on FUEL: their smooth skins (the user) slide on each other (0.3, an estimate; it was 0.6, foam
// gripping foam, which wedged them at single-roller intakes: 1678's and 1690's took 55 and 34 down
// the NEUTRAL ZONE's line at 3 m/s, 62 and 45 at 0.3). MU_FUEL to try others
export const MU_FUEL = Number(globalThis.process?.env?.MU_FUEL ?? 0.3);
const MU_SIDE = 0.3;                  // FUEL on a wheel's side (its plates, hub)
const CARRIED = globalThis.process?.env?.CARRIED !== '0';
const SUBMOTOR = globalThis.process?.env?.SUBMOTOR !== '0';
const FAST = globalThis.process?.env?.FASTSUB !== '0';
// (CURVED=1: every mechanism's wheels meet FUEL as cylinders, a trial; CURVED=0: none, the old way)
const CURVED_ENV = globalThis.process?.env?.CURVED, CURVED = CURVED_ENV === '1' ? true : CURVED_ENV === '0' ? false : undefined;

// ------------------------------------------------------------------ foam
// one contact's dent d (m) -> force (N) and its slope (N/m): the plate test's curve at 2d.
// Past 3.5in of squeeze (the fitted curve's range: 59% of the FUEL's 5.91in, ~390 lb) the foam
// densifies: its cells are crushed shut and what's left is the solid polymer, so it stiffens
// faster than the exponential, without limit as the squeeze nears the densification strain (the
// cellular-solids picture, Gibson & Ashby: stress ~ 1 / (1 - strain / strain_D); strain_D ~0.9
// for a foam of a few percent density). So past 3.5in the curve is the exponential times
// (sD - 3.5in) / (sD - s), sD 90% of the diameter (5.32in): the same force at 3.5in, steeper
// after (4 kN at 4in, 11 kN at 4.5in, 45 kN at 5in), and on in a straight line at its slope past 5in (where it
// would blow up). It used to stop stiffening at 3.5in: its force held at ~1.7 kN however far it
// was squeezed, so a hard enough push put a FUEL through any gap (1114's box: out through the
// 5.3 cm slot along the bottom of its front, squeezed 9.7 cm, as its load packed against it)
const DENSE = { sc: 3.5 * FUEL.stiffen, sD: 0.9 * 2 * FUEL.radius, sMax: 5.0 * 0.0254 };
export function foam(d) {
  const k0 = FUEL.springRate0, xc = FUEL.stiffen, s = Math.max(0, 2 * d);
  if (s <= DENSE.sc) { const e = Math.exp(s / xc); return { F: k0 * xc * (e - 1), k: 2 * k0 * e }; }
  const u = Math.min(s, DENSE.sMax), e = Math.exp(u / xc);
  const g = (DENSE.sD - DENSE.sc) / (DENSE.sD - u), Fe = k0 * xc * (e - 1);
  // (dF/ds: the exponential's slope times g, plus its force times g's slope)
  const dF = k0 * e * g + Fe * g / (DENSE.sD - u);
  return { F: Fe * g + dF * (s - u), k: 2 * dF };
}
// A FUEL pressed by a roller or a bar instead of a flat plate: the plate test's curve is a ball on
// a plane, and a cylinder of radius rc crossing it touches over less of it at the same dent. As a
// foam with next to no sideways spread (each bit of it squeezed by how far the surface has come into
// it there: a Winkler foundation), the dent's footprint is an ellipse, sqrt(2 R d) along the
// cylinder and sqrt(2 Re d) across it (1 / Re = 1 / R + 1 / rc), and every bit squeezed as the
// plane's footprint is at the same place scaled across: the force at any dent is the plane's times
// sqrt(Re / R) = sqrt(rc / (R + rc)). A 3/4in sleeve 0.33, a 1.25in bar 0.42, a 2in roller 0.50, a
// 4in wheel 0.64 (FUEL on FUEL: their contact is the plane between them, as it was).
// A mechanism with curved: true meets FUEL this way. It's the slow handling's (an intake's throat,
// a floor, a tunnel: FUEL pressed over tenths of a second, as the plate test presses them); a
// shooter's wheels squeeze each FUEL in milliseconds, where foam is stiffer than its slow test
// (rate stiffening, not modeled), and they keep the plane's curve their tables were found with.
export function curvature(rc) { return Math.sqrt(rc / (R + rc)); }
// the foam (its force scaled by fs: curvature) in series with a tread of stiffness kt (N/m): the
// total squeeze d splits between them
function squeeze(d, kt, fs = 1) {
  if (!(kt < Infinity)) { const f = foam(d); return { F: f.F * fs, k: f.k * fs }; }
  let xf = d * 0.5;
  for (let i = 0; i < 6; i++) {
    const f = foam(xf), g = fs * f.F - kt * (d - xf), dg = fs * f.k + kt;
    xf = Math.min(d, Math.max(0, xf - g / dg));
  }
  const f = foam(xf);
  return { F: fs * f.F, k: 1 / (1 / (fs * f.k) + 1 / kt) };
}

// ------------------------------------------------------------------ motors
export class Motor {
  // type: a MOTORS key; count: motors on the shaft; ratio: motor turns per output turn;
  // eff: the drive's efficiency on torque; statorLimit, supplyLimit (A, per motor; the supply
  // current is the stator current times the fraction of the battery's voltage applied, the
  // back-EMF plus the winding's drop: it binds near full speed, not at a stall)
  constructor(type, { count = 1, ratio = 1, eff = 0.9, statorLimit = 60, supplyLimit = Infinity } = {}) {
    const m = MOTORS[type];
    if (!m) throw new Error('no motor ' + type);
    Object.assign(this, { type, count, ratio, eff, statorLimit, supplyLimit, m });
    this.Rm = m.V / m.stallCurrent;
    this.kT = m.stallTorque / m.stallCurrent;
    this.kV = m.free / (m.V - m.freeCurrent * this.Rm);
    this.J = count * (m.rotorInertia || 3e-5) * ratio * ratio; // the rotors, seen at the output
    this.current = 0;
  }
  // output torque at output speed w (rad/s), duty cmd (-1..1), battery V; and whether it's at
  // the current limit (then the torque doesn't fall with speed)
  torque(w, cmd, V = 12) {
    const Eb = (w * this.ratio) / this.kV, I = (cmd * V - Eb) / this.Rm;
    // the supply limit: I (Eb + I Rm) / V <= supplyLimit (in the direction it's driving)
    const e = Math.sign(I) * Eb, Isup = this.supplyLimit * V;
    const cap = Math.min(this.statorLimit, Isup < Infinity ? (-e + Math.sqrt(e * e + 4 * this.Rm * Isup)) / (2 * this.Rm) : Infinity);
    const lim = Math.abs(I) > cap;
    const Ic = lim ? Math.sign(I) * cap : I;
    this.current = Ic * this.count;
    this.limited = lim;
    return { tau: this.count * this.kT * Ic * this.ratio * this.eff, limited: lim };
  }
  // how fast the torque falls with output speed when it's not current limited (N·m per rad/s)
  get slope() { return (this.count * this.kT * this.ratio * this.ratio * this.eff) / (this.kV * this.Rm); }
  // free speed at the output (rad/s)
  get freeSpeed() { return this.m.free / this.ratio; }
}

export class Shaft {
  // motor: a Motor, or null for an idler (or a shaft of a Train); inertia: what turns with the
  // shaft (kg·m²: its wheels, pulleys, hex shaft), the motor's rotors are added; drag: bearing
  // and belt friction (N·m·s)
  // friction: its bearings' running torque (N·m, Coulomb: the same at any speed, and holding it
  // still against anything less; 0, the default, for none)
  constructor({ name = '', motor = null, inertia = 5e-5, drag = 2e-4, friction = 0 } = {}) {
    Object.assign(this, { name, motor, inertia, drag, friction });
    this._p0 = 0; this._acc = 0; this._B = 0; // (the bearings' friction over the step: integrate)
    this._omega = 0;
    this.cmd = 0;
    this.train = null; // on a Train: it turns at k x the train's speed
    this.k = 1;
    this.lo = -Infinity; this.hi = Infinity; // (a hard stop it's against: stop())
    this._free = 0;
    this.load = 0; // a steady torque on it besides its motor's (N·m: an arm's weight), in integrate
    this.vel = null; // (its controller's velocity loop, in place of cmd: integrate)
  }
  // Against a hard stop this step (an arm down on its stop): its speed can't go below lo or above
  // hi (rad/s; 0 on the stop's side), the stop taking whatever would push it on through. The speed
  // it would have had without the stop is kept, so what pushes it back off the stop has to undo
  // what pushed it into it first (a FUEL lifting an arm off its stop lifts its weight and its
  // motor's push too). Set before each step; stop() with no bounds frees it.
  stop(lo = -Infinity, hi = Infinity) { this.lo = lo; this.hi = hi; this._free = this._omega; this._omega = Math.min(hi, Math.max(lo, this._omega)); }
  get omega() { return this.train ? this.train.omega * this.k : this._omega; }
  set omega(v) { if (this.train) this.train.omega = v / this.k; else this._omega = v; }
  // the inertia felt turning this shaft (on a train: the whole train's, seen through its ratio)
  get J() { return this.train ? this.train.J / (this.k * this.k) : this.inertia + (this.motor ? this.motor.J : 0); }
  // an angular impulse about its axis (N·m·s)
  impulse(L) {
    if (this.train) this.train.omega += (L * this.k) / this.train.J;
    else if (this._B > 0) this._fric(this._acc += L);
    else if (this.lo === -Infinity && this.hi === Infinity) this._omega += L / this.J;
    else { this._free += L / this.J; this._omega = Math.min(this.hi, Math.max(this.lo, this._free)); }
  }
  // Its motor controller's velocity loop (vel: velLoop, below) in place of the plain duty in cmd
  // (null, the default)
  // the motor's step, with back-EMF taken implicitly
  // (slice: { t0, T }, this is the part of a step T long from t0 on: velLoop)
  integrate(dt, V = 12, slice = null) {
    if (this.train) return;
    const J = this.J;
    if (this.vel && this.motor) velLoop(this, dt, (h) => this._drive(h, V, J), slice);
    else this._drive(dt, V, J);
    // (against a stop: it takes what would drive the shaft on into it)
    if (this.lo !== -Infinity || this.hi !== Infinity) { this._free = this._omega; this._omega = Math.min(this.hi, Math.max(this.lo, this._omega)); }
    // (its bearings' friction: up to friction x dt of angular impulse against whichever way the
    // step's momentum, its own and what the contacts give it, would turn it; it stays still if
    // that's all there is, so a FUEL pressed on it meets a fixed face until it's pushed past it)
    if (this.friction > 0 && this.lo === -Infinity && this.hi === Infinity) {
      this._p0 = this._omega * J; this._acc = 0; this._B = this.friction * dt;
      this._fric(0);
    } else this._B = 0;
  }
  _fric(acc) { const p = this._p0 + acc; this._omega = (Math.sign(p) * Math.max(0, Math.abs(p) - this._B)) / this.J; }
  _drive(dt, V, J) {
    // (no motor, or one in coast: its windings open, it only drags)
    if (!this.motor || this.cmd === null) {
      this._omega = (this._omega + (dt * this.load) / J) / (1 + (dt * this.drag) / J);
      if (this.motor) this.motor.current = 0;
    } else {
      const { tau, limited } = this.motor.torque(this._omega, this.cmd, V);
      const kd = limited ? 0 : this.motor.slope;
      this._omega = (J * this._omega + dt * (tau + this.load + kd * this._omega)) / (J + dt * (kd + this.drag));
    }
  }
}

// A motor controller's velocity loop on a Shaft or a Train (its vel), closed on the controller at
// its own rate (rate Hz: a Talon FX's 1 kHz) rather than once a step: vel = { target (rad/s of the
// shaft's or the train's own speed), kV, kP, kS (volts per rotation/s of the loop's units, as CTRE's
// VelocityVoltage: kS x the target's sign), lo, hi (the volts it's held to: lo 0 for a loop that
// never reverses), per (the loop's rotations per radian of the shaft's or train's turn: its motor
// rotations by default; a train's loop on one of its rollers, k / 2 pi), rate }. Each of the
// controller's periods in the step it sets cmd (over 12 V) from the speed then, and drive(h) runs
// the motor that long (cmd is left at the last one's duty). Closed once a 120 Hz step instead, a
// stiff motor on a light load overshoots: G = dt x (its torque per volt) x kP (volts per rad/s) /
// J, the speed a step at the current limit gains over the error band that puts it there; past 1
// each step's correction overshoots, past 2 it chatters at its limits step to step. 4414's Dye
// Rotor (an X60 through 36.4:1, 0.13 kg·m² with its rotor; G 2.0) gains 0.53 rps a step at its
// 80 A limit, so settling from feeding (2.25 rps) to agitating (-0.15) it chattered +0.08 / -0.45
// rps step to step at +-80 A for a second or more. 1678's tunnel (two X60s on six 1.2in rollers, kP
// 1.75 V per top-roller rps; G 2.5) swung between driving at ~60 A and braking at 60-120 A every
// step or two while it fed; 604's serializer rollers (an X60 on a light train; G 1.1), kicked by
// FUEL, between their 60 A supply limit and braking, up to 13 steps running. (Every other loop on
// the physical robots is at G 0.7 or under: one a step is as good)
function velLoop(a, dt, drive, slice = null) {
  const { target, kV, kP, kS = 0, lo = -12, hi = 12, per = a.motor.ratio / TAU, rate = 1000 } = a.vel;
  const tgt = target * per, set = () => {
    const volts = kV * tgt + kP * (tgt - a.omega * per) + kS * Math.sign(tgt);
    a.cmd = Math.min(1, Math.max(-1, Math.min(hi, Math.max(lo, volts)) / 12));
  };
  if (!slice) {
    const n = Math.max(1, Math.ceil(dt * rate));
    for (let i = 0; i < n; i++) { set(); drive(dt / n); }
    return;
  }
  // (a slice [t0, t0 + dt] of a step T long, its contacts sub-stepped: the controller's periods the
  // same as a whole step's, T / ceil(T rate), each set at its start, the motor run through the slice)
  const { t0, T } = slice, n = Math.max(1, Math.ceil(T * rate)), p = T / n, t1 = t0 + dt;
  for (let t = t0; t < t1 - 1e-12;) {
    const i = Math.floor(t / p + 1e-9), end = Math.min(t1, (i + 1) * p);
    if (Math.abs(t - i * p) < 1e-9) set();
    drive(end - t);
    t = end;
  }
}

// A gear train: one motor turning several shafts through belts, chain and gears at fixed ratios
// (8793's conveyor and intake rollers all run off one Kraken X60). It has one speed, the motor's
// output: each shaft turns at its k times that, the rotor's and every shaft's inertia move
// together, and a FUEL dragging on any one roller slows them all. More motors can be geared into
// it (couple: 8793's two X44s, locked to its X60 through their 90-degree gearboxes), each with its
// own command and current limits; their torques add.
export class Train {
  // motor: a Motor (its own ratio: a gearbox on it); shafts: [[Shaft, k], ...], k: the shaft's
  // turns per turn of the motor's output (the belt/gear ratios along the way multiplied)
  constructor({ name = '', motor, shafts = [] } = {}) {
    Object.assign(this, { name, motor });
    this.omega = 0;
    this.cmd = 0;
    this.shafts = [];
    this.coupled = [];
    this.vel = null; // (its controller's velocity loop, in place of cmd: integrate)
    for (const [s, k] of shafts) this.add(s, k);
  }
  add(s, k) { s.train = this; s.k = k; this.shafts.push(s); return s; }
  // another motor geared in, turning k times the main motor's output; set its .cmd (null: coast)
  couple(motor, k) { const m = { motor, k, cmd: 0 }; this.coupled.push(m); return m; }
  get J() { return this.motor.J + this.coupled.reduce((a, m) => a + m.motor.J * m.k * m.k, 0) + this.shafts.reduce((a, s) => a + s.inertia * s.k * s.k, 0); }
  get drag() { return this.shafts.reduce((a, s) => a + s.drag * s.k * s.k, 0); }
  // (vel: its main motor's controller's velocity loop in place of cmd, as a Shaft's: velLoop)
  integrate(dt, V = 12, slice = null) {
    const J = this.J;
    if (this.vel) velLoop(this, dt, (h) => this._drive(h, V, J), slice);
    else this._drive(dt, V, J);
  }
  _drive(dt, V, J) {
    // each motor's torque at its own speed, seen at the main motor's output; the ones that
    // aren't current limited fall off with speed (taken implicitly); a coasting one does nothing
    let tau = 0, kd = 0;
    for (const { motor, k, cmd } of [{ motor: this.motor, k: 1, cmd: this.cmd }, ...this.coupled]) {
      if (cmd === null) { motor.current = 0; continue; }
      const r = motor.torque(this.omega * k, cmd, V);
      tau += k * r.tau;
      if (!r.limited) kd += k * k * motor.slope;
    }
    this.omega = (J * this.omega + dt * (tau + kd * this.omega)) / (J + dt * (kd + this.drag));
  }
}

// Wheels side by side on one axle (a stack of flex wheels, compliant wheels between mecanums) make
// one tread: where one's edge meets the next's, a FUEL rolling across meets the next wheel's
// tread, not an edge. Met each on its own, a FUEL off the middle of the stack was pressed by the
// inner wheel's edge too, at a slant out toward the side it was already on (12-13 N sideways at
// 341's uptake, from each of its two stacks of two 1in flex wheels, where the tread's push was
// ~100 N): a FUEL a little off the middle went further off, into the turret 15-20 mm off its
// axis, and on into the hood's side plates. abutting() marks each wheel's sides that another
// wheel's tread continues (coaxial, about the same radius, their faces within 1 mm), and the
// contacts leave those edges and sides out (EDGES=1: as it was)
const EDGES_ALL = globalThis.process?.env?.EDGES === '1';
export function abutting(wheels) {
  for (const w of wheels) w.covered ??= [false, false];
  if (EDGES_ALL) return;
  for (const a of wheels) for (const b of wheels) {
    if (a === b || Math.abs(a.radius - b.radius) > 0.004 || Math.abs(dot(a.axis, b.axis)) < 0.999) continue;
    if (a.pivotShaft !== b.pivotShaft) continue; // (both on the frame, or both on the same arm)
    const d = sub(b.center, a.center), s = dot(d, a.axis);
    if (len(sub(d, mul(a.axis, s))) > 0.002 || Math.abs(Math.abs(s) - (a.width + b.width) / 2) > 0.001) continue;
    a.covered[s > 0 ? 1 : 0] = true;
  }
}

export class Wheel {
  // shaft: the Shaft it's on; center, axis: in the frame's coordinates (m; axis a unit vector);
  // radius, width (m); kind: 'plain' | 'omni' | 'mecanum'; mecanum: its rollers' angle (deg,
  // the sign is the hand); mu: friction against FUEL; tread: the tread's stiffness (N/m;
  // Infinity for a hard wheel)
  constructor({ name = '', shaft, center, axis, radius, width, kind = 'plain', mecanum = 45, mu = 1.0, tread = Infinity }) {
    const n = Math.hypot(...axis);
    Object.assign(this, { name, shaft, center, axis: axis.map((v) => v / n), radius, width, kind, mecanum, mu, tread });
  }
  // a wheel on a swinging arm (an intake's roller, the arm on its pivot): it still turns on its
  // own shaft, and it's carried round the pivot's shaft too. A FUEL it touches feels the wheel's
  // axle moving with the arm, and pushes back on the pivot (its motor, the arm's inertia, a stop):
  // squeezed under the roller, it lifts the arm. pivot, axis: a point on the pivot's axis and its
  // direction, in the frame's coordinates (center stays where the arm is now: pose it each step).
  onPivot(shaft, pivot, axis = [0, 0, 1]) { Object.assign(this, { pivotShaft: shaft, pivot, pivotAxis: axis }); return this; }
}

// ------------------------------------------------------------------ small vector helpers
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const norm = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
// rotate v by the inverse of unit quaternion q
const qrotInv = (q, v) => qrot({ x: -q.x, y: -q.y, z: -q.z, w: q.w }, v);
// rotate v by unit quaternion q
function qrot(q, v) {
  const u = [q.x, q.y, q.z], s = q.w;
  const t = mul(cross(u, v), 2);
  return add(add(v, mul(t, s)), cross(u, t));
}

// the frame fr ({ p, q, v, w, com }) tau s on, moving as it is: turned w tau about its center of
// mass, which moves v tau
function frameAt(fr, tau) {
  const a = mul(fr.w, tau), ang = len(a), s = ang > 1e-12 ? Math.sin(ang / 2) / ang : 0.5;
  const dq = { x: a[0] * s, y: a[1] * s, z: a[2] * s, w: Math.cos(ang / 2) }, q0 = fr.q;
  const q = {
    x: dq.w * q0.x + dq.x * q0.w + dq.y * q0.z - dq.z * q0.y,
    y: dq.w * q0.y - dq.x * q0.z + dq.y * q0.w + dq.z * q0.x,
    z: dq.w * q0.z + dq.x * q0.y - dq.y * q0.x + dq.z * q0.w,
    w: dq.w * q0.w - dq.x * q0.x - dq.y * q0.y - dq.z * q0.z,
  };
  const com = add(fr.com, mul(fr.v, tau));
  return { p: add(com, qrot(dq, sub(fr.p, fr.com))), q, v: fr.v, w: fr.w, com };
}

// a fixed surface's stand-in for a shaft: it doesn't turn and takes any impulse
const FIXED = { omega: 0, J: Infinity, impulse() {} };
// what a FUEL touching another FUEL touches
const OTHER_FUEL = { wh: { name: 'FUEL', kind: 'plain', shaft: FIXED }, a: [0, 0, 1] };

// A fixed surface FUEL can touch: a triangle mesh (vertices: flat [x, y, z, ...] in m, indices:
// flat triangles), placed on the frame at pos, turned yaw (rad) about the vertical and then
// pitched roll (rad) about its own z (setPose: a turret turns, an intake arm swings), with
// friction mu against FUEL. Hard: the foam does all the giving.
export class Surface {
  // tread: how stiff the surface itself is where a FUEL presses it (N/m; Infinity for a hard one,
  // less for a foam bumper, which gives with the FUEL)
  constructor({ name = '', vertices, indices, mu = 0.3, pos = [0, 0, 0], yaw = 0, roll = 0, cell = 0.08, tread = Infinity }) {
    Object.assign(this, { name, mu, cell, kind: 'plain', tread, shaft: FIXED });
    this.setPose(pos, yaw, roll);
    // (no zero-area triangles: a mesh welded to a grid can collapse one to a line or a point, and
    // its contact normal would be NaN)
    indices = Array.from({ length: indices.length / 3 }, (_, t) => t).filter((t) => {
      const a = indices[t * 3] * 3, b = indices[t * 3 + 1] * 3, c = indices[t * 3 + 2] * 3, V = vertices;
      const ux = V[b] - V[a], uy = V[b + 1] - V[a + 1], uz = V[b + 2] - V[a + 2], vx = V[c] - V[a], vy = V[c + 1] - V[a + 1], vz = V[c + 2] - V[a + 2];
      return Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx) > 1e-12;
    }).flatMap((t) => [indices[t * 3], indices[t * 3 + 1], indices[t * 3 + 2]]);
    const n = indices.length / 3;
    const T = (this.tri = new Float64Array(n * 9));
    for (let t = 0; t < n; t++) for (let k = 0; k < 3; k++) for (let j = 0; j < 3; j++) T[t * 9 + k * 3 + j] = vertices[indices[t * 3 + k] * 3 + j];
    // each triangle's plane (unit normal, offset), for a quick no
    const P = (this.plane = new Float64Array(n * 4));
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (let t = 0; t < n; t++) {
      const o = t * 9;
      const ux = T[o + 3] - T[o], uy = T[o + 4] - T[o + 1], uz = T[o + 5] - T[o + 2];
      const vx = T[o + 6] - T[o], vy = T[o + 7] - T[o + 1], vz = T[o + 8] - T[o + 2];
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const l = Math.hypot(nx, ny, nz) || 1;
      nx /= l; ny /= l; nz /= l;
      P[t * 4] = nx; P[t * 4 + 1] = ny; P[t * 4 + 2] = nz; P[t * 4 + 3] = nx * T[o] + ny * T[o + 1] + nz * T[o + 2];
      for (let k = 0; k < 3; k++) for (let j = 0; j < 3; j++) { lo[j] = Math.min(lo[j], T[o + k * 3 + j]); hi[j] = Math.max(hi[j], T[o + k * 3 + j]); }
    }
    // and its bounds
    const B = (this.box = new Float64Array(n * 6));
    for (let t = 0; t < n; t++) for (let j = 0; j < 3; j++) {
      B[t * 6 + j] = Math.min(T[t * 9 + j], T[t * 9 + 3 + j], T[t * 9 + 6 + j]);
      B[t * 6 + 3 + j] = Math.max(T[t * 9 + j], T[t * 9 + 3 + j], T[t * 9 + 6 + j]);
    }
    this.lo = lo.map((v) => v - R); this.hi = hi.map((v) => v + R);
    // Where in the mesh to look: a tree of boxes over the triangles' bounds (a bounding volume
    // hierarchy), so a FUEL's query visits the few triangles near it. The faces it touches are
    // taken in the order a grid of cells (cell m) over the bounds would list them: cell by cell (x,
    // then y, then z) over the cells the FUEL's box covers, each cell's triangles by index, each
    // triangle at the first cell it's in. That order decides which faces merge (touches), and it
    // was a grid that found them before: 9x fewer triangles looked at for the same contacts to the
    // bit. (g0, gn: the grid; cell0: each triangle's first cell along x, y, z)
    const g0 = (this.g0 = lo.map((v) => Math.floor((v - R) / cell)));
    this.gn = hi.map((v, j) => Math.floor((v + R) / cell) - g0[j] + 1);
    const cell0 = (this.cell0 = new Int32Array(n * 3));
    for (let t = 0; t < n; t++) for (let j = 0; j < 3; j++) cell0[t * 3 + j] = Math.floor(Math.min(T[t * 9 + j], T[t * 9 + 3 + j], T[t * 9 + 6 + j]) / cell) - g0[j];
    this._buildTree(n);
    this.q = new Float64Array(3);
  }
  // the tree: nodes' boxes in nodeBox (6 each: lo, hi), and in nodeA / nodeB either the two
  // children (nodeB >= 0) or a leaf's run of triangles in order (nodeA its start in leafTri,
  // -1 - nodeB how many)
  _buildTree(n) {
    const B = this.box, order = new Int32Array(n), cen = new Float64Array(n * 3);
    for (let t = 0; t < n; t++) { order[t] = t; for (let j = 0; j < 3; j++) cen[t * 3 + j] = (B[t * 6 + j] + B[t * 6 + 3 + j]) / 2; }
    const box = [], A = [], Bn = [];
    const LEAF = 4;
    const build = (s, e) => {
      const id = A.length;
      A.push(0); Bn.push(0);
      const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
      for (let i = s; i < e; i++) { const o = order[i] * 6; for (let j = 0; j < 3; j++) { if (B[o + j] < lo[j]) lo[j] = B[o + j]; if (B[o + 3 + j] > hi[j]) hi[j] = B[o + 3 + j]; } }
      box.push(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
      if (e - s <= LEAF) { A[id] = s; Bn[id] = -1 - (e - s); return id; }
      // split at the median centroid along the box's longest side
      const ax = hi[0] - lo[0] >= hi[1] - lo[1] && hi[0] - lo[0] >= hi[2] - lo[2] ? 0 : hi[1] - lo[1] >= hi[2] - lo[2] ? 1 : 2;
      const part = Array.from(order.subarray(s, e)).sort((a, b) => cen[a * 3 + ax] - cen[b * 3 + ax] || a - b);
      order.set(part, s);
      const m = (s + e) >> 1;
      A[id] = build(s, m);
      Bn[id] = build(m, e);
      return id;
    };
    if (n) build(0, n);
    this.nodeBox = new Float64Array(box);
    this.nodeA = new Int32Array(A);
    this.nodeB = new Int32Array(Bn);
    this.leafTri = order;
  }
  // a surface that swings on a shaft (an intake arm on its pivot): FUEL it touches feel it moving,
  // and push back on that shaft's motor. pivot, axis: a point on the shaft's axis and its
  // direction, in the frame's coordinates.
  onShaft(shaft, pivot, axis = [0, 0, 1]) { Object.assign(this, { shaft, pivot, pivotAxis: axis }); return this; }
  // a surface that slides along dir (frame coordinates) as a shaft turns, slideK m per radian of
  // the shaft (a pin in a slot): FUEL it touches feel it moving, and push back on that shaft
  onSlide(shaft, dir = [1, 0, 0]) { Object.assign(this, { shaft, slideDir: dir, slideK: 0 }); return this; }
  setPose(pos, yaw = 0, roll = 0) {
    this.pos = pos;
    // the surface's axes in the frame: Ry(yaw) Rz(roll), columns
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cr = Math.cos(roll), sr = Math.sin(roll);
    const ex = [cy * cr, sr, -sy * cr], ey = [-cy * sr, cr, sy * sr], ez = [sy, 0, cy];
    this.axes = [ex, ey, ez];
  }
  // a point in the frame -> the surface's own coordinates, and back for a direction
  toLocal(p) {
    const d = sub(p, this.pos), [ex, ey, ez] = this.axes;
    return [dot(d, ex), dot(d, ey), dot(d, ez)];
  }
  dirToFrame(v) {
    const [ex, ey, ez] = this.axes;
    return add(add(mul(ex, v[0]), mul(ey, v[1])), mul(ez, v[2]));
  }
  // the triangles whose bounds reach within R + NEAR_M of (px, py, pz), from the tree, in a list
  // ({ t, n }); kept for who (a FUEL's body) and handed back while it stays within NEAR_M of where
  // they were found (every triangle its box can reach is among them then)
  _near(px, py, pz, who) {
    let c = who !== undefined ? (this._nearOf ??= new Map()).get(who) : undefined;
    if (c && Math.abs(px - c.x) <= NEAR_M && Math.abs(py - c.y) <= NEAR_M && Math.abs(pz - c.z) <= NEAR_M) return c;
    if (!c) { c = { x: 0, y: 0, z: 0, t: new Int32Array(16), n: 0 }; if (who !== undefined) this._nearOf.set(who, c); }
    c.x = px; c.y = py; c.z = pz; c.n = 0;
    const r = R + NEAR_M + 1e-9, NB = this.nodeBox, NA = this.nodeA, NBn = this.nodeB, leafTri = this.leafTri, B = this.box;
    const stack = STACK;
    let sp = 0;
    stack[sp++] = 0;
    while (sp) {
      const id = stack[--sp], b = id * 6;
      if (px + r < NB[b] || px - r > NB[b + 3] || py + r < NB[b + 1] || py - r > NB[b + 4] || pz + r < NB[b + 2] || pz - r > NB[b + 5]) continue;
      const nb = NBn[id];
      if (nb >= 0) { stack[sp++] = nb; stack[sp++] = NA[id]; continue; }
      for (let m = NA[id], e = m - 1 - nb; m < e; m++) {
        const t = leafTri[m], o = t * 6;
        if (px + r < B[o] || px - r > B[o + 3] || py + r < B[o + 1] || py - r > B[o + 4] || pz + r < B[o + 2] || pz - r > B[o + 5]) continue;
        if (c.n === c.t.length) { const g = new Int32Array(c.t.length * 2); g.set(c.t); c.t = g; }
        c.t[c.n++] = t;
      }
    }
    return c;
  }
  // where a FUEL at p (the surface's coordinates) touches it: [{ depth, n (out of the surface,
  // toward the FUEL) }], one per face it's against (neighboring triangles of one face, and a thin
  // plate's far side, merged into the deepest). (The mechanism also passes the FUEL itself, its
  // body: a surface that remembers which side of it each FUEL is on uses it; a mesh doesn't)
  touches(p, who) {
    const px = p[0], py = p[1], pz = p[2], r = R;
    if (px < this.lo[0] || px > this.hi[0] || py < this.lo[1] || py > this.hi[1] || pz < this.lo[2] || pz > this.hi[2] || !this.nodeA.length) return NONE;
    const cell = this.cell, T = this.tri, P = this.plane, B = this.box, q = this.q, g0 = this.g0, gn = this.gn;
    const cell0 = this.cell0;
    // (the grid's cells the FUEL's box covers: where each face found falls in the grid's order)
    const i0 = Math.max(0, Math.floor((px - r) / cell) - g0[0]), j0 = Math.max(0, Math.floor((py - r) / cell) - g0[1]), k0 = Math.max(0, Math.floor((pz - r) / cell) - g0[2]);
    let nh = 0;
    // The triangles near this FUEL: the tree's, for a box a margin bigger than the FUEL's, kept
    // for that FUEL (who) until it's moved the margin on this surface; each step the exact
    // tests below run on them. The faces found are put in the grid's order (their keys) as they
    // come, so the same faces come out in the same order whichever way they were found.
    const near = this._near(px, py, pz, who);
    for (let m = 0, e = near.n, L = near.t; m < e; m++) {
      {
        const t = L[m];
        const o = t * 6;
        if (px + r < B[o] || px - r > B[o + 3] || py + r < B[o + 1] || py - r > B[o + 4] || pz + r < B[o + 2] || pz - r > B[o + 5]) continue;
        const sd = P[t * 4] * px + P[t * 4 + 1] * py + P[t * 4 + 2] * pz - P[t * 4 + 3];
        if (sd >= r || sd <= -r) continue;
        // (the circle where the FUEL's sphere cuts the triangle's plane must reach the triangle's bounds)
        const cr = Math.sqrt(r * r - sd * sd), cx = px - P[t * 4] * sd, cy = py - P[t * 4 + 1] * sd, cz = pz - P[t * 4 + 2] * sd;
        if (cx + cr < B[o] || cx - cr > B[o + 3] || cy + cr < B[o + 1] || cy - cr > B[o + 4] || cz + cr < B[o + 2] || cz - cr > B[o + 5]) continue;
        closestOnTri(px, py, pz, T, t * 9, q);
        const dx = px - q[0], dy = py - q[1], dz = pz - q[2], dl = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (dl >= r || dl < 1e-9) continue;
        // (its place in the grid's order: its first cell among the FUEL's, then its index)
        const ci = Math.max(i0, cell0[t * 3]), cj = Math.max(j0, cell0[t * 3 + 1]), ck = Math.max(k0, cell0[t * 3 + 2]);
        const key = ((ci * gn[1] + cj) * gn[2] + ck) * (T.length / 9) + t;
        // (in order as they come: few faces, an insertion)
        let at = nh++;
        while (at > 0 && HK[at - 1] > key) { HK[at] = HK[at - 1]; HD[at] = HD[at - 1]; HN[3 * at] = HN[3 * at - 3]; HN[3 * at + 1] = HN[3 * at - 2]; HN[3 * at + 2] = HN[3 * at - 1]; at--; }
        HK[at] = key; HD[at] = r - dl; HN[3 * at] = dx / dl; HN[3 * at + 1] = dy / dl; HN[3 * at + 2] = dz / dl;
        if (nh === HK.length) growHits();
      }
    }
    let out = NONE;
    for (let h = 0; h < nh; h++) {
      const depth = HD[h], nx = HN[3 * h], ny = HN[3 * h + 1], nz = HN[3 * h + 2];
      // one per face: into the one it's alongside if any (the deeper of the two kept)
      let merged = false;
      for (const f of out) {
        if (f.n[0] * nx + f.n[1] * ny + f.n[2] * nz > 0.9) {
          if (depth > f.depth) { f.depth = depth; f.n[0] = nx; f.n[1] = ny; f.n[2] = nz; }
          merged = true;
          break;
        }
      }
      if (!merged) (out === NONE ? (out = []) : out).push({ depth, n: [nx, ny, nz] });
    }
    return out;
  }
}
// (touches' scratch: the tree walk's stack, and the faces found, in the grid's order)
const STACK = new Int32Array(256);
// (how far a FUEL can move on a surface before the triangles kept near it are looked up again: m)
const NEAR_M = 0.008;
let HK = new Float64Array(64), HD = new Float64Array(64), HN = new Float64Array(192);
function growHits() {
  const k = new Float64Array(HK.length * 2), d = new Float64Array(HK.length * 2), nn = new Float64Array(HK.length * 6);
  k.set(HK); d.set(HD); nn.set(HN);
  HK = k; HD = d; HN = nn;
}
const NONE = [];
// the point of triangle t (at T[o..o+8]) nearest p, into q (Ericson, Real-Time Collision
// Detection 5.1.5)
function closestOnTri(px, py, pz, T, o, q) {
  const ax = T[o], ay = T[o + 1], az = T[o + 2];
  const abx = T[o + 3] - ax, aby = T[o + 4] - ay, abz = T[o + 5] - az;
  const acx = T[o + 6] - ax, acy = T[o + 7] - ay, acz = T[o + 8] - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
  const set = (x, y, z) => { q[0] = x; q[1] = y; q[2] = z; };
  if (d1 <= 0 && d2 <= 0) return set(ax, ay, az);
  const bpx = px - T[o + 3], bpy = py - T[o + 4], bpz = pz - T[o + 5];
  const d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return set(T[o + 3], T[o + 4], T[o + 5]);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); return set(ax + abx * v, ay + aby * v, az + abz * v); }
  const cpx = px - T[o + 6], cpy = py - T[o + 7], cpz = pz - T[o + 8];
  const d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return set(T[o + 6], T[o + 7], T[o + 8]);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); return set(ax + acx * w, ay + acy * w, az + acz * w); }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return set(T[o + 3] + (T[o + 6] - T[o + 3]) * w, T[o + 4] + (T[o + 7] - T[o + 4]) * w, T[o + 5] + (T[o + 8] - T[o + 5]) * w);
  }
  const den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
  return set(ax + abx * v + acx * w, ay + aby * v + acy * w, az + abz * v + acz * w);
}

// FUEL's friction on a bumper's face (fabric over foam: FUEL slide up it more easily than on plastic; 0.35, an estimate: at 0.6 4414's intake, rolling FUEL up the face, stalled its kick wheel)
export const BUMPER_MU = 0.35;
// A solid block of foam FUEL can touch, fixed to the frame: a bumper (solid, uniform foam under
// fabric, as teams build them now). Its section is a rectangle in x and y (x0 to x1, y0 to y1),
// edges rounded r, across z from -hw to hw (the ends rounded too). Solid: a FUEL pressed into it,
// however far, is pushed back out the nearest way, where a mesh's face alone would let one
// through. (Its triangles are only for drawing it.)
export class Block extends Surface {
  constructor({ name = '', x0, x1, y0, y1, hw, r = 0.02, mu = 0.6, tread = Infinity }) {
    const V = [], I = [];
    for (const z of [-hw, hw]) for (const [x, y] of [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]) V.push(x, y, z);
    for (const [a, b, c, d] of [[1, 2, 6, 5], [2, 3, 7, 6], [0, 1, 5, 4], [0, 4, 7, 3], [0, 3, 2, 1], [4, 5, 6, 7]]) I.push(a, b, c, a, c, d);
    super({ name, vertices: V, indices: I, mu, tread });
    this.c = [(x0 + x1) / 2, (y0 + y1) / 2, 0];
    this.h = [(x1 - x0) / 2 - r, (y1 - y0) / 2 - r, hw - r];
    this.r = r;
  }
  touches(p) {
    const d = [0, 1, 2].map((k) => p[k] - this.c[k]), q = d.map((v, k) => Math.abs(v) - this.h[k]);
    const out = q.map((v) => Math.max(v, 0)), ol = Math.hypot(...out);
    let dist, n;
    if (ol > 0) {
      dist = ol - this.r;
      n = out.map((v, k) => (v / ol) * Math.sign(d[k]));
    } else {
      // (inside its core: out the nearest face)
      const k = q.indexOf(Math.max(...q));
      dist = q[k] - this.r;
      n = [0, 0, 0]; n[k] = Math.sign(d[k]) || 1;
    }
    const depth = R - dist;
    return depth > 0 ? [{ depth, n }] : NONE;
  }
}


// Each surface's bounds (its own, grown by a FUEL's radius) as a box in the frame, 6 numbers a
// surface (lo, hi) in a scratch array: a FUEL whose center is outside it is outside the bounds in
// the surface's own coordinates too, where touches gives nothing. Only for the surfaces whose
// touches is a mesh's or a Block's (bounded, and remembering nothing between calls); the others get
// lo > hi (no box: always asked). The box is grown a micrometer past the rotated bounds so rounding
// in either transform can't drop a FUEL that touches would have looked at.
let SBOX = new Float64Array(96);
function surfaceBounds(surfaces) {
  if (SBOX.length < surfaces.length * 6) SBOX = new Float64Array(surfaces.length * 12);
  for (let i = 0; i < surfaces.length; i++) {
    const sf = surfaces[i], o = i * 6;
    const plain = sf.touches === Surface.prototype.touches || sf.touches === Block.prototype.touches;
    const lo = sf.lo, hi = sf.hi;
    if (!plain || !(Number.isFinite(lo[0]) && Number.isFinite(hi[0]))) { SBOX[o] = 1; SBOX[o + 3] = -1; continue; }
    const c0 = (lo[0] + hi[0]) / 2, c1 = (lo[1] + hi[1]) / 2, c2 = (lo[2] + hi[2]) / 2;
    const h0 = (hi[0] - lo[0]) / 2, h1 = (hi[1] - lo[1]) / 2, h2 = (hi[2] - lo[2]) / 2;
    const [ex, ey, ez] = sf.axes, p = sf.pos;
    for (let k = 0; k < 3; k++) {
      const c = p[k] + ex[k] * c0 + ey[k] * c1 + ez[k] * c2;
      const h = Math.abs(ex[k]) * h0 + Math.abs(ey[k]) * h1 + Math.abs(ez[k]) * h2 + 1e-6;
      SBOX[o + k] = c - h; SBOX[o + 3 + k] = c + h;
    }
  }
  return SBOX;
}

// ------------------------------------------------------------------ the mechanism
export class Mechanism {
  // body: the Rapier rigid body it's mounted on (null: fixed in the world); iterations: contact
  // solver passes per step; gravity: the world's, and substeps: its solver's substeps per step
  // (world.integrationParameters.numSolverIterations). The step's gravity is counted in the solve
  // as the world will apply it (spread over its substeps a body moves by (n+1)/2n of a full
  // step's worth), so a FUEL resting on a wheel settles where the foam holds its weight. sub:
  // contact steps per step, for contacts over in a step or two at the game's rate (a shooter).
  // Sub-stepped, the frame moves on with the body through the step, as the FUEL in it do (carried;
  // CARRIED=0 for the old way, the frame standing where the step began: a FUEL riding in a moving
  // robot crept against its wheels and plates, k h behind by the k-th sub-step: 2056's left 4% faster
  // driving 1.5 m/s along the shot, 1690's 2-4% faster or slower and 2.6 deg flatter). One contact
  // step a step (a ball path, an intake) has nothing to carry: its FUEL and frame are both where
  // the step began, and the world moves both.
  // curved: its wheels meet FUEL as the cylinders they are (curvature, above), not as plates
  constructor({ body = null, shafts = [], wheels = [], surfaces = [], iterations = 6, gravity = [0, -9.81, 0], substeps = 4, sub = 1, carried = CARRIED, fast = null, curved = false } = {}) {
    Object.assign(this, { body, shafts, wheels, surfaces, iterations, gravity, sub, carried, fast, curved: CURVED ?? curved });
    abutting(wheels);
    this.gShare = (substeps + 1) / (2 * substeps);
    this.contacts = [];  // last step's, for drawing and tests
    this.dents = [];     // its last substep's, every one (step)
    // what each FUEL's skin went through this step, for drawing its wear (js/fuelDamage.js; read
    // only: nothing here changes the solve): body -> { rub, nip, sq }, and which wheels each touched
    this.wear = new Map();
    this._tNow = new Map();
    this.V = 12;
  }

  // the frame's pose and motion in the world
  _frame() {
    const b = this.body;
    if (!b) return { p: [0, 0, 0], q: { x: 0, y: 0, z: 0, w: 1 }, v: [0, 0, 0], w: [0, 0, 0], com: [0, 0, 0] };
    const t = b.translation(), q = b.rotation(), v = b.linvel(), w = b.angvel(), c = b.worldCom ? b.worldCom() : t;
    return { p: [t.x, t.y, t.z], q, v: [v.x, v.y, v.z], w: [w.x, w.y, w.z], com: [c.x, c.y, c.z] };
  }

  // balls: the FUEL rigid bodies that might touch it this step; together: those of them whose
  // touching each other it works out too (foam on foam, with friction, solved with the wheels';
  // the world mustn't also collide them with each other)
  // skip: { surfaces, balls } (Sets), contacts this one leaves to another mechanism this step: a
  // shooter's hood, a surface of the ball path that a sub-stepped shooter also carries, for the FUEL
  // that shooter has (physical.js), so a FUEL going round the shooter's wheel meets the hood at each
  // of the shooter's sub-steps, not once a step after it's sunk into it
  step(dt, balls, together = null, skip = null) {
    this.together = together ? new Set(together) : null;
    this.wear.clear();
    this.skip = skip;
    if (this.tally) this.tally.step = new Map();
    // the motors: through the whole step at once, or (sub-stepped) through each sub-step before its
    // contacts, so a wheel's motor drives it back up while a FUEL is dragging it down
    const trains = new Set(this.shafts.map((s) => s.train).filter(Boolean));
    const drives = (h, slice) => {
      for (const s of this.shafts) s.integrate(h, this.V, slice);
      for (const t of trains) t.integrate(h, this.V, slice);
    };
    const fr0 = this._frame();
    // (fast: { speed, sub }: a step with any of its FUEL moving faster than speed over the frame is
    // sub-stepped sub times, as a shooter's always is)
    let nSub = this.sub;
    if (this.fast && nSub < this.fast.sub && FAST) {
      const s2 = this.fast.speed ** 2;
      for (const b of balls) {
        const v = b.linvel(), t = b.translation(), r = sub([t.x, t.y, t.z], fr0.com), w = cross(fr0.w, r);
        if ((v.x - fr0.v[0] - w[0]) ** 2 + (v.y - fr0.v[1] - w[1]) ** 2 + (v.z - fr0.v[2] - w[2]) ** 2 > s2) { nSub = this.fast.sub; break; }
      }
    }
    this.nSub = nSub;
    const subMotor = SUBMOTOR && nSub > 1;
    if (!subMotor) drives(dt, null);
    let fr = fr0;
    // wheels in the world (and the pivot's axis, for one on an arm)
    const place = () => this.wheels.map((wh) => {
      const w = { wh, c: add(fr.p, qrot(fr.q, wh.center)), a: qrot(fr.q, wh.axis) };
      if (wh.pivotShaft) { w.p = add(fr.p, qrot(fr.q, wh.pivot)); w.pa = qrot(fr.q, wh.pivotAxis); }
      return w;
    });
    let W = place();
    const g = this.gravity, n = nSub, h = dt / n;
    // ball states we work on. In one step (n = 1) a FUEL touching a wheel gets its new velocity
    // and the world moves it. Sub-stepped (n > 1, for contacts too quick for one step: a shooter's
    // nip), every FUEL that could reach a wheel this step is carried through it here in n steps,
    // touching the wheels as it goes, then handed back to the world placed so that its step lands
    // it where it got to.
    const S = new Map();
    const state = (b) => {
      let st = S.get(b);
      if (!st) {
        const t = b.translation(), v = b.linvel(), w = b.angvel(), f = n === 1 ? this.gShare * dt : 0;
        st = { b, c: [t.x, t.y, t.z], v: [v.x + g[0] * f, v.y + g[1] * f, v.z + g[2] * f], w: [w.x, w.y, w.z] };
        S.set(b, st);
      }
      return st;
    };
    if (n > 1) {
      for (const b of balls) {
        const t = b.translation(), v = b.linvel(), bc = [t.x, t.y, t.z], reach = Math.hypot(v.x, v.y, v.z) * dt + 0.01;
        if (W.some(({ wh, c, a }) => {
          const d = sub(bc, c), s = dot(d, a);
          return Math.abs(s) < wh.width / 2 + R + reach && len(sub(d, mul(a, s))) < wh.radius + R + reach;
        }) || (this.surfaces.length && this.surfaces.some((sf) => sf.touches(sf.toLocal(qrotInv(fr.q, sub(bc, fr.p))), b).length))) state(b);
      }
      // (the FUEL that touch each other here, every one: one resting only on others is held up by them)
      if (this.together) for (const b of balls) if (this.together.has(b)) state(b);
    }
    // (what the FUEL push back on the frame with: added up as Rapier would add each push, below)
    const reaction = this.body && this.body.isDynamic() ? new Reaction(this.body, fr0) : null;
    const seen = new Map(); // the step's contacts (the firmest of each wheel and FUEL), for drawing and tests
    // (and every contact of its last substep, each FUEL's dent against a wheel, a surface or another
    // FUEL (its own share of the squeeze): where a FUEL is drawn flattened, js/mech/physical.js)
    this.dents = [];
    for (let k = 0; k < n; k++) {
      // (sub-stepped, the FUEL move on through the step with the robot's motion in them: carried, the
      // frame moves on with them, as the body will over the world's step)
      if (this.carried && n > 1 && k > 0 && (fr0.v.some((x) => x) || fr0.w.some((x) => x))) { fr = frameAt(fr0, k * h); W = place(); }
      if (subMotor) drives(h, { t0: k * h, T: dt });
      if (n > 1) for (const st of S.values()) st.v = add(st.v, mul(g, h));
      const C = this._contacts(W, fr, n > 1 ? [...S.values()].map((st) => [st.b, st.c]) : balls.map((b) => { const t = b.translation(); return [b, [t.x, t.y, t.z]]; }), state);
      this._solve(C, h, fr, reaction, fr.w);
      if (n > 1) for (const st of S.values()) st.c = add(st.c, mul(st.v, h));
      for (const ct of C) {
        // (FUEL pressed on FUEL: each dented half the squeeze, where they touch: n points from the
        // second into the first, so each one's dent faces the other. Drawn only)
        if (ct.st2) {
          if (k === n - 1) {
            this.dents.push({ wheel: OTHER_FUEL.wh, ball: ct.st.b, depth: ct.depth / 2, n: ct.n });
            this.dents.push({ wheel: OTHER_FUEL.wh, ball: ct.st2.b, depth: ct.depth / 2, n: [-ct.n[0], -ct.n[1], -ct.n[2]] });
          }
          continue;
        }
        const key = ct.W1.wh, m = seen.get(key) || new Map();
        seen.set(key, m);
        const was = m.get(ct.st.b);
        // (torque: what it gave the wheel's or the surface's shaft about its axis, N·m over the step)
        if (!was || ct.lamN / h > was.force) m.set(ct.st.b, { wheel: ct.W1.wh, ball: ct.st.b, depth: ct.depth, force: ct.lamN / h, x: ct.x, n: ct.n, torque: -(ct.lamN * ct.dn.Lk + ct.fric.reduce((s, f) => s + f.lam * f.Lk, 0)) / h });
        if (k === n - 1) this.dents.push({ wheel: ct.W1.wh, ball: ct.st.b, depth: ct.depth, n: ct.n });
      }
    }
    // results
    if (n === 1) {
      const f = this.gShare * dt;
      for (const st of S.values()) {
        st.b.setLinvel({ x: st.v[0] - g[0] * f, y: st.v[1] - g[1] * f, z: st.v[2] - g[2] * f }, true);
        st.b.setAngvel({ x: st.w[0], y: st.w[1], z: st.w[2] }, true);
      }
    } else {
      // the world's step adds g dt to the velocity and moves it by (v + gShare g dt) dt
      for (const st of S.values()) {
        const v = sub(st.v, mul(g, dt)), p = sub(st.c, mul(add(v, mul(g, this.gShare * dt)), dt));
        st.b.setTranslation({ x: p[0], y: p[1], z: p[2] }, true);
        st.b.setLinvel({ x: v[0], y: v[1], z: v[2] }, true);
        st.b.setAngvel({ x: st.w[0], y: st.w[1], z: st.w[2] }, true);
      }
    }
    if (reaction) reaction.apply();
    this.contacts = [...seen.values()].flatMap((m) => [...m.values()]);
  }

  // the wheels' and surfaces' contacts with FUEL at the given centers ([body, center] pairs)
  _contacts(W, fr, at, state) {
    const C = [];
    const skip = this.skip;
    const SB = surfaceBounds(this.surfaces);
    for (const [b, bc] of at) {
      const inFrame = this.surfaces.length ? qrotInv(fr.q, sub(bc, fr.p)) : null;
      for (let si = 0; si < this.surfaces.length; si++) {
        const sf = this.surfaces[si];
        if (skip && skip.surfaces.has(sf) && skip.balls.has(b)) continue;
        // (outside a plain surface's bounds, in the frame: it can't touch, and touches would say so)
        const o = si * 6;
        if (SB[o] <= SB[o + 3] && (inFrame[0] < SB[o] || inFrame[0] > SB[o + 3] || inFrame[1] < SB[o + 1] || inFrame[1] > SB[o + 4] || inFrame[2] < SB[o + 2] || inFrame[2] > SB[o + 5])) continue;
        const hits = sf.touches(sf.toLocal(inFrame), b);
        for (const { depth, n: nl } of hits) {
          const st = state(b), n = qrot(fr.q, sf.dirToFrame(nl));
          const x = sub(bc, mul(n, R - depth / 2)), rb = sub(x, bc);
          // (on a shaft: the contact's arm about its axis, which moves the surface there)
          let a = [0, 0, 1], rw = [0, 0, 0];
          if (sf.slideDir) {
            // (sliding: its velocity slideK omega along slideDir, as (a x rw) omega with a normal to it)
            const L = mul(qrot(fr.q, sf.slideDir), sf.slideK), az = Math.abs(sf.slideDir[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
            a = qrot(fr.q, az);
            rw = cross(L, a);
          } else if (sf.shaft !== FIXED) {
            a = qrot(fr.q, sf.pivotAxis);
            const d = sub(x, add(fr.p, qrot(fr.q, sf.pivot)));
            rw = sub(d, mul(a, dot(d, a)));
          }
          let t1 = cross(n, Math.abs(n[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0]);
          t1 = norm(t1);
          const t2 = cross(n, t1);
          // (a soft surface, a foam bumper, gives with the FUEL: in series, like a tread)
          const { F, k } = squeeze(depth, sf.tread);
          const fric = [t1, t2].map((u) => { const ru = cross(rb, u); return { u, mu: sf.mu, m: 1 / (1 / MB + dot(ru, ru) / IB), lam: 0, wu: 0 }; });
          C.push({ st, W1: { wh: sf, a }, n, depth, x, rb, rw, F, k, c: 2 * ZETA * Math.sqrt(k * MB), lamN: 0, fric, plain: true });
        }
      }
      for (const W1 of W) {
        const { wh, c, a } = W1, hw = wh.width / 2;
        const dx = bc[0] - c[0], dy = bc[1] - c[1], dz = bc[2] - c[2];
        const s = dx * a[0] + dy * a[1] + dz * a[2];
        if (Math.abs(s) > hw + R) continue;
        // (too far out from its axis to touch)
        const reach = wh.radius + R;
        if (dx * dx + dy * dy + dz * dz - s * s >= reach * reach) continue;
        const d = [dx, dy, dz], rad = sub(d, mul(a, s)), rl = len(rad);
        let n, depth, rim, side = false;
        if (Math.abs(s) <= hw) {
          // on the tread
          if (rl < 1e-6) continue;
          n = mul(rad, 1 / rl);
          depth = R + wh.radius - rl;
          rim = add(c, add(mul(a, s), mul(n, wh.radius)));
        } else if (wh.covered?.[s > 0 ? 1 : 0]) {
          // (past an edge another wheel's tread carries on from: that wheel's)
          continue;
        } else if (rl <= wh.radius) {
          // against its side (over the wheel, for a wheel lying flat)
          n = mul(a, Math.sign(s));
          depth = R - (Math.abs(s) - hw);
          rim = add(c, add(mul(a, Math.sign(s) * hw), rad));
          side = true;
        } else {
          // on the edge of the tread
          const e = add(c, add(mul(a, Math.sign(s) * hw), mul(rl > 1e-6 ? mul(rad, 1 / rl) : [0, 0, 0], wh.radius)));
          const q = sub(bc, e), ql = len(q);
          if (ql < 1e-6) continue;
          n = mul(q, 1 / ql);
          depth = R - ql;
          rim = e;
        }
        if (depth <= 0) continue;
        const st = state(b);
        // the contact point: on the squashed surfaces, between the ball and the wheel
        const x = sub(bc, mul(n, R - depth / 2));
        const rb = sub(x, bc);                    // ball center -> contact
        const rw = sub(rim, add(c, mul(a, dot(sub(rim, c), a)))); // wheel axis -> rim point (radial)
        // tangent directions: t1 along the rim's motion, t2 across it
        let t1 = cross(a, n);
        if (len(t1) < 1e-6) t1 = norm(cross(n, [1, 0, 0])); else t1 = norm(t1);
        const t2 = cross(n, t1);
        let dirs;
        if (side) dirs = [[t1, MU_SIDE], [t2, MU_SIDE]];
        else if (wh.kind === 'omni') dirs = [[t1, wh.mu], [t2, MU_FREE]];
        else if (wh.kind === 'mecanum') {
          const g = (wh.mecanum * Math.PI) / 180, cg = Math.cos(g), sg = Math.sin(g);
          dirs = [[add(mul(t1, cg), mul(t2, sg)), wh.mu], [add(mul(t1, -sg), mul(t2, cg)), MU_FREE]];
        } else dirs = [[t1, wh.mu], [t2, wh.mu]];
        const { F, k } = squeeze(depth, side ? Infinity : wh.tread, side || !this.curved ? 1 : curvature(wh.radius));
        const cdamp = 2 * ZETA * Math.sqrt(k * MB);
        // (on an arm: the contact's arm about the pivot's axis, which moves the wheel there; the
        // arm's inertia felt there, in every direction, normal too)
        let piv = null;
        if (W1.p) { const dp = sub(x, W1.p); piv = { shaft: wh.pivotShaft, a: W1.pa, r: sub(dp, mul(W1.pa, dot(dp, W1.pa))) }; }
        const pw = (u) => (piv ? dot(cross(piv.r, u), piv.a) ** 2 / piv.shaft.J : 0);
        // effective masses for each friction direction (ball translation + spin, shaft spin, arm)
        const J = wh.shaft.J;
        const fric = dirs.map(([u, mu]) => {
          const ru = cross(rb, u), wu = dot(cross(rw, u), a);
          const inv = 1 / MB + dot(ru, ru) / IB + (wu * wu) / J + pw(u);
          return { u, mu, m: 1 / inv, lam: 0, wu };
        });
        C.push({ st, W1, n, depth, x, rb, rw, F, k, c: cdamp, lamN: 0, fric, plain: side || wh.kind === 'plain', piv, im: piv ? 1 / MB + pw(n) : undefined });
      }
    }
    // FUEL against FUEL: squeezed together by d, each dents d/2, as against a plate (foam(d/2));
    // in series, half as stiff. Friction where they touch, both spinning.
    if (this.together) {
      const T = at.filter(([b]) => this.together.has(b));
      for (let i = 0; i < T.length; i++) for (let j = i + 1; j < T.length; j++) {
        const [b1, c1] = T[i], [b2, c2] = T[j];
        const ex = c1[0] - c2[0], ey = c1[1] - c2[1], ez = c1[2] - c2[2];
        if (ex * ex + ey * ey + ez * ez >= 4 * R * R) continue;
        const d = [ex, ey, ez], dl = len(d), depth = 2 * R - dl;
        if (depth <= 0 || dl < 1e-6) continue;
        const st = state(b1), st2 = state(b2), n = mul(d, 1 / dl);
        const x = sub(c1, mul(n, dl / 2)), rb = sub(x, c1), rb2 = sub(x, c2);
        const t1 = norm(cross(n, Math.abs(n[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0])), t2 = cross(n, t1);
        const f = foam(depth / 2), F = f.F, k = f.k / 2;
        const fric = [t1, t2].map((u) => { const r1 = cross(rb, u), r2 = cross(rb2, u); return { u, mu: MU_FUEL, m: 1 / (2 / MB + (dot(r1, r1) + dot(r2, r2)) / IB), lam: 0, wu: 0 }; });
        C.push({ st, st2, W1: OTHER_FUEL, n, depth, x, rb, rb2, rw: [0, 0, 0], F, k, c: 2 * ZETA * Math.sqrt(k * MB / 2), im: 2 / MB, lamN: 0, fric, plain: true });
      }
    }
    return C;
  }

  // (a diagnostic, off unless set: tally = { shaft }, and each step's angular impulse (N·m·s) about
  // that shaft's axis from each contact, by the wheel or surface and the FUEL, its own (L) and
  // through a pivot it rides (Lp), in tally.step: what holds a rotor back, read by a bench)
  _tally(ct, L, Lp) {
    if (!L && !Lp) return;
    const m = (this.tally.step ??= new Map()), k = ct.W1.wh, byB = m.get(k) ?? new Map();
    m.set(k, byB);
    const e = byB.get(ct.st.b) ?? { L: 0, Lp: 0, n: ct.n };
    e.L += L; e.Lp += Lp; e.n = ct.n;
    byB.set(ct.st.b, e);
  }

  // the contacts' impulses over a step of h (projected Gauss-Seidel). fr: the frame (its motion at
  // each contact); reaction: what the FUEL push back on the frame with (a Reaction, or null).
  // (Written out component by component, every sum and product in the order the vector helpers
  // did them, with each contact's fixed parts worked out once instead of at every pass: the same
  // numbers to the last bit, without the garbage)
  _solve(C, h, fr, reaction, frameW = [0, 0, 0]) {
    const twist = TWIST_ENV === 'all' || (TWIST_ENV !== '0' && this.sub > 1);
    for (const ct of C) prepare(ct, h, fr, reaction);
    const tally = this.tally;
    // (wear: each contact's relative surface speed as it comes in, and who touched what last time)
    const wear = this.wear, tPrev = this._tNow, tNow = (this._tNow = new Map());
    // relative velocity of the ball's surface over the wheel's at the contact, into RV
    const relVel = (ct) => {
      const st = ct.st, v = st.v, w = st.w, rb = ct.rb;
      let r0 = v[0] + (w[1] * rb[2] - w[2] * rb[1]), r1 = v[1] + (w[2] * rb[0] - w[0] * rb[2]), r2 = v[2] + (w[0] * rb[1] - w[1] * rb[0]);
      const st2 = ct.st2;
      if (st2) {
        const v2 = st2.v, w2 = st2.w, q = ct.rb2;
        r0 = r0 - (v2[0] + (w2[1] * q[2] - w2[2] * q[1]));
        r1 = r1 - (v2[1] + (w2[2] * q[0] - w2[0] * q[2]));
        r2 = r2 - (v2[2] + (w2[0] * q[1] - w2[1] * q[0]));
      } else {
        const om = ct.W1.wh.shaft.omega, fv = ct.fv, ca = ct.ca;
        let w0 = fv[0] + ca[0] * om, w1 = fv[1] + ca[1] * om, w2 = fv[2] + ca[2] * om;
        if (ct.piv) { const po = ct.piv.shaft.omega, cp = ct.cp; w0 = w0 + cp[0] * po; w1 = w1 + cp[1] * po; w2 = w2 + cp[2] * po; }
        r0 = r0 - w0; r1 = r1 - w1; r2 = r2 - w2;
      }
      RV[0] = r0; RV[1] = r1; RV[2] = r2;
    };
    const along = (u) => RV[0] * u[0] + RV[1] * u[1] + RV[2] * u[2];
    if (wear) for (const ct of C) if (!ct.st2) { relVel(ct); ct.rv0 = Math.hypot(RV[0], RV[1], RV[2]); }
    // an impulse lam along direction D (D.u, and its fixed parts: prepare)
    const apply = (ct, D, lam) => {
      const st = ct.st, u = D.u, cb = D.cb, kv = lam / MB, kw = lam / IB;
      const v = st.v, w = st.w;
      v[0] = v[0] + u[0] * kv; v[1] = v[1] + u[1] * kv; v[2] = v[2] + u[2] * kv;
      w[0] = w[0] + cb[0] * kw; w[1] = w[1] + cb[1] * kw; w[2] = w[2] + cb[2] * kw;
      const st2 = ct.st2;
      if (st2) {
        const kv2 = -lam / MB, kw2 = -lam / IB, v2 = st2.v, w2 = st2.w, cb2 = D.cb2;
        v2[0] = v2[0] + u[0] * kv2; v2[1] = v2[1] + u[1] * kv2; v2[2] = v2[2] + u[2] * kv2;
        w2[0] = w2[0] + cb2[0] * kw2; w2[1] = w2[1] + cb2[1] * kw2; w2[2] = w2[2] + cb2[2] * kw2;
        return;
      }
      const L = -lam * D.Lk;
      ct.W1.wh.shaft.impulse(L);
      if (ct.piv) ct.piv.shaft.impulse(-lam * D.pk);
      if (tally) this._tally(ct, ct.W1.wh.shaft === tally.shaft ? L : 0, ct.piv && ct.piv.shaft === tally.shaft ? -lam * D.pk : 0);
      if (reaction) reaction.add(u[0] * -lam, u[1] * -lam, u[2] * -lam, ct.rx, ct.ry, ct.rz);
    };
    for (let it = 0; it < this.iterations; it++) {
      for (const ct of C) {
        // normal: the foam spring and damper, implicit over the step, never pulling
        relVel(ct);
        const vn = along(ct.n);
        const target = (h * ct.F - ct.hk * vn + ct.g * ct.lamN) / (1 + ct.g);
        const lamN = Math.max(0, target);
        const dN = lamN - ct.lamN;
        if (dN !== 0) { apply(ct, ct.dn, dN); ct.lamN = lamN; }
        // friction: stop the sliding along each grip direction, up to mu x the squeeze
        if (ct.plain) {
          // a plain wheel: one friction circle over both directions
          relVel(ct);
          const f1 = ct.fric[0], f2 = ct.fric[1];
          let l1 = f1.lam - along(f1.u) * f1.m, l2 = f2.lam - along(f2.u) * f2.m;
          const lim = f1.mu * ct.lamN, m = Math.hypot(l1, l2);
          if (m > lim) { l1 *= lim / m; l2 *= lim / m; }
          apply(ct, f1, l1 - f1.lam); f1.lam = l1;
          apply(ct, f2, l2 - f2.lam); f2.lam = l2;
        } else {
          for (const f of ct.fric) {
            const lim = f.mu * ct.lamN;
            relVel(ct);
            const l = Math.max(-lim, Math.min(lim, f.lam - along(f.u) * f.m));
            apply(ct, f, l - f.lam);
            f.lam = l;
          }
        }
        // twist: the foam's flattened patch (radius about sqrt(R depth)) rubbing round the normal
        // resists the FUEL's spin about it relative to what it presses on, up to 3 pi / 16 mu a N
        // (a Hertzian patch's), where a point contact can't: a FUEL spinning about the line to a
        // wheel or hood would keep that spin through a shot, and leave with sidespin (TWIST=0: none)
        if (twist && ct.depth > 0 && (TWIST_ENV === 'all' || TWIST_ENV === 'full' || !(ct.st2 || ct.W1.wh.touches))) {
          const { st, st2, W1, n } = ct;
          const sw = st.w;
          let o0, o1, o2;
          if (st2) { o0 = st2.w[0]; o1 = st2.w[1]; o2 = st2.w[2]; } else {
            const a = W1.a, om = W1.wh.shaft.omega;
            o0 = frameW[0] + a[0] * om; o1 = frameW[1] + a[1] * om; o2 = frameW[2] + a[2] * om;
          }
          const wr = (sw[0] - o0) * n[0] + (sw[1] - o1) * n[1] + (sw[2] - o2) * n[2], lim = TWIST_K * ct.fric[0].mu * Math.sqrt(R * ct.depth) * ct.lamN;
          const im = st2 ? 2 / IB : 1 / IB, l = Math.max(-lim, Math.min(lim, (ct.lamT ?? 0) - wr / im)), dl = l - (ct.lamT ?? 0);
          if (dl) {
            const k1 = dl / IB;
            sw[0] = sw[0] + n[0] * k1; sw[1] = sw[1] + n[1] * k1; sw[2] = sw[2] + n[2] * k1;
            if (st2) { const w2 = st2.w, k2 = -dl / IB; w2[0] = w2[0] + n[0] * k2; w2[1] = w2[1] + n[1] * k2; w2[2] = w2[2] + n[2] * k2; }
            ct.lamT = l;
          }
        }
      }
    }
    // wear (read only): the friction's work where the surfaces still slip after the solve, beyond
    // DAMAGE.rubPower of power; the firmest squeeze; the relative speed where a wheel first meets a FUEL
    if (wear) for (const ct of C) {
      if (ct.st2 || !(ct.lamN > 0)) continue;
      relVel(ct);
      const vn = along(ct.n), slip = Math.sqrt(Math.max(0, RV[0] * RV[0] + RV[1] * RV[1] + RV[2] * RV[2] - vn * vn));
      let fi = 0;
      for (const f of ct.fric) fi += f.lam * f.lam;
      const b = ct.st.b, wh = ct.W1.wh;
      let w = wear.get(b);
      if (!w) wear.set(b, (w = { rub: 0, nip: 0, sq: 0, x: 0, y: 0, z: 0 }));
      const rb = ct.rb;
      w.x += rb[0] * ct.lamN; w.y += rb[1] * ct.lamN; w.z += rb[2] * ct.lamN;
      const E = Math.sqrt(fi) * slip - DAMAGE.rubPower * h;
      if (E > 0) w.rub += E;
      if (ct.lamN / h > w.sq) w.sq = ct.lamN / h;
      let t = tNow.get(b);
      if (!t) tNow.set(b, (t = new Set()));
      t.add(wh);
      if (!tPrev.get(b)?.has(wh) && ct.rv0 > w.nip) w.nip = ct.rv0;
    }
  }
}

// (_solve's scratch: a contact's relative velocity)
const RV = new Float64Array(3);
// a contact's parts that stay put through a step's solve: the frame's velocity at it, how the
// wheel's (and its arm's) turning moves the contact point, and for each direction an impulse goes
// along (the normal, the friction directions: ct.dn, ct.fric) what it does to the FUEL's spin, the
// shaft's and the arm's
function prepare(ct, h, fr, reaction) {
  const { W1, x, rw, rb, n } = ct;
  ct.hk = h * (ct.k * h + ct.c);
  ct.g = ct.hk * (ct.im ?? 1 / MB);
  const dir = (D) => {
    D.cb = cross(rb, D.u);
    if (ct.st2) { D.cb2 = cross(ct.rb2, D.u); return D; }
    D.Lk = dot(cross(rw, D.u), W1.a);
    if (ct.piv) D.pk = dot(cross(ct.piv.r, D.u), ct.piv.a);
    return D;
  };
  ct.dn = dir({ u: n });
  for (const f of ct.fric) dir(f);
  if (ct.st2) return;
  // the frame's velocity at x
  const w = fr.w, c = fr.com, dx = x[0] - c[0], dy = x[1] - c[1], dz = x[2] - c[2];
  ct.fv = [fr.v[0] + (w[1] * dz - w[2] * dy), fr.v[1] + (w[2] * dx - w[0] * dz), fr.v[2] + (w[0] * dy - w[1] * dx)];
  ct.ca = cross(W1.a, rw);
  if (ct.piv) ct.cp = cross(ct.piv.a, ct.piv.r);
  if (reaction) reaction.at(ct, x);
}

// What a mechanism's contacts push back on the frame's rigid body with over a step: each push as
// Rapier's applyImpulseAtPoint would add it, in the same order, in its own 32-bit floats (velocity
// += impulse x inverse mass, spin += world inverse inertia x (r x impulse), each skipped for a zero
// vector as Rapier does), and the body's velocities set once at the end: the same velocities to
// the bit (tools/samecheck.mjs) for one call into the physics engine instead of one per push
// (~2,000 a step in a 3v3 of six physical robots, ~0.9 us each)
const f32 = Math.fround;
class Reaction {
  constructor(body, fr0) {
    this.body = body;
    this.com = fr0.com; // (the body's own center of mass, as the engine has it: worldCom)
    this.lv = fr0.v; this.av = fr0.w; // (its linvel and angvel: 32-bit values)
    this.ready = false;
    this.any = false;
  }
  _init() {
    const m = this.body.effectiveInvMass(), e = this.body.effectiveWorldInvInertia().elements;
    this.m0 = m.x; this.m1 = m.y; this.m2 = m.z;
    // (copied now: the matrix's buffer is the engine's scratch, overwritten by its next call)
    this.e = [e[0], e[1], e[2], e[3], e[4], e[5]];
    this.l0 = this.lv[0]; this.l1 = this.lv[1]; this.l2 = this.lv[2];
    this.a0 = this.av[0]; this.a1 = this.av[1]; this.a2 = this.av[2];
    this.ready = true;
  }
  // a contact's point as the engine takes it, relative to the center of mass
  at(ct, x) {
    const c = this.com;
    ct.rx = f32(f32(x[0]) - c[0]); ct.ry = f32(f32(x[1]) - c[1]); ct.rz = f32(f32(x[2]) - c[2]);
  }
  add(Jx, Jy, Jz, rx, ry, rz) {
    if (!this.ready) this._init();
    const jx = f32(Jx), jy = f32(Jy), jz = f32(Jz);
    const tx = f32(f32(ry * jz) - f32(rz * jy)), ty = f32(f32(rz * jx) - f32(rx * jz)), tz = f32(f32(rx * jy) - f32(ry * jx));
    if (jx !== 0 || jy !== 0 || jz !== 0) {
      this.l0 = f32(this.l0 + f32(jx * this.m0)); this.l1 = f32(this.l1 + f32(jy * this.m1)); this.l2 = f32(this.l2 + f32(jz * this.m2));
      this.any = true;
    }
    if (tx !== 0 || ty !== 0 || tz !== 0) {
      const e = this.e;
      this.a0 = f32(this.a0 + f32(f32(f32(e[0] * tx) + f32(e[1] * ty)) + f32(e[2] * tz)));
      this.a1 = f32(this.a1 + f32(f32(f32(e[1] * tx) + f32(e[3] * ty)) + f32(e[4] * tz)));
      this.a2 = f32(this.a2 + f32(f32(f32(e[2] * tx) + f32(e[4] * ty)) + f32(e[5] * tz)));
      this.any = true;
    }
  }
  apply() {
    if (!this.any) return;
    this.body.setLinvel({ x: this.l0, y: this.l1, z: this.l2 }, true);
    this.body.setAngvel({ x: this.a0, y: this.a1, z: this.a2 }, true);
  }
}

// A bench's ball path and sub-stepped shooter, both handed every FUEL each step: the shooter carries
// the path's surfaces given (its hood), and the path leaves them to it (Mechanism.step's skip; in
// play physical.js does this for the FUEL its shooter has)
export function handOff(path, shooter, surfaces) {
  for (const sf of surfaces) if (!shooter.surfaces.includes(sf)) shooter.surfaces.push(sf);
  const set = new Set(surfaces), step = path.step.bind(path);
  path.step = (dt, balls, together = null, skip = null) => step(dt, balls, together, skip ?? { surfaces: set, balls: new Set(balls) });
}
