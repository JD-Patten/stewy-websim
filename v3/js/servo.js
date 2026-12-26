// Feetech STS3215 at 7.4 V, simulated every physics step.
//
// Datasheet, C001 at 7.4 V: stall torque 19.5 kg·cm (1.91 N·m), no-load speed 0.192 s/60° (5.45 rad/s),
// stall current 2.5 A, no-load current 0.15 A, 12-bit magnetic encoder (4096 steps/rev),
// gear ratio 1:345. (Until Dec 26 this file used the 12 V version's 0.222 s/60° and 2.7 A by mistake.)
// C044 and C046 are the faster-geared 7.4 V versions, also from their datasheets. Everything else here is an estimate until it's measured on the bench:
//   - motor: a DC-motor line, torque = stall · (duty − ω/ω0), clamped to ±stall.
//   - position loop (firmware P = 32, D = 32, I = 0): reaches full duty at about 20 steps
//     (1.76°) of error; D adds damping on the measured speed.
//   - dead zone: 1 step either side (registers 26/27 default to 1).
//   - goal speed / acceleration (registers 46 and 41): 0 means as fast as possible, like the
//     servo; otherwise the setpoint ramps toward the goal.
//   - reflected rotor inertia (armature, in the MJCF): 0.0062 kg·m², gearbox friction 0.03 N·m.
const COMMON = { steps: 4096, fullDutySteps: 20 /* error (steps) that gives 100% duty */, kdDuty: 0.08 /* duty per rad/s of measured speed */, deadband: 1 /* steps */ };
const KGCM = 0.0980665;
// reflected rotor inertia and gear friction are estimates at 1:345, scaled with the gearing
const version = (name, ratio, kgcm, secPer60, stallCurrent, idleCurrent) => ({
  ...COMMON, name, ratio, stallTorque: kgcm * KGCM, noLoadSpeed: Math.PI / 3 / secPer60, stallCurrent, idleCurrent,
  armature: 0.0062 * (ratio / 345) ** 2, friction: (0.03 * ratio) / 345,
});
export const VERSIONS = {
  C001: version("STS3215 C001, 1:345", 345, 19.5, 0.192, 2.5, 0.15),
  C044: version("STS3215 C044, 1:191", 191, 16, 0.116, 3.8, 0.42),
  C046: version("STS3215 C046, 1:147", 147, 14.4, 0.094, 3.3, 0.5),
  // not a product: C046's motor behind the gearing that jumps highest in rl/unified/jump.py
  X70: version("Made-up 1:70 version", 70, (14.4 * 70) / 147, (0.094 * 70) / 147, 3.3, 0.5),
};
export const STS3215 = VERSIONS.C001;

const STEP = (2 * Math.PI) / STS3215.steps;

export class Servo {
  constructor(spec = STS3215) {
    this.s = spec;
    this.kp = 1 / (spec.fullDutySteps * STEP);
    this.reset(0);
  }
  reset(q) {
    this.goal = q;        // last goal written over the bus (rad)
    this.set = q;         // internal setpoint after the speed/acc profile
    this.setVel = 0;
    this.torque = 0;
    this.duty = 0;
    this.measured = q;
  }
  // goal: rad. speed: rad/s (0 = max). acc: rad/s² (0 = max). torqueLimit: 0..1
  command(goal) { this.goal = Math.round(goal / STEP) * STEP; }

  // one physics step: joint angle q and speed w (from the sim), returns motor torque (N·m)
  update(q, w, dt, speed = 0, acc = 0, torqueLimit = 1) {
    // setpoint profile
    if (!speed && !acc) { this.set = this.goal; this.setVel = 0; }
    else {
      const vmax = speed || 1e9, amax = acc || 1e9;
      const err = this.goal - this.set;
      // fastest speed that can still stop at the goal
      const vStop = Math.sqrt(2 * amax * Math.abs(err)) * Math.sign(err);
      const vWant = Math.max(-vmax, Math.min(vmax, vStop));
      const dv = Math.max(-amax * dt, Math.min(amax * dt, vWant - this.setVel));
      this.setVel += dv;
      this.set += this.setVel * dt;
      if ((this.goal - this.set) * err <= 0) { this.set = this.goal; this.setVel = 0; }
    }
    // encoder
    this.measured = Math.round(q / STEP) * STEP;
    const err = this.set - this.measured;
    let duty = Math.abs(err) <= this.s.deadband * STEP ? 0 : this.kp * err - this.s.kdDuty * w;
    duty = Math.max(-torqueLimit, Math.min(torqueLimit, duty));
    this.duty = duty;
    const ts = this.s.stallTorque;
    let tau = ts * (duty - w / this.s.noLoadSpeed);
    tau = Math.max(-ts * torqueLimit, Math.min(ts * torqueLimit, tau));
    this.torque = tau;
    return tau;
  }
  get load() { return this.torque / this.s.stallTorque; }          // −1..1
  get current() { return this.s.idleCurrent + (this.s.stallCurrent - this.s.idleCurrent) * Math.abs(this.load); }
}
