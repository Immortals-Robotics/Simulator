# Physics audit (2026-12-25)

Audit of `ssl-sim-core` at `587c7ab` against what four-wheel omnidirectional
robots and a golf ball on carpet actually do. Method: read every model,
derive what the equations imply, then run each claim as an experiment against
the core (numbers below are measured, not estimated). The fixes in §3 are
implemented in the same change as this document; §5 lists the acceptance
tests that pin them.

## 1. Verdict

The ball model and the calibration are sound. The robot drive and the
dribbler are not, and the cause is the same in each case: **a sub-model was
derived and unit-tested in isolation, in a frame or a setting where its error
cannot show**, and nothing tested the composition.

- The acceleration limiter was tested with pure translation or pure rotation,
  never both. It limits the derivative of a robot-frame vector, which is not
  an acceleration once the robot turns.
- The wheel controller was tested forward and with the limits off sideways,
  never for heading while accelerating sideways. A per-wheel P loop on an
  asymmetric wheel layout couples sideways acceleration into yaw.
- The dribbler budget was tested with "no ground friction". In the world the
  imposed back-spin adds the full carpet friction on top of the budget.
- The contact spin rule was chosen without checking it against the way the
  restitution numbers were measured.

So these are modelling errors, not typos, but each has a small, well-defined
correction. None needs a different architecture.

## 2. What is right

- **Flat ball**: the two-phase slide/roll model is the correct rigid-sphere
  result. Sliding friction `a_s` decelerates the centre and spins the ball up
  at `a_s / p` (`p = I / m r²`), the slip dies after
  `t = c p / ((1 + p) a_s)`, and a spinless kick rolls at `v0 / (1 + p)`. The
  code matches the derivation term by term, the closed form for the
  speed-dependent roll law is correct, and stepping it per substep is exact.
  A force applied to a rolling ball yields `F / (m (1 + p))`, as it should.
- **Chips**: ballistic flight with fitted per-bounce damping. Air drag on a
  golf ball at 6.5 m/s is 0.24 m/s², about 2 % of gravity; ignoring it is fine.
- **Integration**: results are step-size independent. Robot end pose, kicked
  ball distance and a hull rebound agree to 4 mm / 0.02 rad between 0.25 ms,
  1 ms and 5 ms substeps.
- **Calibration**: ball, contact, kick, dribble and limiter values were fitted
  from ten 2026 game logs (`calibration/dynamics.md`). The numbers are good;
  three of the models they feed do not reproduce them (F3, F4, F5).
- **Structure**: the core is a plain library with no I/O, threads or protobuf,
  so it can become a crate of the Rust Tyr workspace as it is.

## 3. Findings and fixes

### F1. The acceleration limit acts in a rotating frame (drive)

`limit_setpoint` slew-limits a robot-frame setpoint. For a robot holding a
world velocity `v` while turning at `ω`, that vector rotates at `-ω` in the
robot frame, so the limiter sees a fictitious acceleration `|v| ω` and removes
it. Conversely a constant robot-frame command with spin, which is a circle
needing centripetal acceleration `v ω`, is not limited at all.

Measured: 2 m/s straight line while spinning gives 1.45 m/s at 2 rad/s and
0.34 m/s at 6 rad/s (both drive models). Constant local 2 m/s with 8 rad/s in
`ideal` mode holds 2.0 m/s, i.e. 16 m/s² against a 3.5 m/s² limit.

Fix: the limiter state is a world-frame velocity. Each substep the commanded
twist is rotated into the world with the current orientation, rate-limited
there, and rotated back for the wheels. The limit then bounds true (inertial)
acceleration: straight-line motion is unaffected by spin, and a tight circle
slows to `v = a_max / ω`.

### F2. Reversals brake at the speed-up limit (drive)

The limiter picks "brake" when `|target| < |setpoint|`. Reversing 3 → −3 m/s
flips to the speed-up limit almost at once: 865 ms to zero against 619 ms for
a plain stop.

Fix: braking is defined by direction. Head-on (`Δv` opposite to `v`) the
brake limit applies, sideways or forward the speed-up limit, and in between
the two are joined by a half ellipse. A hard switch at `Δv · v = 0` does not
work: a robot on a circle sits exactly there and flickers between the limits.
Angular uses `Δω · ω < 0`.

### F3. Sideways acceleration turns the robot (drive)

Wheel forces are `K (u* − u)` per wheel. With wheels at ±60° and ±135° the
resulting body gain matrix `Jᵀ K J` has an off-diagonal term
`K R Σ cos φ = −0.414 K R` between `vy` and `ω`, so the lag that produces
sideways force also produces torque. Real robots run PI wheel loops or a gyro
heading loop and do not show this.

Measured at default limits: accelerating sideways to 3 m/s turns the robot
6.5° and puts it 12 cm off its line after 1.5 m; a diagonal stop from 2.5 m/s
swings the heading 7.8°. Steady speed sits 1.3 % low because a P loop needs an
error to hold against roller drag.

Fix: velocity control is done on the body, not per wheel. The wrench
`(m e_v / τ, I e_ω / τ)` for the twist error `e` is distributed to the wheels
with the minimum-norm solution `f = A (AᵀA)⁻¹ w` (`A` rows
`(−sin φ, cos φ, R)`), then each wheel force is clamped by motor force and
traction as before. Unsaturated, all three axes are decoupled first-order
lags with time constant `τ` (`drive.velocity_time_constant`, 20 ms, replacing
`velocity_gain`); saturated, the robot still slips and yaws, which is real.

### F4. The traction envelope is below the measured braking (drive)

Four omni wheels cannot deliver `μ m g` in every direction. With equal wheel
loads the limit is `μ g Σ|t_i · d| / 4`: 0.79 `μ g` forward, 0.60 `μ g`
sideways. At the defaults (`μ = 0.8`, 6 N per wheel) that is 6.2 m/s² forward
and 4.7 m/s² sideways, below the default brake limit of 5.0 m/s² and far below
the 5.2 to 8.3 m/s² p99 braking in the logs. The logs also show acceleration
flat up to top speed, the signature of a limiter with traction to spare.

Fix: defaults `mu_drive = 1.2`, `max_wheel_force = 8.0` N, giving 9.3 m/s²
forward and 7.1 m/s² sideways, so the measured limits are reachable in every
direction with margin. These two numbers are inferred, not fitted. Braking
without turning the robot saturates a little earlier on the diagonals (5.5 to
6 m/s²): every limits preset brakes at its limit with no heading change
except `fast` (6.0 m/s²), which reaches 5.93 and swings 0.07 rad at 135°.

### F5. Ball spin is mirrored at contacts (ball)

On a contact the ball's spin is mirrored about the contact plane and scaled
by 0.6. Two consequences:

1. A rolling ball leaves a wall or robot with spin pointing the new way, so
   carpet friction speeds it up after the bounce. The restitution numbers were
   measured as velocity medians 15 to 110 ms after contact, i.e. they already
   include what the carpet does. Measured in the simulator: a rolling ball
   rebounds from the kicker face at 0.33 of its speed, against the fitted
   0.19; from the hull at 0.53 against 0.48.
2. A dribbled ball carries back-spin. When the dribbler slips, the next face
   contact turns that into forward spin and the carpet drives the ball out of
   the mouth at about 0.15 m/s. A brief slip becomes a lost ball.

Fix: a contact leaves the ball rolling at its outgoing horizontal velocity
(the rule already used for bounces on the carpet and on robot tops). The
fitted coefficients then mean what was measured, for rolling and sliding
balls alike. An airborne ball keeps its spin on side contacts, so the chip
model still recognises the first bounce. `spin_retention` is removed.

### F6. The dribbler holds twice as hard as calibrated, then ejects (dribbler)

The hold budget (3.0 ± 1.0 m/s², fitted as the robot acceleration at ball
loss) is physically the carpet friction on a back-spun ball, `μ g ≈ 3.3`.
The model applies the budget as a force **and** imposes back-spin, and the
ball model then adds the real carpet friction on top. A nominal robot keeps
the ball through a 5 m/s² stop from 2 m/s; the effective limit is about
6.3 m/s² for as long as the 1 m/s of imposed slip lasts. After a slip the
budget acts on a rolling ball at 2/3 strength and F5.2 pushes the ball out.
The unit tests state that they run "with the dribbler only (no ground
friction)".

Fix: the budget is the only holding force. The dribbler accelerates the
ball's spin together with its velocity, so it adds no slip in either state:
the budget acts at full strength whether the ball is held or slipping, and
the carpet adds nothing. (Setting the spin to the seat's surface velocity,
the first attempt, is itself slip once the ball lags the seat and brought the
double count back.) The back-spin constants and `roller_radius` go away. The
rest snap of the ball model is off for a substep in which a dribbler pushes,
otherwise the 3 mm/s a substep adds can never start a resting ball.

Measured after the fix, nominal robot: braking holds at 3.2 m/s² and loses
the ball at 3.5; reversing and strafing hold at 2.5 and lose it at 3.2. With
the default limits (3.5 speed-up, 5.0 brake) a robot that uses its full
acceleration while dribbling now loses the ball, as real ones do; strategy
code has to drive gently with the ball. Turning also counts: at the default
40 rad/s² the seat accelerates at about 3.9 m/s², above the 3.0 budget, so a
commanded spin of 5 rad/s or more drops the ball.

### F7. Smaller defects

- **Kick while turning**: the kick replaces the ball velocity with the robot
  centre velocity plus the kick. The ball sits 97 mm out, so at 5 rad/s it
  should keep 0.48 m/s sideways (7° at 4 m/s); it gets 0.02. Fix: use the
  hull surface velocity at the ball.
- **Kick has no command timeout**: motion and dribbler stop 0.1 s after the
  last command, a pending kick still fires 30 s later. Fix: same timeout.
- **`command_delay` is not implemented**: commands act on the next substep,
  so the control loop is one radio latency shorter than on real robots.
  Fix: a per-robot delay queue in the core; `realistic` uses 10 ms (an
  assumption until measured on our radios), `none` keeps 0.
  `SimConfig::default()` carries the 10 ms, so a library user who sends a
  command and steps once sees it act 10 substeps later. When the queue is full
  it delivers the oldest command early rather than dropping it.
- **Glue dribbler ignored at start**: `World::new` does not apply
  `simulate_dribbling = false`; only `set_realism` does.
- **`by_force` movers never stop spinning**: nothing damps `ω` while pushed.
- **No preset for our own robots**: limits presets exist for TIGERs, ER-Force
  and KIKS. Added `immortals` from the GO26 logs: speed-up 3.2, brake 4.1 m/s²,
  3.4 m/s, 10 rad/s, 40 rad/s².
- **Docs**: the README says dribbler units are handled (the simulator expects
  rpm, full hold at 10 000; clients must send rpm) and that building needs no
  extra setup (it needs `protoc`).

## 4. Not modelled, and why that is acceptable for now

| Effect | Size | Note |
|---|---|---|
| Weight transfer to the outer wheels | about 25 % load shift at 5 m/s² | changes which wheels slip first, only matters beyond the limiter |
| Motor torque falling with speed | unknown for our motors | logs show flat acceleration up to top speed for most teams; ours falls off above 2.5 m/s |
| Robot contacts apply no torque | robots do not spin each other | bodies are discs for impulses; pushing fights are still force-limited |
| Roller mechanics of the dribbler | lumped into the hold budget | loss is a threshold per robot, the logs show a hazard that rises with acceleration |
| Air drag and Magnus on chips | about 2 % of gravity | |
| Per-robot spread other than the dribbler | unknown | kick strength and wheel wear differ between real robots |
| Radio timing jitter | a few ms | only a constant delay is modelled |
| Our robot's ball seat | 0.118 m against the 0.097 m default | needs our real `center_to_dribbler` before it can be set |

## 5. Acceptance tests

Each is a test in `crates/ssl-sim-core/tests/` (`drive.rs`, `ball.rs`,
`command.rs`) that fails at `587c7ab`. They step a whole `World`.

| Finding | Test |
|---|---|
| F1 | 2 m/s world-frame line with 0, 2, 6, 10 rad/s spin: mean velocity within 3 % of (2, 0), both drive models |
| F1 | constant local 2 m/s with 8 rad/s, `ideal`: steady acceleration at the speed-up limit, never above the brake limit, steady speed `a_max / ω` |
| F2 | 3 → −3 m/s slows down in the same time as 3 → 0 |
| F3 | sideways step to 3 m/s: heading within 0.01 rad, path within 5 mm, speed within 1 % |
| F3, F4 | stop from 2.5 m/s in every 15° direction: deceleration (90 % to 10 % of the speed) at least 0.97 of the brake limit, heading within 0.02 rad |
| F5 | rolling ball at 3 m/s, 100 ms after contact: 0.50 ± 0.03 of its speed off the hull and off a board, 0.20 ± 0.03 off the kicker face |
| F6 | full world, nominal budget: ball kept through braking, reversing and strafing at 2.5 m/s², lost at 3.5 m/s² |
| F6 | a 30 ms over-budget jolt: ball re-seated within 0.3 s and never moving forward out of the mouth |
| F7 | kick at 5 rad/s keeps `ω × r` sideways; stale kick does not fire; delayed command acts after `command_delay`; glue at start; pushed robot stops spinning |
