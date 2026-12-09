# RocketSim observations for its developers

This project does **not** modify RocketSim. Since 2026-12-08 it accepts any compatible crates.io `rocketsim` release from 0.4.1 (`rocketsim = "0.4.1"`, with `glam = "0.34.2"`; the newest is assumed best, and every file records the release that simulated it; 14, 15, 16); from 2026-12-04 any from 0.4.0; from 2026-11-03 any from 0.3.5; from 2026-11-01 any from 0.3.4; from 2026-10-27 any from 0.3.3 (13); from 2026-10-23 any from 0.3.2; from 2026-10-09 any 0.2 release from 0.2.9; it depended on exactly 0.2.7 (identical to `v3-rust` `dc5d60e`, 2026-10-06) from 2026-10-07; it was pinned to `9910c58` (2026-10-01, 0.2.4) until then, to `0b02051` (2026-09-28, 0.2.1) until 2026-10-04 and to `79f4d22f` (2026-08-26) until 2026-09-29, and entries below say what changed between those. **Re-check at 0.2.7 (2026-10-07):** every reproduction gives the same numbers as at `9910c58` to the printed precision apart from last digits (RESULTS.md, "RocketSim `9910c58` to crates.io 0.2.7"); no status changes, and the flipping car still reports |w| 7.45 rad/s. **Re-check at `9910c58` (2026-10-04):** the reproductions of every entry (`simulate_hit_probe` with scale 1 and 3, `simulate_flip_profile`, `diagnose_contact_model` with and without the impulse, `diagnose_contact_fit`, `diagnose_contacts`, `audit_tick_integrality`, `audit_car_tick_integrality`, `rlbot_onestep`) give the same numbers as at `0b02051` to the printed precision, apart from the last digit of a few tails, so no status changes; the flipping car still reports |w| 7.45 rad/s against the replay's 5.50. Where a difference from the game matters, the converter works around it in its own code. This file records apparent inaccuracies, with the evidence, the RocketSim source location, the workaround used here, and how sure we are, as hints for the RocketSim developers.

**How to read the evidence.** Replay packets are exact 120 Hz server states (`RESULTS.md`, "Replay packets are exact server ticks"): where RocketSim, started from one packet, disagrees with a later packet at that packet's exact tick, and the cause is not an unobserved player input, the discrepancy points at RocketSim. Sparse packets and missing inputs (pitch, roll, hold lengths) limit how much can be attributed. All measurements use the 60 `replays/train` replays unless noted; `replays/test` is untouched.

Status labels: **verified** (isolated with a reproduction), **fixed upstream** (verified present at `79f4d22`, absent at `0b02051`), **suspected** (mechanism visible in the source or data but not isolated), **open** (unexplained residual).

## 1. Extra ball-car hit impulse never reaches the ball (fixed upstream in `0b02051`)

- **Status at `0b02051`.** Fixed: `Ball::on_hit` now applies the extra impulse "after contact solving" with `accum = false`. With no workaround, a 2,000 UU/s head-on hit sends the ball out at 2,662 UU/s (it was 1,531), scaling `ball_hit_extra_force_scale` 1, 2, 3 now gives 2,662, 3,793, 4,925 UU/s, and against 1,746 real touches the simulated hit impulse is 975 UU/s against 990 real (direction cosine 1.00, ball velocity error p50 11.4 UU/s, 84.5% of touches produce a sim hit after the 2026-09-29 diagnostic fix, 78% before). The workaround (`apply_hit_extra_impulse`) was switched off because it would double count, and removed in the release clean-up (tag `pre-cleanup` has it). The rest of this entry describes `79f4d22`.
- **Symptom.** A ball hit gets about half the real impulse. Starting from a nearly exact car and ball state, RocketSim's ball impulse after a touch had a median of 526 UU/s against 1,007 UU/s in the replay (direction correct, median cosine 0.97); a 2,000 UU/s car drives through a stationary ball and sends it out at 1,531 UU/s, slower than the car (which keeps 1,757 UU/s).
- **Cause.** `Ball::on_hit` (`sim/ball/base.rs`, ~244-295) adds the extra impulse with `add_impulse(..., accum = true)`, i.e. to `accum_lin_vel`. `Arena::step_tick` clears the accumulators at its start (`sim/arena/base.rs:477`, `clear_accum_forces`), and the solver reads them when it builds its solver bodies (`bullet/dynamics/constraint_solver/solver_body.rs:47`). The hit callback (`on_car_ball_collision`, `sim/arena/base.rs` ~883-908) runs during contact processing, after that read, so the impulse is discarded on the next tick's clear. The `CarHitBall` event still reports it (`extra_hit_vel`).
- **Evidence.** Scaling `ball_hit_extra_force_scale` 1, 2, 3 changes the reported `extra_hit_vel` (1,133, 2,267, 3,400 UU/s for the 2,000 UU/s probe) but the ball's speed after the hit is identical (1,530.6 UU/s). Every RocketSim revision in the local cargo cache (2026-06-22 to 2026-08-26) has the same code. Reproduce: `simulate_hit_probe` (`EXTRA_SCALE=3`), `diagnose_contact_model replays/train [scale]` (the `NO_APPLY` and `--no-apply-hit-impulse` switches that applied the workaround went with it; check out `pre-cleanup` to rerun them).
- **Workaround here.** `conversion::step_tick_with_hit_impulse` adds each `CarHitBall.extra_hit_vel` to the ball's velocity at the end of the same tick (`apply_hit_extra_impulse`). With it, the sim-hit impulse is 1,001.5 UU/s against 1,008.5 real (direction cosine 0.99-1.00), real-touch ball velocity error p50 falls from 561 to 28 UU/s, and corpus ball velocity p99 from 1,073 to 467 UU/s.
- **Hint.** The extra impulse probably needs to act on the ball's velocity immediately (or be applied to the accumulator in a place the solver still reads), rather than being accumulated for the next solver setup. Other `accum = true` impulses added from contact callbacks would have the same problem: `Ball::on_world_hit` (Heatseeker wall bounce, Snowday puck stick) matches that pattern but is outside soccar and was not tested. Car-car bump impulses use `vel_impulse_cache` instead and were not checked against replays.

## 2. Speed limits are applied at the start of the next tick, so reported states exceed them (verified; still present at `0b02051`)

- **Status at `0b02051`.** Unchanged: `Arena::step_tick` still limits and quantizes at the start of the tick (it now also syncs the cached state after the limit, before the flip torque is added), and a flipping car still reports |w| = 7.45 rad/s in `simulate_flip_profile` where the replay shows 5.50.
- **Symptom.** A flipping car reports angular speed up to about 7.5 rad/s (7.44-7.71 seen) although the game's recorded states never exceed 5.50 rad/s (in flips the replay magnitude sits at exactly 5.50).
- **Cause.** `Arena::step_tick` applies `limit_vels(car::MAX_SPEED, car::MAX_ANG_SPEED)` (5.5 rad/s) and `quantize` at the beginning of the tick (`sim/arena/base.rs` ~481-495), and the flip then adds up to `flip::TORQUE` x `TICK_TIME` = 260/120 = 2.17 rad/s after the limit (`sim/car/base.rs` ~313-380). The trajectory is unaffected (the next tick limits again) but the state read after a step is not a limited state. The flip's `SPIN_CAP_X/Y` (7.44/7.23) are applied to `rb.ang_vel.x/.y`, which are world-frame components, so they cap the wrong quantity for a rotated car; they only look intended for the flip's own axes.
- **Evidence.** `simulate_flip_profile` (reported |w| 7.44-7.71 while flipping, limited 5.50); the same pattern applies to linear speed (2300 UU/s) and the ball (6 rad/s, 6000 UU/s).
- **Workaround here.** The converter limits the reported state after each step (`limit_reported_velocities`): one-step car angular velocity p90 2.081 to 1.322 rad/s.
- **Still present at 0.4.1 (verified, 2026-12-08).** The limits run in `limit_and_quantize_car` (`src/sim/quantize.rs:209`) from the start of the car's tick (`src/sim/car/tick.rs:106`; `car::MAX_ANG_SPEED` 5.5 at `src/sim/consts.rs:252`), so `get_car_state` after `step_tick` is the pre-limit state. v2's frame rows were limited (`simulate/updates.rs::limit_velocities`), but its tick rows (the simulated ticks between frames, 2.0) were not: in train 1v1 and 3v3 files 10.1% and 4.2% of simulated car rows were over a limit (angular speed up to 49 rad/s, speed up to 4210 UU/s; reported downstream as gyre item 40). The LAN server truth (722,374 car rows of the two RLBot recordings) never exceeds either limit beyond float rounding (max 2300.0012 UU/s and 5.500013 rad/s). Tick rows now show the limited values with RocketSim's own `limit_length` arithmetic (`convert.rs::car_row`); the arena is untouched, and restoring a limited state and stepping it is bit-identical to stepping the unlimited one (`crates/replicar/tests/speed_caps.rs`). A user that steps RocketSim directly reads the same pre-limit states.
- **Hint.** Apply the limits (and quantization) at the end of the tick, or expose a limited/quantized state getter. Replay states also appear to be quantized (ball position error floors at about 0.005 UU); reported RocketSim states are not, because quantization also happens at the start of the tick (suspected, not isolated).

## 3. Ball-car contacts missed or invented near the contact threshold (open; slightly better at `0b02051`)

- **Status at `0b02051` (corrected 2026-09-29).** 270 of 1,746 real touches (15.5%) get no `CarHitBall` when the car packet is at the ball packet's tick or one tick before it (10.6% and 26.8% respectively). An earlier version of this entry said 22% and a fall from 87% to 51%; that came from a bug in the diagnostic (the car packet one tick early was stepped a tick short), fixed in `diagnose_contact_model`.
- **Symptom.** With the impulse restored (item 1), hits that occur match the real impulse (971 vs 990 UU/s, direction cosine 1.00), but 15.5% of real touches still produce no `CarHitBall`. In a separate cut at `79f4d22`, 1,807 intervals had a sim hit with no real touch (not re-measured).
- **Attribution (2026-09-29, `diagnose_contact_fit`, train and validation).** Not mainly car state: the unshifted car reaches its own next packet within about 1 UU for touches with short intervals, and start-position shifts that make a touch reproduce (p90 5.7 UU, no systematic direction in the car frame, no hitbox-specific offset) make the car's next-packet position worse. Relative car/ball tick alignment explains up to about 13 points (65% to 78% matched with the best per-touch timing of -1..+1 ticks; same-tick packets match 78% at the measured alignment). Of the sim misses, the median closest hitbox-to-ball gap is +2.2 UU (a near miss within one tick of relative motion), about 10% show more than 6 UU of hitbox overlap without a `CarHitBall` (possibly a hint about which contacts RocketSim registers, unexamined), and a similar share are more than 99 UU apart (likely another car or object). Reproduce: `diagnose_contact_model replays/train 1 --no-apply-hit-impulse`, `diagnose_contact_fit replays/train`, `diagnose_contacts`.

## 4. False demolitions on actively driven cars (observed; about halved at `0b02051`)

- **Symptom.** When RocketSim was stepped with car states injected from replay packets, it sometimes marked a car demolished (and later auto-respawned it elsewhere) while the replay's pawn stayed active: 296 simulated demolition flags on each of train and validation, all corrected in the converter (`active_pawn_demo_corrections`).
- **Status at `0b02051`.** The converter's corrections fall from 300 to 162 (train) and 282 to 140 (validation) per split, consistent with the upstream demo/bump cone gating commits ("Gate Normal demos on rectangular cone", "Gate bumper on rectangular cone"); some remain.
- **Note.** Possibly caused by state injection (bump/supersonic timers not following the injected states) rather than by simulation itself; not isolated.

## 5. API limits for replay-driven use (limitation)

- Still true at `0b02051`. `set_car_state` takes the whole `CarState`, including `handbrake_val` (a ramp of +5/s held, -2/s released that scales handbrake friction), which a packet cannot supply; a replay tool has to carry it itself (the converter's arena does, and a per-pair test that starts it at zero overstates errors near handbrake use). Wheel contacts are now `[Option<RaycastHitInfo>; 4]` (hit point, normal, fraction) and `last_extra_hit_tick` moved from the ball to each car, so a snapshot needs more than booleans to restore exactly; the serialized schema keeps booleans and the converter rebuilds contacts with default hit info. A live arena cannot adopt an absolute tick count, RNG state, or private physics, contact and wheel caches, so a snapshot cannot be an exact continuation point. `set_car_state` requires the caller to set `is_on_ground` and wheel contacts consistently. A state restore API (or documented list of what a setter does and does not reset) would help replay tooling.

- **No arena snapshot (2026-10-07).** `Arena` does not implement `Clone` and has no snapshot/restore of its full state, so a tool that tries many candidate inputs from one starting state must re-simulate the shared prefix for every candidate, and a scratch arena's history (tick count, contact caches) carries from one trial to the next. In this converter about 85% of a conversion is such trials (`replicar-eval` `profile`: the ground control timing fit 38%, the flipping car's air-control solve 34%; RESULTS.md, "v2: search for speed and accuracy gains"); an exact copy of an arena would let the trials branch from a shared prefix and run in parallel without changing results.

Measured on 2026-09-30 with an RLBot recording (`rlbot_onestep`): a car in the game's `Jumping` state (on the ground for its first ticks) restored with `is_on_ground = false` and no wheel contacts gained about 500 UU/s of horizontal velocity in one tick (frame 1118 of the recording, player 1); with the contacts set consistently the same steps match the game (jump-window velocity p90 1,075 UU/s to 8 UU/s over 12 ticks). This is the consistency requirement above, with its measured effect.

- **Not bit-identical across platforms (2026-10-07; verified cause class, site suspected).** At `0.2.7`, the same
  scripted arena (four Octanes, controls from an integer hash, `reset_to_random_kickoff(Some(7))`) gives states that
  differ in the last bit between `x86_64-pc-windows-msvc` and `x86_64-unknown-linux-gnu` from tick 135 (a car in the
  air); positions still agree to 1e-4 UU at tick 1,000. Reproduction: `replicar-eval` `platform_probe
  <collision_meshes> 1` on both, and diff the lines; `platform_probe --libm` shows that Rust's `f32::sin`, `cos`,
  `powf` and `atan2`, which call the platform's maths library (the MSVC runtime, glibc), return different bits for
  some of a million inputs. RocketSim calls them every tick, for example in the rotation integrator
  (`src/bullet/linear_math/transform_util.rs`, lines 34 and 37: `half_angle.cos()`, `half_angle.sin()`) and in
  rigid-body damping (`src/bullet/dynamics/rigid_body.rs`, line 362: `powf`); which call diverges first was not
  isolated. Effect in replicar: the same replay converted on Windows and Linux is bit-identical in about 99% of rows
  and within 2 UU in the rest (6 train replays), but a file's resimulation cannot be reproduced on the other
  platform. Workaround: the header records the platform and resimulation refuses another platform's file. A
  portable implementation of these functions (the `libm` crate, or glam's `libm` feature for its own) would make
  runs reproducible across platforms.

## 6. Agreement worth knowing (positive validation)

Rechecked at `0b02051` with the same audits: whole-tick ball flight position error p50/p99 0.0051/0.014 UU (0.0050/0.013 at `79f4d22`), 95.1% of 101,202 pairs below 0.01 UU (97.3% before), velocity 0.010 UU/s unchanged, airborne car ballistic pairs 89.7% below 0.01 UU (91.5% before). The small change is not investigated.


- Ball flight including gravity, drag and ground/wall bounces is reproduced to the replay's storage precision: whole-tick RocketSim stepping matches the next packet with position error p50/p99 0.005/0.013 UU and velocity 0.010/0.016 UU/s on 101,202 clean free-flight ball pairs (`audit_tick_integrality`), and airborne input-free car motion is ballistic-exact in 91.5% of 5,536 pairs (`audit_car_tick_integrality`). Roll-dominant flips match the real ramp and 5.50 rad/s roll hold; jump, dodge and aerial-torque constants were not contradicted.
- Differences that are **not** RocketSim errors: pitch-dominant and diagonal flips fade their pitch component in the replays because players cancel flips (opposite pitch input), which the replay does not carry; RocketSim models the cancel (`1 - |pitch|` on the flip pitch torque). Jump start ticks fitted against packets tend to be about 3 ticks after the jump counter's frame time with a weakly determined hold length (`diagnose_jump_timing`), which may reflect the jump force profile or what the counter marks; unresolved.

## 7. Open leads

- **Flips drift from the game with the true inputs (open).** `rlbot_onestep` (2026-10-01; RESULTS.md, "Why the near-ground flips are refused: RocketSim itself"): restoring the true state and replaying every tick's true input for 12 ticks, both LAN games, all cars, gives rotation error p90 1.56 deg and angular velocity p90 0.29 rad/s in flip frames (1.4 / 2.4 deg in the air with and without boost; 1.6-2.2 deg in landing or takeoff and near other cars; position p99 29-56 UU near contacts). Part of the boundary-value solve's refused flip intervals is this deviation rather than missing controls. Not isolated to a RocketSim mechanism (candidates: the flip torque profile, entry 2's speed limit, the cancel gate); measured at `0b02051`; the `9910c58` and 0.2.7 re-checks reran `rlbot_onestep` with the same numbers to the printed precision.

- Ground driving: the converter's car model has a systematic velocity error (median 11-14 UU/s) and rotation p90 near 2.5 deg while driving with known throttle, steer and handbrake. Attributed on 2026-09-30 (`RESULTS.md`, 'An RLBot recording with every car's true state and inputs'): with the true state, the true inputs (the packet at n+1 holds the input applied in tick n to n+1) and RocketSim's smoothed handbrake carried, ground driving reproduces the game to 0.02 UU p90 and 0.1 UU/s over 12 ticks (139,709 car-steps, 4 cars), so the remaining error is unobserved or mistimed inputs and carried state, not RocketSim's ground model. Verified.

Keep this file current: add each apparent inaccuracy when found, with a reproduction command, RocketSim file and line at the pinned revision, the measured effect, the workaround, and the status.

## 8. Upstream changes noticed while updating (not evaluated)

From `9910c58` to 0.2.7 (= `v3-rust` `dc5d60e`; RESULTS.md, "RocketSim `9910c58` to crates.io 0.2.7"), the commits that touch the simulation: suspension strengths from the mass distribution (`9f2667f`), wheel impulses applied inside the raycast loop (`6197beb`), throttle and steer quantized where forces use them (`8803d52`), dodge direction quantized like air control (`f4a5d42`), the dodge deadzone separated from the flip torque direction (`ea35505`), and the boost pad AABB sized by the cylinder radius (`26c48d3`); measured neutral on this corpus. From `0b02051` to `9910c58` the re-check found no change in any reproduction.

141 commits separate `79f4d22` from `0b02051`. Besides the fixes above, notable for replay work: an RLPR replay harness and `rlpr_metric` example in `rocketsim_test` (a recording format for deterministic comparison), "Quantize AirControl inputs by asymmetric int8 rule" (controls are quantized, which may matter when inferring pitch/roll/steer), "Add pitch cancel time gate" (flip cancel), "Re-arm grounded jumps 15 ticks after jump end", per-wheel hit tracking with a `CarLanded` event, and a grid broadphase. The corpus improved slightly overall (see `RESULTS.md`, "RocketSim update").

## 9. The C++ bindings and the Rust port disagree on air throttle while boosting (verified, 2026-10-08)

- **Symptom** (reported by a user stepping replicar rows in mtheall's C++ bindings). An airborne car that boosts: the Rust port (`0.2.7`, `src/sim/car/base.rs`, around line 449) applies the air throttle force with scale 1 whenever boost is pressed or active, whatever the throttle; the C++ bindings add the throttle input on top.
- **Measured.** Bindings, airborne Octane, 12 ticks: forward acceleration 1,058.3 UU/s^2 at throttle 0, 1,125.0 at 1, 991.7 at -1. The game (RLBot LAN truth, both games, airborne boosting ticks above 300 UU, below 2,100 UU/s, no dodge in progress): median 1,057.7 UU/s^2 at throttle 0 (n 2,395) and 1,057.7 at throttle 1 (n 13,145). **The port matches the game; the C++ implementation adds 66.7 UU/s^2 per unit of throttle that the game does not.**
- **Workaround** (for users of the bindings): set throttle to 0 while an airborne car boosts. Nothing to change in replicar.
- **Also differing between the two** (bindings stepped, 2026-10-08; which matches the game not established): `jump_time` (the port's `jump_ticks` counts on every tick and restarts when a jump ends; the bindings' is 0 until a jump and counts from its start), `flip_time` (the port's stops at the end of the flip; the bindings' keeps counting while airborne) and the supersonic timer (the port counts time below 2,200 UU/s; the bindings count from when the car became supersonic). RLBot's `is_supersonic` is never true below 2,200 UU/s in the LAN recordings, so it cannot settle the maintain rule.


## 10. 0.2.8 and 0.2.9 against 0.2.7 (measured, 2026-10-09)

- **Changes that touch the simulation.** 0.2.8: flip vertical damping applied in a pre-pass, before another car's wheels read the car's velocity (`src/sim/arena/base.rs`, `apply_flip_zdamp_prepass` in `src/sim/car/base.rs`); the pitch lock also on the flip's first tick (`is_flipping`); air throttle only with no wheel in contact (`allow_air`); the sticky force's upward direction skipped without contact. 0.2.9: throttle dead zone 0.001 -> 0.01 (`THROTTLE_DEADZONE`, now `>`); air damping from the car state's angular velocity; the small-angle branch of the rotation integrator fixed (`src/bullet/linear_math/transform_util.rs`: it multiplied the whole term by the angle squared, so a body turning below 0.001 rad/s barely rotated); `ground_up_dir` gated by the sticky gate; `impl Clone for Arena`; a grid broadphase.
- **Against the game** (`rlbot_onestep`, RocketSim from the server's true state with the true inputs, LAN games 1 and 2): airborne without boost, velocity p90 1.5 -> 1.3 and 1.9 -> 1.6 UU/s (game 1, 4 ticks, the tick's and the next tick's input), 1.1 -> 1.0 (game 2), 3.0 -> 2.6 (game 1, 12 ticks); landing or takeoff velocity p50 3.9 -> 3.8 UU/s; nothing worse beyond the last printed digit. The other reproductions of this file (hit probe, flip profile, contact model, contacts): changes in the last digits only.
- **`Arena::clone` (0.2.9):** exact (a clone stepped alongside the original for 6,000 ticks stays bit-identical: four cars on scripted controls, the replicar-eval scratch probe of 2026-10-09), but about 1 ms per clone whatever the number of cars (964 us for one car, as much as 670 of its 1.4 us ticks; 641 us for six cars, 88 ticks). replicar's fits re-simulate 10-45 ticks per candidate, so branching their trials from a cloned prefix would be slower than re-simulating; a cheaper clone (it seems to copy something large and fixed per arena, perhaps the broadphase grid) would make it worthwhile.

## 11. Patch releases add public fields (0.2.11; verified, 2026-10-14)

- **Symptom.** RocketSim 0.2.11 added two public fields to `CarState` (`bump_cooldown_victim`, `jump_hold_broken`). replicar built `CarState` with every field listed (`crates/replicar/src/restore.rs`; v1 `src/restoration.rs`), so it no longer compiled: a downstream crate that accepts any compatible 0.2.x release breaks on a patch release. Cargo treats 0.2.x releases as compatible, so a fresh install of replicar 2.0.3 picks 0.2.11 and fails to build.
- **Workaround.** Those literals end with `..CarState::default()`: fields a later release adds start at their defaults (`clippy::needless_update` allowed there, since with a release that adds none the update is needless). Built and clippy-clean against 0.2.9, 0.2.10 and 0.2.11. A `#[non_exhaustive]` marker or a constructor upstream would make such additions non-breaking for every user.

## 12. 0.3: the car's contact cache is private, and `flip_time` changed in 0.2.12 (verified, 2026-10-23)

- **API (0.3.0).** `CarState`'s `is_on_ground`, `wheels_with_contact`, `world_contact_normal` and `prev_controls` moved
  into a private cache (`src/sim/car/car_state.rs`, `CarCache`) with getters; `Arena::set_car_state` now takes a
  `CarCore` and clears the contacts and sets the previous controls to the current ones, and `set_car_state_full`
  copies a whole `CarState` as `set_car_state` did. Setters exist for the ground flag with the wheels
  (`set_contact_flags`, placeholder hit fields) and for the previous controls (`set_prev_controls`), **but not for the
  world-contact normal**, which the car's next tick reads (sticky force, auto-flip, auto-roll), so a state restored
  from a snapshot cannot carry it. A struct literal cannot fill the private cache either, so a tool must start from
  `CarState::DEFAULT` and assign fields. **Workaround** in replicar (`crates/replicar/src/restore.rs`, v1
  `src/restoration.rs`): the normal goes in through the state's serde form (the `serde` feature), which serializes
  the cache. A `set_world_contact_normal` (or a full-cache setter for replay use) would remove the need. **0.4.0 adds
  it** (`CarState::set_world_contact_normal`, with `Arena::seed_car_world_wheel_normals` for the previous wheel
  normals); replicar still uses the serde route (a lead, 15). Since 2026-12-08 `restore.rs` uses the setter
  (restored states hash-identical to the serde route on 6 files); v1 keeps the serde route.
- **Hidden state still carries over, and the sticky-gate refresh is enough** (`set_car_state_full`: "Hidden wheel contacts and the sticky gate carry over"). Measured 2026-10-23 (RESULTS 'Fit leads'): a seeded state run for 24 ticks after three different previous trials matches the reference arena's own continuation bit for bit when `refresh_car_sticky_gate` follows the setter (driving, landing, a ball contact), and drifts by up to 0.05 UU and 0.8 UU/s without it. A one-car arena's `clone` costs 28 us, about 26 of its ticks.
- **Hidden state in other tools** (`set_car_state_full`: "Hidden wheel contacts and the sticky gate carry over"),
  as the downstream project found in the C++ bindings (its feedback item 12: a car restored into an arena another
  policy drove reproduced episodes up to 140 UU differently from a fresh arena). 0.3 adds
  `reset_car_transient_contacts` and `refresh_car_contacts` for that; replicar's own simulation keeps contact
  continuity and calls neither.
- **`flip_time` (0.2.12).** It now counts from the end of the flip's torque (0.65 s after the flip starts) and on the
  ground, and the pitch torque is locked whenever it is below 0.3 s (`PITCHLOCK_EXTRA_TIME`), whether or not the car
  has flipped (`update_air_torque`, `src/sim/car/base.rs` around line 512 at 0.3.2; before, `has_flipped` was
  required and `flip_time` stopped at the end of the flip). A state built with `flip_time` 0 (the default) is
  pitch-locked for 0.3 s: replicar's flip reset set it to 0, and the counter path set it to the time since the flip
  started. Both now follow the new meaning (`simulate/reports.rs`, `simulate/car.rs`); measured neutral on the
  evaluator. v1's air-model unit test, whose car started with `flip_time` 0, had failed since 0.2.12 unnoticed (CI
  does not run v1's tests). Whether the game locks the pitch after every flip reset this way is not established.
- **0.3.2 against 0.2.12** (RESULTS.md, "RocketSim 0.3.2"): every reproduction of this file, the evaluator and the
  truth comparisons are unchanged to the last digit; conversion about 4% slower.
- **`Arena::clone` (0.3.2):** still exact (four cars on random controls from a kickoff, 60 windows of 30 ticks: no
  bit differs between the original and its clone), and now about 36 us per clone (about 13 ticks of a four-car arena;
  1 ms at 0.2.9). The downstream project found the C++ bindings' `clone` drifting from the first tick once bodies
  collide (feedback item 16), and their `multi_step` leaking about 1.2 MB per destroyed arena (item 17); neither is
  the Rust port, and neither was checked here.

## 13. 0.3.3: `BoostPadState` gains a field and loses `Copy` (verified, 2026-10-27)

- **Symptom.** RocketSim 0.3.3 adds `touching_car_idxs: Vec<usize>` to `BoostPadState` (the cars inside a pad, in
  arrival order, which decide who picks it up next) and drops `Copy` from it (`src/sim/boost_pad/boost_pad_state.rs`;
  `Arena::set_boost_pad_state` replaces the pad's list with the state's). replicar built the state as
  `BoostPadState { cooldown }` and copied it out of `ArenaState::boost_pads`, so it no longer compiled (twelve sites:
  `crates/replicar/src/restore.rs`, `simulate/pads.rs`, the `identifiability` tool, v1 `src/conversion/mod.rs` and
  `src/restoration.rs`). The daily dependency check (`dependencies.yml`) failed on it, so the lock stayed at 0.3.2 and
  no wheels were rebuilt, and a fresh `cargo install` of a published replicar resolves 0.3.3 and fails to build. As in
  11, a patch release broke a downstream crate that accepts any compatible release.
- **Workaround.** A pad's cooldown is set by reading its state and writing it back with the new cooldown, which keeps
  the cars touching it (`set_cooldown` in `simulate/pads.rs`, v1 `set_pad_cooldown`); a restored `ArenaState` builds its
  pads with `..BoostPadState::default()` (no touching cars: a file does not store them, and the next tick rebuilds the
  list); the other copies are clones. The code builds against 0.3.2 and 0.3.3 (on 0.3.2 with clippy's `needless_update`
  and `clone_on_copy` warnings); the requirement is now 0.3.3. A `#[non_exhaustive]` marker with a constructor upstream
  would make such additions non-breaking.
- **The rest of 0.3.3** changes 1,373 lines of the simulation (Bullet's broadphase, collision dispatch, constraint
  solver, rigid body and vehicle; the arena, ball, car and boost pads). Measured against 0.3.2 on the same code (RESULTS.md, "Cars that
  show their controls ahead of their effect, and RocketSim 0.3.3"): the evaluator's pooled rows in the fourth digit
  and a few masked rows of 1v1 replays either way; flips, takeoffs and the true-input scores identical or the last
  digit; `rlbot_reconstruction`, the hit probe, the flip profile and the contact model identical; `rlbot_onestep` and
  `error_budget` the last digit; `diagnose_contacts` slightly better for long contacts (velocity error p90 of contacts
  lasting 12 ticks or more 110.0 -> 103.4 UU/s). No status of the entries above changes.

## 14. 0.3.4 and 0.3.5: they need glam 0.34.2 but require 0.34 (verified, 2026-11-01; still at 0.3.5)

- **Symptom.** RocketSim 0.3.4 calls `Mat3A::transpose_mul_vec3a`, which glam added in 0.34.2
  (`src/bullet/collision/dispatch/box_box_detector.rs:291`, `convex_concave_collision_alg.rs:53`,
  `internal_edge_utility.rs:295`), but its `Cargo.toml` requires `glam = "0.34"`. A lock that already holds glam 0.34.1
  (every replicar lock before 0.3.4) keeps it when only RocketSim is updated (`cargo update -p rocketsim`), and the
  build fails with error E0599 (no method named `transpose_mul_vec3a`). A fresh resolution picks the newest
  glam and builds. The daily dependency check, CI and the release builds failed this way until they ran
  `cargo update --recursive -p rocketsim -p boxcars` (`f99113f`); a downstream project with a lock hit it too
  (`cargo update -p glam` fixes it). Reproduce: on `993bece` (RocketSim 0.3.3, glam 0.34.1), `cargo update -p rocketsim`
  and `cargo build`.
- **Workaround.** replicar now requires `glam = "0.34.2"` (and `rocketsim = "0.3.4"`), so any lock that resolves
  replicar has a glam RocketSim 0.3.4 builds with. Upstream, `glam = "0.34.2"` in RocketSim's requirement would fix it.
- **The rest of 0.3.4** changes the collision and the constraint solver, the wheel ray's minimum hit distance, the
  dodge torque (rounded constants), the auto-flip test (`UP_DOT_THRESH` -0.966), the Plank and Psyclops steer curves,
  the small pad's trigger (`CYL_RAD_SMALL` 144 -> 176, or the hitbox overlapping a box of half-width 96; 160 and 208
  for big pads), the demolitions and bumps (a cone from the hitbox centre; a bump's cooldown no longer blocks a
  demolition; replicar runs with `DemoMode::Disabled`, so only bumps reach it), and the car cache (`world_wheels_prev`,
  read by the next tick's auto-roll and set by `refresh_car_sticky_gate` and `refresh_car_contacts`, `demo_tick`,
  `demoer_idx`; `set_car_state_full` copies them). Measured against 0.3.3 on the same code (RESULTS.md, "RocketSim
  0.3.4"): the evaluator's held-out one-step velocity p50 0.944 -> 0.930 / 0.917 -> 0.906 UU/s and position p99
  30.78 -> 30.59 / 30.96 -> 30.74 UU (train / validation), no pooled row worse; against the server truth of a LAN
  recording car rows within 0.02 UU 93.0 -> 93.2% (host) and 56.8 -> 57.3% (client); flips, takeoffs, true-input scores,
  `rlbot_reconstruction`, `rlbot_onestep`, `error_budget`, the hit probe, the flip profile and the contact model in
  the last digit; `diagnose_contacts` 943 -> 941 of 4,820 real touches missed (entry 3), velocity error p90 of contacts
  lasting 12 ticks or more 103.4 -> 102.5 UU/s, 9-11 ticks 544.3 -> 567.2 (the value at 0.3.2); conversion about 6% slower. No status of the
  entries above changes.
- **Re-check at 0.3.5 (2026-11-03).** 0.3.5 still calls `transpose_mul_vec3a` and requires `glam = "0.34"`, so the
  workaround stays. It matches the game's rotations and sphere raycasts (`sim/ue3.rs`, used by the ball hit's forward
  direction), skips contacts beyond the processing threshold, fixes the GJK penetration witnesses and normals and the
  box-triangle SAT penetration axis, and moves the bump, demolition, auto-flip and contact code into modules. Measured
  against 0.3.4 on the same code (RESULTS.md, "RocketSim 0.3.5"): the evaluator's pooled rows equal to the printed
  precision but the last digit of velocity p90; against the server truth host identical, client velocity p90
  43.1 -> 43.0 UU/s; every reproduction (`rlbot_reconstruction`, `rlbot_onestep`, `error_budget`, the hit probe, the
  contact model, `diagnose_contacts` with 941 touches missed) in the last digit, the flip profile identical. No status
  of the entries above changes.
- **Re-check at 0.4.0 (2026-12-04).** 0.4.0 still calls `transpose_mul_vec3a` and requires `glam = "0.34"`, so the
  workaround stays.

## 15. 0.4: renamed state seed, private body fields, and a jump that resets on the ground (verified, 2026-12-04)

- **API.** `Arena::set_car_state_full` is now `seed_car_state` (the same write; `set_car_state(index, core)` is
  deprecated for `place_car`), and `CarBodyConfig`'s fields are private behind getters (`hitbox_size()`,
  `hitbox_pos_offset()`) with builders and `CarBodyConfig::custom`. replicar and v1 no longer built (49 errors); the
  port is the two renames (`9f56475`). This was a major release, so the daily check opened an issue (#13) instead of
  failing. The `native-math` and `box-triangle-gjk` features are gone: engine-style scalar math and GJK/EPA contacts
  are unconditional, and the default SAT contact path no longer exists. The default `rlbot` feature adds an observation
  adapter with no dependencies.
- **Jump flag.** A jump now resets on the ground once the minimum jump time plus a pad has passed and the car is not
  jumping (as in RocketSim's C++ `Car::_UpdateJump`); at 0.3.7 `has_jumped` stayed set until the car left the ground.
  Where a jump press leaves the wheels touching for a few ticks, 0.4.0 clears the flag and the car then leaves the
  ground unjumped. Against the server's flag in LAN game 1 the host conversion agrees more often (98.12 -> 98.24% of
  car rows) and the client's less (97.27 -> 97.18%; rows in the server's Jumping state without the flag 509 -> 703):
  the client's inferred presses are less exact, and the reset now exposes it (RESULTS.md, "RocketSim 0.3.6, 0.3.7 and
  0.4.0"). With the server's own states and true inputs (2026-12-08, gyre item 42; RESULTS.md, "The gyre feedback"):
  0.4.1's rule is the closer one, so the reset is the game's.
- **Measured against 0.3.7** on the same code: `rlbot_onestep` with the true inputs much better in rotation and angular
  velocity (12 ticks ahead, next-packet inputs: rotation p90 2.48 -> 1.10 deg, angular velocity p90 0.70 -> 0.27
  rad/s; the jump window 4.37 -> 1.62 deg), position and velocity unchanged; against the server truth host car rows
  within 0.02 UU 93.2 -> 93.4%; the evaluator's pooled rows in the third or fourth digit; the contact model slightly
  better, `diagnose_contacts` (941 touches missed), the hit probe and `error_budget` in the last digit, the flip
  profile identical; conversion 3-7% slower. 0.3.6 and 0.3.7, adopted by the daily check, had moved results in the
  fourth digit. No status of entries 1-14 changes.

## 16. 0.4.1: replay-order contacts, boost pads at the game's positions, and the ball's activation (verified, 2026-12-08)

- **What changed.** 30 commits, an additive API (`restore_*` helpers for replaying recorded pair, body and update
  order; `BroadphaseBounds`). Contacts: pair and manifold order, plane and mesh contact points, edge and ceiling
  normals, car prediction and wheel speed. Boost pads: a due pad is awarded before the car update, the pickup step
  counts toward the cooldown, and the four diagonal small pads move from |y| = 2300 to 2302 (RocketSim's own replay
  notes: the game's pads are at 2302; RLBot's field info has 2300). The ball's `activation_state` and
  `deactivation_time` were already in 0.4.0's `BallState`; state setters keep them, so a sleeping ball written with a
  velocity stays asleep until `BallState::wake` (replicar's ball updates did not wake it: a replicar fix, gyre's item
  38a; fixed 2026-12-08, `7ae8c5f`: an update follows the replay's sleeping flag, and the one 0.4.1 regression,
  `001a64b5`'s masked ball, is gone).
- **Measured against 0.4.0** on the same code (RESULTS.md, "RocketSim 0.4.1"): replay results neutral (94% of the
  evaluator's per-replay p90 rows identical, pooled rows in the last digit); against the LAN server truth host car rows
  exact 93.4 -> 93.5%, client 57.2 -> 57.9%, host boost error p99 1.72 -> 1.28 (game 1); `rlbot_onestep`, the contact
  model, the hit probe and the flip profile unchanged, `diagnose_contacts` sim-hit velocity error p90 373.7 -> 378.1
  UU/s; conversion 7-15% slower. No status of entries 1-15 changes.

## 17. Dropshot: a car on the floor rests 0.65 UU lower than in the game (suspected, 2026-12-09)

- **Measured.** On dropshot's arena a car at rest on the floor is at z = 19.14-19.16 in the replays and settles to
  18.5 in RocketSim 0.4.1 within about 8 ticks of each update, so every update restarts the drift. The on-ground car
  z error (simulated minus replay, 156k updates of 20 train replays) has median -0.46 UU (p10 -0.57, p90 0.00); in
  hoops, snow day and heatseeker it is 0.002. It is why dropshot's 1-step car position p50 is 0.41 UU (soccar 0.03).
- **Reproduction.** `replays/modes/dropshot/train/3v3/009f641c...`, car 0, frames 124-135
  (`replicar convert --with resimulation,network,diagnostics`).
- **Source.** `src/sim/consts.rs:103-120` (`get_aabb`: dropshot's floor at z = 1.5) and `src/sim/arena/base.rs:558-565`
  (the floor plane at `aabb.min.z`) and `:609-617` (the tiles shifted down by their margin). The car's rest height
  above a floor is about 17 (18.5 here); the game's 19.15 suggests a floor at about 2.15.
- **Workaround.** None yet. **Status:** suspected (the cause is inferred from the rest heights, not from the game's
  arena geometry).

## 18. Dropshot: the tiles have no thickness (suspected, 2026-12-09)

- **Measured.** A ball sliding below the floor in a broken tile's hole runs under the neighbouring tiles in RocketSim,
  while the game's ball bounces off their sides: `replays/modes/dropshot/train/` `0eca9d8d`, frames 7840-7848, ball at
  about 3100 UU/s at z = -95, the game's slows to 1870 UU/s; 180 UU position and 4330 UU/s velocity error. Below z = 0
  (0.27% of dropshot ball updates) 19% of 1-step errors exceed 5 UU.
- **Source.** `src/sim/dropshot_tiles/mod.rs:28-48`: each tile is a convex hull of 6 coplanar points at z = 0.
- **Workaround.** None. **Status:** suspected.

## 19. Dropshot: the ball's charge rises later than the game's (suspected, 2026-12-09)

- **Measured.** The replay's `Ball_Breakout_TA:DamageIndex` is RocketSim's `charge_level` minus 1. At 3489 first
  reports of a new index (20 train replays), RocketSim's own charge had the same level in 67%; it was at 1 where the game
  was at 2 in 668, and at 2 where the game was at 3 in 319, almost never above. The simulated hits are inferred, so
  part may be ours; the systematic undershoot points at the thresholds.
- **Source.** `src/sim/ball/base.rs:395-414` with `consts::dropshot::MIN_CHARGE_HIT_SPEED` (500),
  `MIN_ABSORBED_FORCE_FOR_CHARGE` (2500) and `MIN_ABSORBED_FORCE_FOR_SUPERCHARGE` (11000).
- **Workaround.** The replay's index sets `charge_level` (2026-12-09). **Status:** suspected.

## 20. Snow day: the puck rides about 1.4 UU high on the floor (suspected, 2026-12-09)

- **Measured.** A puck moving on the floor without contact (|vz| < 5 UU/s, z < 75) has a 1-step z error (simulated
  minus replay) of +1.38 UU at p50 (p10 0.33, p90 1.80; 98% positive; hoops' ball 0.0, 32% positive). A puck at rest in
  RocketSim is at z = 33.4 against `PUCK_HEIGHT` / 2 = 31.25; the game's lowest moving pucks are at 31.05-31.38.
  Windows: `replays/modes/snowday/train/` `0ee7c17d` frames 6120-6128, `00524974` frames 2705-2714.
- **Source.** `src/sim/ball/base.rs:62-80` (the puck hull and its margin) and `:253, 461-464`
  (`PUCK_GROUND_STICK_FORCE`); not narrowed down.
- **Effect on a 1v1 (2026-12-09).** Every floor sample carries the 1.4 UU, so a match where the puck lies on the floor
  longer has a larger median: a private 1v1 (`85ec42bf`, 37% of puck samples below z = 75) has a 1-step puck p50 of
  0.47 UU, 3v3 replays (10-26%) 0.01. The replay sends no mutator that would change the puck (RESULTS 'Game modes').
- **Workaround.** None. **Status:** suspected.
