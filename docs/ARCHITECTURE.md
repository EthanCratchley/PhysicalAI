# Architecture

How the pieces fit. Six source files, one scene, one log folder.

## Files

```
pick_scene.xml   the world: SO-101 arm, block (4x4x6cm), bin, overhead camera
config.py        every tunable number; code reads it, you edit it
ik.py            inverse kinematics: solve / site_frame
checks.py        judgment calls: pre_check, success_check, pose_collides
reach.py         derives the reach numbers in config.py from the robot model
pick_place.py    everything else: Sim wrapper, strategy, episode loop, main
tests/           pure-function tests + kinematic regression tests
logs/            one JSON per run: every try of every episode + config snapshot
docs/            this folder
```

Dependency direction is one-way: `pick_place → checks → ik → config`. Nothing
imports upward, and only `pick_place.py` touches the live simulation. `reach.py`
is an offline tool on top of `pick_place`; nothing imports it but its tests.

## One run

```
main()
  parse args (seed, attempts, --feasible, --replay...)
  for each episode:
    episode(sim, rng)        one block, start to finish
  write logs/run_<stamp>.json
```

## One episode (the core loop, in pick_place.episode)

```mermaid
flowchart TD
    spawn["spawn block in a weighted band<br>+ roll fault injections"] --> perceive
    perceive["perceive<br>look at the block: sim truth, possibly corrupted by faults"] --> plan["plan_pick<br>work out joint angles (IK) for every waypoint of the pick"]
    plan --> pre{"pre_check"}
    pre -- pass --> pick["PICK<br>hover, descend, close, lift, carry, drop"]
    pick --> inbin{"block in bin?"}
    inbin -- yes --> cls["classify"]
    inbin -- "no, but the block moved" --> budget
    inbin -- "no, block untouched (futile)" --> cls
    pre -- fail --> touch{"plan_touch finds a<br>touch pose?"}
    touch -- none --> dec["DECLINE — untouchable"] --> cls
    touch -- found --> nudge["NUDGE<br>drag toward the comfortable workspace"]
    nudge -- made progress --> budget{"tries left?<br>productive nudges refund, ceiling 8"}
    nudge -- stalled --> cls
    budget -- yes --> perceive
    budget -- no --> cls
    cls --> out["picked / recovered / missed / gave_up / declined"]
```

Two self-honesty rules guard the loop: a failed **pick** earns a retry only if
it moved the block (`pick_is_futile`), and a second **nudge** must be earned by
the first one shrinking the gap (`earned_budget` / `nudge_gap`).

The sections below zoom into each box of that loop.
(Perceive gets its own diagram once the sim camera replaces ground truth —
today it's one line of arithmetic; see "Perception and faults".)

## Zoom: planning a pick (pick_place.plan_pick)

Planning is four IK solves before the arm ever moves:

```mermaid
flowchart TD
    in["inputs: where the robot thinks the block is,<br>and which way the jaws should face (across its narrow side)"]
    in --> gr["run IK for the grasp<br>the point between the jaws goes to the block,<br>gripper pointing down, jaws square to the block"]
    gr --> hv["run IK for the hover spot (right above the grasp),<br>seeded from the grasp answer — a nearby<br>answer is the best starting guess"]
    hv --> cd["run IK for the carry height and the drop over the bin<br>gripper allowed to tilt — it can't point<br>straight down that high up"]
    cd --> pc["pre_check judges the grasp + hover answers<br>its verdict travels with the waypoints"]
```

**Two aiming points.** Picks aim the *grasp center*, midway between the
asymmetric jaws (`grasp_center=True`). Nudges aim the `gripperframe` site
itself, because closed jaws push with the tip, not with the gap. The offset
between them lives in the gripper's own frame (`ik.tool_point`), so it turns
with the gripper.

**Still assumes vertical grasps.** Yaw is measured about the vertical axis, so
tilted grasps (e.g. for tall objects) would need a different definition.

## Zoom: one IK solve (ik.solve)

Two layers in one picture. The box in the middle is the engine — one complete
descent (`_solve_once`), the inner loop. Everything outside it is the outer
layer (`solve`), whose only job is choosing starting points (seeds) and
re-running the engine when a descent gets stuck:

```mermaid
flowchart TD
    seed["choose a seed — the starting joint angles<br>first time: the given pose (e.g. the hover answer)<br>on a restart: a random pose, which can<br>escape a local minimum (dead end)"]
    seed --> fk
    subgraph descent ["one full descent — _solve_once, up to IK_MAX_ITERS laps"]
        fk["forward kinematics: compute where the gripper<br>ends up for the current joint angles"]
        fk --> err["measure the error (the miss)<br>how far from the target, and how far from<br>pointing straight down (when that's required)"]
        err --> tol{"error smaller than<br>IK_POS_TOL?"}
        tol -- no --> jac["work out how each joint's motion<br>moves the gripper (the jacobian)"]
        jac --> step["damped least-squares step: small joint changes<br>that shrink the error (damping keeps the<br>step from blowing up near singularities)"]
        step --> apply["move the joints that much,<br>staying inside their limits"] --> fk
    end
    tol -- "yes — acceptable; keep refining" --> gain{"still improving, and error<br>above IK_POLISH_STOP?"}
    gain -- yes --> jac
    gain -- no --> done["converged<br>return the best joint angles found"]
    tol -. "ran out of iterations:<br>this descent is stuck" .-> fail["descent failed"]
    fail -- "restarts left (≤ IK_RESTARTS)" --> seed
    fail -- "out of restarts" --> best["return the best attempt anyway, converged = false<br>plan_touch uses these near-misses"]
```

Note what carries between laps: only the joint angles, getting progressively
better. Forward kinematics is not an output — it's the measuring instrument,
recomputed fresh every lap ("where *would* the gripper be with my current
angles?"), because you can't know how far off you are without computing where
you are.

## Zoom: the pre-check gauntlet (checks.pre_check)

Four conditions, cheapest first; the first failure is the decline reason
logged for the episode:

```mermaid
flowchart TD
    r{"is the block inside the reach annulus<br>(the ring between REACH_MIN and REACH_MAX)?"}
    r -- no --> d1["decline: out of reach"]
    r -- yes --> ikq{"did IK converge for both<br>the grasp and the hover pose?"}
    ikq -- no --> d2["decline: no IK solution"]
    ikq -- yes --> col{"would the arm hit itself<br>in either pose? (pose_collides)"}
    col -- yes --> d3["decline: self-collision"]
    col -- no --> lim{"does every joint have breathing room<br>(JOINT_LIMIT_MARGIN) before its hard stop?"}
    lim -- no --> d4["decline: joint limit"]
    lim -- yes --> go["attempt the pick"]
```

`pose_collides` answers one question IK cannot: a converged solution can
still thread the gripper through the robot's own body. It poses the arm on a
scratch copy of the world, parks the block far away, and reports any contact
that isn't the floor.

## Zoom: executing a pick (the motion itself)

```
open jaws
rise to CARRY_Z      travel high — low arcs were clipping blocks en route
over the target      still high
HOVER_Z              directly above the grasp point
descend to grasp     vertical, so the approach can't plow the block
close jaws
lift to HOVER_Z      straight up before leaving
carry to the bin     high again
DROP_Z, open jaws
settle, HOME
```

Every leg is joint-space interpolation, so the Cartesian path between
waypoints is nobody's choice — the travel-high pattern exists to keep those
unplanned arcs away from the block (failure-mode class 3).

## Zoom: a nudge (plan_touch + the drag)

Finding a touch pose — a ladder of heights, lowest first because low contact
pushes rather than topples:

```mermaid
flowchart TD
    z["pick the next height to try<br>(NUDGE_TOUCH_HEIGHTS: 2, 3, 4, 5 cm — lowest first,<br>low contact pushes instead of toppling)"]
    z --> s["best-effort IK to the block at that height<br>gripper may tilt, and a near-miss is fine"]
    s --> ok{"got within 4 cm (TOUCH_TOL),<br>without the arm hitting itself?"}
    ok -- yes --> t["touch here"]
    ok -- "no, heights left" --> z
    ok -- "no, every height failed" --> dec["genuinely untouchable → DECLINE"]
```

The drag target (`nudge_target`): aim the block at the middle radius of
`COMFORT_R` along its own bearing, angle clamped to `COMFORT_ANGLE`, moving at most
`NUDGE_DRAG_MAX` per nudge. Then the motion:

```
close jaws → rise high (CARRY_Z) → above the block (HOVER_Z) →
down to the touch height → drag to the target → lift → HOME
```

Approach from above and lift before leaving — both exist because the
straight-line versions moved the block by accident.

## Zoom: scoring an episode (pick_place.classify)

```mermaid
flowchart TD
    bin{"block in the bin?"}
    bin -- yes --> n{"any nudges on the way?"}
    n -- no --> p["picked — success"]
    n -- yes --> rec["recovered — success"]
    bin -- no --> act{"what was attempted?"}
    act -- a pick --> m["missed — failure"]
    act -- only nudges --> g["gave_up — failure"]
    act -- nothing --> d["declined — success<br>trusted, not verified; the spawn band is the audit trail"]
```

## Perception and faults

The robot never reads the block's position directly during planning — it reads
`perceive(truth, injections)`. With no faults drawn, that's exact ground truth;
with faults, it's deliberately corrupted (stale-camera bias, per-reading noise).
Physics-side faults (block teleport, low friction) change the world instead.
This is the seam where the sim camera will plug in later: replace ground truth
with a pose estimate, keep everything downstream unchanged.

## Determinism

One seed reproduces a whole run: the main RNG drives spawns, and each episode
gets a child RNG for its internal draws — so `--replay` can skip episodes at
fixed cost and land replayed ones to the millimeter.

## Testing strategy

Pure logic (sampling, classification, gap math, budgets) is unit-tested in
`tests/`. Sim behavior is verified two other ways: throwaway probes that measure
one thing (per-phase block motion, jaw depth, workspace sweeps), and seeded
benchmark runs before/after every change.
