# underwater_sim

Tilt-rotor AUV in a swimming pool in Gazebo Harmonic. Four propellers in a
quadcopter layout, each on a nacelle that tilts, so the same four thrusters
handle going up, going forward and turning. It flies a continuous waypoint
mission: reach a goal, hold station, then a new goal appears somewhere else in
the pool at a different depth and it sets off again.

ROS 2 Jazzy, gz-sim 8 (Harmonic), ament_cmake.

## Build and run

```bash
cd ~/Desktop/ROS_Sub
colcon build
source install/setup.bash

# terminal 1: Gazebo with the pool, plus the ros_gz bridge
ros2 launch underwater_sim underwater_sim.launch.py

# terminal 2: the mission
ros2 run underwater_sim mission_control.py
```

Both run at the same time, in two terminals, and each needs its own
`source install/setup.bash`. The mission runs until you Ctrl-C it.

The GUI camera chases the vehicle from 1.5 m behind and 0.6 m above, in the
vehicle's own frame, like the chase view in a racing game.

Two parts to that, and both are needed. The world file sets `<follow_target>`,
`<follow_offset>` and `<follow_pgain>` on the `CameraTracking` plugin, but that
only primes it: the camera stays put. `mission_control.py` then calls the
`/gui/follow` service once, when odometry starts flowing, and that is what
actually engages the chase. Change the viewpoint with
`-p camera_follow_offset:="[-1.5, 0.0, 1.5]"`, or turn it off entirely with
`-p camera_follow:=false` for a fixed camera.

Headless:

```bash
ros2 launch underwater_sim underwater_sim.launch.py gz_args:="-s -r -v 3"
```

## The vehicle

Box hull 0.6 x 0.4 x 0.3 m, 72 kg, neutrally buoyant in 1000 kg/m3 water.
Four ducted thrusters at (+-0.34, +-0.31), each on a nacelle that rotates
about the body Y axis. Nacelle angle `beta` is measured from straight up, so the thrust
direction in the body frame is `(sin beta, 0, cos beta)`:

| beta | thrust points | gives you |
| --- | --- | --- |
| 0 | straight up | heave |
| +90 deg | forward | surge |
| -90 deg | backward | reverse |

That single mechanism covers every motion:

| To do this | The nacelles do this |
| --- | --- |
| Hover | nothing, buoyancy holds depth for free |
| Go up / down | all four vertical, positive / negative thrust |
| Go forward | all four tilt to 90 degrees |
| Turn | one side aims forward, the other aims back |
| Climb while cruising | all four to an intermediate angle, e.g. 63 degrees |
| Pitch / roll | nacelles stay vertical, thrust differs front/rear or left/right |

### Nacelle layout

Each nacelle carries a short motor pod and a red three-bladed propeller
inside a black Kort-style duct: 162 mm long, tapered from 224 mm diameter at
the intake down to 176 mm at the outlet, built from 16 pitched panels. The
propeller sits in the wider forward section with about 7 mm of tip clearance.

The blades are red rather than white for a reason worth remembering: they have
to read against two opposite backgrounds at the same time, the black duct
immediately around them and the near-white pool walls behind. White worked
against the duct and disappeared into the walls, which are 0.95 0.97 0.99
against blades that were 1.0 1.0 1.0. A saturated mid-tone reads against both.

Two details there are structural rather than cosmetic, and both exist to stop
the rotating nacelle colliding with its own mounting:

**The propeller and duct sit 0.06 m forward of the pivot, not on it.** Anything
lying exactly on the tilt axis is never swept by the rotation, so a mounting
yoke is safe there. But a duct centred on the pivot sweeps a disc that the yoke
passes straight through. Offsetting the whole rotating assembly forward gives
the swept volume an inner clearance radius, and the yoke lives inside it.
Thrust is still applied at the pivot exactly, not approximately, because moving
a force along its own line of action does not change its moment.

**The booms are L-shaped.** The arm runs straight out along X at |y| = 0.10,
then a yoke runs outboard along Y, coaxial with the tilt axis. The original
boom ran diagonally into the pivot with a 0.13 m motor hanging 0.08 m behind
it, so tilting the nacelle forward drove the motor straight through the arm.

**Nacelles sit at |y| = 0.31, not 0.24.** At 0.24 the duct's inner edge cut
into the hull corner: the duct spans x from 0.237 to 0.443, which overlaps the
hull's x range, and at those x values its inner edge fell inside the hull's
0.20 m half-width. Moving outboard puts the inner edge at 0.215 m, clear by
15 mm. `THRUSTERS` in `tilt_allocator.py` was moved to match, which it must be,
or the model and the allocation maths describe different vehicles.

A short propeller wash streams out the back of each duct, as a decorative
particle emitter on the nacelle so it swings round with the tilt. Deliberately
sparse, a rate of 7 with a 0.35 s lifetime, so it reads as a few bubbles rather
than a smoke trail. Set `<emitting>` to false in the model to switch it off.

### Hull shape and livery

Streamlined body: a capsule pressure hull with a wider ellipsoid mid fairing
where the booms leave the body, amber nose and tail caps, dark
glass sensor dome, swept dorsal fin with an amber tip, and a ventral strake.
Real deep-water craft go dark with one high-contrast band, and it reads far
better than a single bright body.

**The shape is visual only, and that is deliberate.** The collision stays a
0.6 x 0.4 x 0.3 box because its volume is exactly 0.072 m3, which is the 72 kg
of displaced water that makes the vehicle neutrally buoyant. Restyle the
collision and you change the buoyancy, and with it the entire depth behaviour.
So the body is shaped freely but kept inside that envelope: the capsule is
0.60 x 0.26 x 0.26, the fairing 0.52 x 0.40 x 0.18, and only the amber belt
sits a few millimetres proud.

The first version was orange and looked white on screen. The paint was never
the problem: scene `<ambient>` was 0.55 0.68 0.74, a strong pale wash that
flattens every material towards white no matter what its diffuse colour says.
It is now 0.38 0.47 0.53, which lets colour and shading show. If the pool ever
looks too flat again, that is the first number to check, not the materials.

All of this costs size, and that is not free:

| | original | now |
| --- | --- | --- |
| Lateral extent | 0.331 m | 0.413 m |
| Extent at 90 degrees tilt | 0.474 m | 0.622 m |
| Yaw and roll moment arm | 0.24 m | 0.31 m |

The vehicle is 8 cm wider each side, which is why the obstacle standoff had to
be revisited: it now runs at `obstacle_influence_radius_m` 3.1 and passes about
0.95 m from the pillar surface, against a 0.413 m half-width. The wider moment
arm is a free gain: available yaw torque rises from 24 to 32 Nm, and since the
demand is capped at 8 Nm it just saturates less.

Five of six degrees of freedom are controllable: surge, heave, roll, pitch,
yaw. **Sway is not**, because every thrust vector stays in the body XZ plane.
The vehicle turns towards where it wants to go rather than strafing, which is
the same trade a torpedo AUV or an aircraft makes.

Print the geometry and see the nacelle angles for any manoeuvre:

```bash
python3 src/underwater_sim/scripts/tilt_allocator.py
```

### Self-righting

The centre of mass sits 2 cm below the centre of buoyancy. Tip the vehicle and
weight and buoyancy form a restoring couple of `m*g*h` = 72 * 9.8 * 0.02, about
14 Nm per radian, so it rights itself.

This is not cosmetic. With CoM and CoB at the same point, as in the earlier
planar vehicle, there is no righting moment at all: hydrodynamic drag damps a
disturbance but nothing returns the vehicle to level, so any attitude it is
knocked into is one it simply keeps.

## Allocation

Nacelle `i` produces `T_i * (sin beta_i, 0, cos beta_i)`, which is nonlinear in
`(T_i, beta_i)` and cannot be inverted directly. `tilt_allocator.py` uses the
standard extended-thrust formulation: solve for the Cartesian components

```
ux_i = T_i * sin beta_i        uz_i = T_i * cos beta_i
```

which is linear, then recover `T_i = hypot(ux_i, uz_i)` and
`beta_i = atan2(ux_i, uz_i)`. Eight unknowns for five equations, so the
pseudo-inverse takes the minimum-norm, and therefore minimum-power, solution.

**The trap in that last step**, and the bug that cost the most time here: a
nacelle can make the same force several ways, and which one you hand the servo
matters enormously.

`atan2` returns an angle in (-pi, pi], but `beta +- 2pi` points the same way,
and `(beta -+ pi, -T)` with the propeller running backwards gives the identical
force. Three separate things go wrong if you are careless:

- **Chattering.** Cruise sits at exactly `beta = pi/2`. With a switch-over
  threshold anywhere near 90 degrees, the smallest depth correction tips the
  demand across it, the nacelle flips 180 degrees, flips back next tick, and the
  vehicle sits buzzing and going nowhere.
- **Propellers stuck in reverse.** For pure forward thrust the two options
  `(+pi/2, +T)` and `(-pi/2, -T)` are exactly equal, so the winner comes down to
  the sign of a `uz` that should be zero but is really +-1e-17 of rounding.
  Different nacelles round differently, so one side of the vehicle ends up
  mounted backwards running its propeller in reverse. The thrust is still
  correct, which is why it keeps flying straight, but it looks broken. Worse, it
  is self-sustaining: unwinding costs a 180 degree slew, so once a nacelle
  commits to the reversed branch it stays there.
- **Snapping while descending.** The `atan2` branch cut at +-pi is thrust
  pointing straight down, which is an ordinary thing to want, so a naive
  implementation whips the nacelle through 360 degrees every time the vehicle
  crosses it.

The fix is two rules, in `_pick_pose`. Give the nacelles travel well past
90 degrees (+-4.0 rad here) and always prefer forward thrust, falling back to
reversing a propeller only when the nacelle physically cannot reach the angle
it wants. Then unwrap against the previous angle, picking the `2pi` multiple
nearest to where the nacelle already is, so motion stays continuous across the
branch cut. Verified in flight: zero reversed propellers in 32 samples across a
full mission.

## The mission

`mission_control.py` runs a 3D potential field: attraction to the goal,
repulsion from the pillar, and a soft push away from the pool floor, surface
and walls. The net force is rotated into the body frame and split into surge
and heave, the nose is steered along the horizontal part, and roll and pitch
are held level.

The first waypoint is always (10, 0, -3), the straight-line-through-the-pillar
run, so the avoidance behaviour is the first thing you see. After that they are
random: inside the pool, clear of the pillar, at least 5 m away and at least
0.8 m different in depth, so every leg is a real trip with a real depth change.
On arrival it station-keeps for `hold_time_s`, then picks the next one and
drags the green marker to it.

Key parameters:

```bash
ros2 run underwater_sim mission_control.py --ros-args \
  -p hold_time_s:=8.0 -p max_surge_force_n:=25.0 -p random_seed:=7
```

| Parameter | Default | Meaning |
| --- | --- | --- |
| `hold_time_s` | 5.0 | Station-keeping time at each waypoint |
| `goal_tolerance_m` | 0.45 | Arrival radius |
| `leg_timeout_s` | 90.0 | Give up on an unreachable waypoint and move on |
| `settle_speed_mps` | 0.25 | Must also be this slow to count as arrived |
| `random_seed` | 0 | Same seed gives the same waypoint sequence |
| `k_attractive` / `k_attractive_z` | 8.0 / 16.0 | Goal pull, horizontal and vertical |
| `k_repulsive` | 200.0 | Obstacle push, peak force in N |
| `k_vortex` | 0.45 | Tangential term, see below |
| `k_damping` | 12.0 | Velocity braking |
| `k_wall` / `wall_margin_m` | 45.0 / 1.0 | Pool boundary push and its reach |
| `obstacle_influence_radius_m` | 3.1 | Where obstacle repulsion starts |
| `obstacle_floor` | 0.2 | Repulsion left over when an obstacle is not in the way |
| `max_repulsive_force_n` | 45.0 | Hard cap on obstacle push. The single most important number here |
| `robot_radius_m` | 1.00 | Hull and props reach 0.51 m, rest is margin |
| `max_surge_force_n` | 35.0 | Cap on forward force |
| `max_heave_force_n` | 40.0 | Cap on vertical force |
| `max_yaw_torque_nm` | 8.0 | Cap on turning torque |
| `max_rp_torque_nm` | 10.0 | Cap on roll and pitch torque |
| `kp_yaw` / `kd_yaw` | 8.0 / 6.0 | Heading PD |
| `heading_hold_radius_m` | 0.25 | Stop re-aiming the nose inside this radius |
| `max_avoid_turn_deg` | 55.0 | Hard cap on how far avoidance may swing the nose off the goal bearing |
| `max_yaw_rate_demand` | 1.5 | Cap on how fast the heading demand may move, rad/s |
| `approach_taper_m` | 1.5 | Thrust caps taper to 40 percent over this distance |
| `reverse_radius_m` | 4.0 | Inside this, the vehicle may travel tail-first |
| `terminal_damping` | 0.5 | Extra velocity braking, ramped in over the last 2 m |
| `kp_rp` / `kd_rp` | 14.0 / 9.0 | Attitude PD, on top of the passive righting |

### Two additions beyond a textbook potential field

Set either gain to 0 to switch it off.

**`k_vortex`.** Start, pillar and first goal are exactly collinear, the worst
case for a potential field: repulsion is exactly antiparallel to attraction and
the vehicle parks head-on. A component perpendicular to the repulsion sweeps it
round one side. The sign has to push it further onto whichever side it is
already on, so the centreline is a repeller. Getting that backwards makes the
centreline an attractor and reproduces the stall.

**`k_damping`.** A potential field is a force field with no notion of speed, so
the vehicle carries momentum into obstacles and past the goal. Damping
proportional to body velocity brakes it.

### Not flinching at the pillar

The obstacle field started life as textbook FIRAS, `k*(1/d - 1/rho0)/d^2`. That
is the standard form and it is a bad one to fly, because it is unbounded and
brutally stiff. With the numbers here it went:

```
clearance 2.00 m ->        0.6 N
clearance 1.00 m ->       10.3 N
clearance 0.50 m ->      105.1 N
clearance 0.10 m ->    15428.6 N
```

against an attractive force capped at 40 N. The vehicle felt essentially
nothing until it was half a metre off, then hit a wall of force and threw
itself sideways. It read as panic, and it was: the field gave it no warning and
then shouted.

It is now a bounded quadratic ramp, `k * ((rho0 - d)/rho0)^2`, which reaches a
similar peak but arrives there smoothly:

```
clearance 2.00 m ->        9.8 N
clearance 1.00 m ->       49.6 N
clearance 0.50 m ->       81.0 N
clearance 0.10 m ->      111.6 N
```

Repulsion now overtakes attraction at about 1.2 m of clearance instead of
0.7 m, so the vehicle leans away early and rounds the pillar instead of
flinching off it. Closest approach went from 0.36 m to 0.60 m, and peak yaw
rate during the pass dropped to 1.0 rad/s. `k_vortex` is the knob for how
wide the arc is: lower makes it tighter, but too low and the head-on stall
that the tangential term exists to break comes back.

### How far it turns to avoid

Left to the force balance alone, the avoidance angle is whatever three numbers
that were never chosen with it in mind happen to produce:

```
heading = atan2(k_vortex * repulsion, attraction - repulsion)
        = atan2(0.45 * 45, 35 - 45) = 116 degrees
```

Past a right angle, and it looks like the vehicle hurling itself sideways.
Worse, it is a fixed ceiling: once repulsion saturates the geometry stops
changing, so the demand freezes at that angle however close the pillar gets.

`max_avoid_turn_deg` clamps the demand directly against the bearing to the
goal, which is far more honest than reverse-engineering an angle out of force
gains. At 70 degrees, measured on the head-on leg:

```
                     commanded  achieved   clearance   detour
116 deg (uncapped)       116      ~120       1.23 m    3.47 m
 70 deg clamp             70        77       0.94 m    3.25 m
 55 deg clamp             55        ~60      0.94 m    3.25 m
 55 deg, influence 3.1                       0.70 m    2.90 m   <- default
 55 deg, influence 2.8                       0.52 m    2.61 m   too close
```

Note the clamp alone barely moved the clearance from 70 to 55 degrees: it only
binds at the peak of the manoeuvre, and the force geometry still pushes the
vehicle out. What actually sets how close it passes is
`obstacle_influence_radius_m`, which decides when it starts reacting at all.
2.8 leaves only 9 cm between the hull and the pillar, so 3.1 is the floor worth
using.

The achieved angle overshoots the command by about 7 degrees because the hull
has yaw inertia and the demand rate-limits at 1.5 rad/s. If you want 70 degrees
*achieved*, clamp at about 63.

Clearance drops from 1.23 m to 0.94 m, which is the real cost: less turn means
passing closer. Still comfortable against a 0.43 m hull half-width, and the
detour got tighter too, 3.47 m down to 3.25 m. Raising
`obstacle_influence_radius_m` buys the clearance back if you want it: 4.2 gives
1.38 m, 5.0 gives 1.95 m.

### Why it went berserk near the pillar

The vehicle thrashed whenever it passed close to the pillar. Measured against
the same pass with the cap removed:

```
uncapped   mean yaw rate through the pass 1.93 rad/s, peak roll 0.37, leg 27.4 s
capped     mean yaw rate through the pass 0.39 rad/s, peak roll 0.33, leg 20.0 s
```

Five times the yaw activity, and slower, because it was fighting itself.

The cause is a mismatch nobody notices until they look. The repulsion peaked at
191 N. The vehicle can produce 40 N. So inside about a metre the field demanded
a force nearly five times what the thrusters could make, pointing in a direction
that swings quickly because the geometry changes fast at short range. The
controller saturated and chased a target it could never reach.

Worse, the vehicle's closest approach was 1.08 m from the pillar centre while
the safety margin was 1.20 m, so it spent the whole pass *inside* the margin,
where the clearance term clamps and the force sits pinned at maximum.

`max_repulsive_force_n` caps the push near the vehicle's own authority. The
field goes flat close in rather than rising into a wall, so there is one firm
steady shove instead of a saturating spike.

Two things worth knowing:

**`robot_radius_m` barely matters once the cap binds.** Sweeping it 0.70, 0.95,
1.20 moved the closest approach only 1.04 to 1.15 m and left the dynamics
identical. The standoff is set by momentum, not by the margin.

**One fix made it worse and was reverted.** Allowing tail-first travel near
obstacles, as it already does near the goal, looked obviously right: the net
force points away from the pillar, so backing off should beat turning round.
In practice the forward/reverse decision flips repeatedly while rounding the
obstacle, and every flip jumps the heading demand 180 degrees. Nacelle activity
within 2 m went from 0.089 to 0.146. The code says so, so nobody tries it again.

### Only avoiding what is actually in the way

A potential field knows how far away an obstacle is, but not whether you are
heading at it. So it shoves just as hard at a pillar you were going to sail
safely past as at one you were about to hit. The vehicle would veer a long way
off course to avoid something that was never a threat, which looks like
paranoia and costs distance on most legs.

The repulsion is now gated on two things, either of which alone is enough:

- **align** - does the obstacle sit along the line to the goal
- **closing** - are we moving towards it, whatever the goal happens to be

Off to one side and not closing, both fall to zero and only `obstacle_floor`,
20 percent, is left. That keeps the field honest if the vehicle drifts in later
without letting a bystander pillar drag it off course. The tangential vortex
term gets a stricter gate still: it only exists to break the deadlock when an
obstacle is directly between vehicle and goal, so it now fades out entirely
below `align` 0.5. Applying it to an obstacle off to one side was pure sideways
shove for no reason, and it was most of the detour.

Measured over one mission, by how far the pillar sat from each leg's direct
line:

```
pillar 0.0 m from the path (head-on)  ->  2.67 m detour, 0.60 m clearance
pillar 2.7 to 3.4 m from the path     ->  0.83 to 1.03 m
pillar 4.9 to 8.9 m from the path     ->  0.42 to 1.69 m
```

Before gating, a pillar 3 m off the route pulled the vehicle wide by roughly as
much as one directly in front of it.

Note the residual metre or so on the far legs is not obstacle avoidance at all.
It is the turn at the start of the leg: the vehicle has no sway, so it arcs
into the new heading rather than sliding onto the line.

### How close it passes, and how close it can get

Once the force is capped, `obstacle_influence_radius_m` alone decides how far
out the vehicle starts leaning away, and that sets both the width of the arc
and how close it ends up. Measured on the head-on leg, cap fixed at 45 N:

```
rho0 3.5   detour 3.47 m   0.61 m from the pillar surface   roll 0.34   20.1 s
rho0 3.2   detour 2.99 m   0.36 m from the pillar surface   roll 0.23   19.0 s
rho0 3.0   detour 2.30 m   0.21 m from the pillar surface   roll 0.24   17.8 s
rho0 2.9   detour 2.76 m   0.22 m from the pillar surface   roll 0.24   18.3 s
```

3.2 is the default: 14 percent tighter than 3.5, calmer, and slightly quicker.

Below that it stops being a tuning choice and starts being a collision. The
hull is 0.6 by 0.4, so passing broadside the beam reaches 0.20 m and the
propellers reach 0.33 m either side. At `rho0` 3.2 the vehicle passes 0.36 m
from the pillar surface, which leaves about 3 cm of propeller clearance. At 3.0
it passes at 0.21 m and the propellers are inside the pillar. They have no
collision geometry so nothing stops them, and Gazebo will not complain, but it
is a hit.

Two things do **not** help, both measured rather than assumed:

- **Raising `robot_radius_m`.** Sweeping 0.70, 0.95, 1.20 moved the closest
  approach only 1.04 to 1.15 m. Once the cap binds, the field is flat close in,
  so the standoff is set by momentum and force, not by the margin.
- **Raising the cap.** At 65, 90 and 120 N the detour got *wider*, not
  narrower, and mean yaw rate through the pass went back up to 1.95 rad/s.

### The limit of all this

Two of the things asked of this controller pull against each other, and no
amount of tuning reconciles them:

- a **tight** path past an obstacle needs late, hard avoidance
- a **calm** pass needs early, gentle avoidance, which means a wider arc

Capping the force bought calm at the cost of roughly 0.7 m more detour, 2.75 m
to 3.45 m on the head-on leg. That is a real trade, not a tuning failure. A
reactive potential field only ever sees the force at the vehicle's current
position, so it cannot commit to a route that is both tight and smooth.

Getting both needs a different structure: plan a short path around the obstacle
in advance, with a chosen clearance, and track it. Then the turn is one gentle
early commitment rather than a reaction that grows as the pillar closes. That
is a real piece of work, not a gain change, and it is where this should go next
if the motion still is not good enough.

### Not swinging about

The heading loop was underdamped. With `kp_yaw` 6.0 and `kd_yaw` 2.5 against
a yaw inertia of about 3.25 kg m2 and roughly 2.0 of hydrodynamic damping, the
damping ratio was 0.51, which overshoots and rings: turn too far right, correct
too far left, and so on until it bleeds off. Retuned to `kp_yaw` 5.0 and
`kd_yaw` 6.0, which puts zeta at 0.99, essentially critically damped. Measured
over a 120 s mission: 11 yaw-rate reversals, about one every eleven seconds,
which is roughly one per turn rather than a ring.

### Getting stuck at the waypoint

Two bugs here, found by recording a 300 s mission and reading the trajectory
rather than guessing. Both showed up as the vehicle hanging near a waypoint,
nacelles near vertical trimming depth, apparently unable to finish.

**The hold countdown lived inside the arrival test.** It read naturally:

```python
if distance < goal_tol and speed < settle_speed:
    if not arrived: latch and log
    elif now - arrived > hold_time: pick the next waypoint
```

and it is badly wrong. The vehicle arrives, drifts a few centimetres back
outside the tolerance while station-keeping, and the countdown can no longer
run at all. It then waits until it happens to wander back inside *and* be slow
in the same instant. Measured stalls of 70 to 80 seconds on a 5 second hold.
Arrival now latches, so the hold always completes, and a `leg_timeout_s` gives
up on a genuinely unreachable waypoint rather than hanging.

**Freezing the heading also froze the ability to close.** With no sway, the
only way to correct a lateral error is to turn. Refusing to re-aim inside
`heading_hold_radius_m` therefore left the vehicle hovering just outside the
tolerance, pointing slightly wrong, with no means of fixing it. At 1.2 m that
cost whole legs 40 to 60 seconds. The radius is now 0.25 m, and the 180 degree
whip it was there to prevent is handled by the demand rate limit instead.

Leg times went from 11 to 80 seconds, wildly inconsistent, to 11 to 26 seconds
with a mean of 18.7, and 11 waypoints in 300 s instead of 8.

### Turning round, and why harder is better

A new waypoint can appear directly astern, which is the one genuinely ambiguous
heading demand: +pi and -pi are the same thing, so which way to turn is decided
by the last bit of a float, and it can be decided differently on the very next
tick. The vehicle starts one way, reverses, and skids sideways. The turn
direction is now committed once a big turn starts and held until the turn is
mostly done.

The gains then went the opposite way from intuition. Turning *harder* produces
*less* sway, not more. Measured on the same astern turn:

```
yaw torque  6 Nm, demand 1.3 rad/s   mean sway 0.073 m/s   4 yaw reversals
yaw torque 10 Nm, demand 2.0 rad/s   mean sway 0.124 m/s   2 yaw reversals
yaw torque 18 Nm, demand 3.5 rad/s   mean sway 0.091 m/s   0 yaw reversals

Those numbers said harder was better. On the water it was not, so the default
is 8 Nm. Trust the vehicle over the metric.
```

A soft turn lets the vehicle wallow: it never quite establishes the rotation,
so the heading error hangs around, the demand wanders, and it reverses
direction repeatedly while drifting sideways the whole time. A hard turn
commits and finishes. The reversal count is the honest metric here, not the
sway average, since a wallowing turn spreads a smaller sway over a much longer
window.

### Backing up instead of circling

Shrinking the heading dead zone fixed the hover-stall and immediately created
the opposite failure: the vehicle circled the waypoint instead of arriving at
it. Both are the same problem seen from two sides, and swinging that one knob
just trades one for the other.

The real fix is a property of the vehicle that the controller was ignoring.
**The nacelles tilt through vertical to -90 degrees, so reverse thrust has
exactly the same authority as forward.** Nothing here ever needs to turn more
than 90 degrees to go anywhere. Insisting on nose-first travel meant that every
time the vehicle overshot, the demand flipped 180 degrees and it turned round
while still carrying speed, which walks it around the waypoint in a circle.

Within `reverse_radius_m` the controller now picks whichever of the goal
direction or its opposite is nearer to the current heading, with hysteresis so
it does not dither on the boundary, and simply backs up when that is shorter.
Beyond that radius it always travels nose-first, because on a long leg turning
round once is cheaper and looks far more natural than reversing the whole way.

`terminal_damping` ramps extra velocity braking in over the last 2 m so it
stops on the marker rather than sailing through. Measured: path length inside
2 m of the goal is 1.4 times the straight-in distance on average and never more
than 1.9. Circling would show up as 2.0 and upwards, and did.

### Arriving gracefully

Left to itself the vehicle got twitchy in the last half metre, thrashing the
nacelles to nail the goal. It worked, and it was accurate, but it looked
frantic. Three things caused it, and all three are worth knowing about because
they are generic to this kind of controller.

**The goal direction inverts at the goal.** A few centimetres of overshoot
flips `to_goal` by 180 degrees, so the heading demand whips right round and the
nacelles slam into a turn the vehicle does not need. Fixed by not re-aiming at
all inside `heading_hold_radius_m`, and by rate-limiting the heading demand
everywhere else so it can never step faster than the vehicle could turn anyway.

**Full authority right up to the goal.** Nothing told the controller to ease
off, so it approached at cruise gains and braked hard. `approach_taper_m`
scales the thrust caps down with distance, to a floor of 25 percent, which is
still far more than enough to close the last metre.

**The nacelle angle is meaningless at low thrust.** `atan2` of two numbers that
are both nearly zero is noise, and near the goal all the demands are small.
`tilt_allocator.py` now holds the last angle below `THRUST_DEADBAND_N` and
rate-limits the command to `MAX_TILT_RATE`, 8.0 rad/s. Since the servo itself
does 5.0 rad/s, the angle being asked for is now one the nacelle can actually
be at, rather than one it is perpetually slewing towards. Measured over a full
mission at the earlier 3.0 rad/s setting, the command never stepped more than
0.0600 rad between ticks, exactly the limit, across 3502 commands per nacelle.

Some of this is inherent rather than fixable. The vehicle has no sway, so the
only way to correct a sideways error is to turn, and "sideways" becomes
ill-defined as the error goes to zero. A vehicle with lateral thrusters would
simply slide the last few centimetres. That is the price of doing everything
with four propellers.

### Known limitation

With five pillars this matters far more than it did with one. Potential fields
have local minima. With more obstacles, or a concave
arrangement, the vehicle can settle where attraction and repulsion cancel and
never arrive. The vortex term handles the single collinear pillar; anything
harder needs a global planner, which is out of scope.

## The world

A swimming pool, 25 m long, 20 m wide, 5 m deep: x from -5 to 20, y from -10 to
10, floor top at z = -5, water surface at z = 0.

- White floor with seven lane lines every 2.5 m from y = -7.5 to 7.5, each with
  the usual "T" crossbar near either end. Visual only.
- Four white walls with a blue waterline tile band. They have collision
  geometry, so the vehicle is properly contained.
- Translucent water plane at z = 0, visual only. Buoyancy is uniform through
  the whole world, so nothing happens if the vehicle crosses z = 0.
- Five pillars, radius 0.35 m, floor to surface, at (5, 0), (12, 4.5),
  (12, -4.5), (2.5, 5.5) and (2.5, -5.5). No pillar is closer than 4.5 m to a
  wall, and the closest pair is 6.0 m apart. That second number matters: two
  pillars close together form a pocket a potential field can get permanently
  stuck in, so pulling them inboard trades wall clearance against pocket risk.
- Green goal marker, moved to each new waypoint.

## Telemetry and the dive map

Three pieces, and the split matters: the recorder needs ROS, the builder does
not, so you can regenerate the page from an old CSV without a simulator.

```bash
ros2 run underwater_sim record_dive.py 300          # live, during a mission
python3 src/underwater_sim/scripts/build_dive_map.py run.csv
xdg-open dive_map.html
```

`record_dive.py` writes one row per odometry message: pose, body velocities,
the current goal, and all four thrusts and nacelle angles. So the CSV holds
both what the vehicle did and what it was being asked to do.

`build_dive_map.py` reads that plus the world file, and works out per-leg
duration, path length against straight-line distance, depth change, arrival
accuracy, and clearance to every pillar at every sample. It flags five kinds of
event: **arrival**, **skipped** (a leg abandoned on timeout, which is a local
minimum), **nearmiss**, **saturated** (a nacelle pinned at its 25 N limit) and
**attitude** excursions.

The page plays the run back: a marker with a heading arrow and a short trail
flies the recorded path while both timelines follow it, at 1x to 8x, with a
scrub slider and space to pause. Playback advances by wall-clock time rather
than a fixed number of samples per frame, so 1x is true to life regardless of
how long the run was or how fast it was sampled.

That forced one optimisation worth keeping: the flown path is stroked once per
depth band rather than once per segment. Six thousand separate stroke calls per
frame was fine for a static picture and far too slow to animate. The camera's
trigonometry is also hoisted out of the projection function, since it was being
recomputed for every one of those points.

Two details worth knowing, both learned the hard way:

**The last leg is cut short, not abandoned.** The recording stops mid-leg, so
counting that segment as a failure invents a local minimum that never happened.
It is reported separately.

**`NaN` is valid Python but not valid JSON.** The goal columns are NaN until
the first `/mission/goal` message lands, and `JSON.parse` throws on NaN, which
renders the page blank with no useful error. The builder converts them to
`null` and dumps with `allow_nan=False` so it fails loudly rather than
producing a broken page.

`mission_control.py` publishes the current goal on `/mission/goal` purely so
the recorder can segment legs. It has no effect on control.

## Topics

```
/model/tilt_auv/odometry                                nav_msgs/Odometry  (from sim)
/model/tilt_auv/joint/prop_{fl,fr,rl,rr}_joint/cmd_thrust  std_msgs/Float64 (Newtons)
/model/tilt_auv/joint/tilt_{fl,fr,rl,rr}_joint/cmd_pos     std_msgs/Float64 (radians)
```

## What is in here

| Path | Purpose |
| --- | --- |
| `worlds/underwater_world.sdf` | Pool, pillar, goal marker, world Buoyancy plugin |
| `models/tilt_auv/model.sdf` | The tilt-rotor vehicle. Generated file, see the header |
| `scripts/tilt_allocator.py` | Extended-thrust allocation, 5-DOF wrench to 4 thrusts + 4 angles |
| `scripts/mission_control.py` | 3D potential field and the waypoint mission |
| `launch/underwater_sim.launch.py` | Sets `GZ_SIM_RESOURCE_PATH`, starts gz sim and the bridge |
| `config/bridge.yaml` | Odometry and clock in, 4 thrusts + 4 nacelle angles out |

## Measured behaviour

A full mission, plus controlled A/B runs on the first leg and on an astern turn:

- 7 to 8 waypoints per run, all within 0.31 to 0.45 m, every hold exactly 5 s
- Pillar pass: 2.99 m detour, 0.36 m from the pillar surface, 19.0 s
- Pillar pass mean yaw rate 0.37 rad/s, against 1.93 with the force uncapped
- Pillar 3 m off the route: 0.8 to 1.0 m of deviation, not a swerve
- Astern turn: zero yaw-rate reversals, peak sway 0.225 m/s
- Terminal path ratio 1.42 mean, so it arrives rather than circling
- Nacelle command slew held at its limit, verified at the earlier 3.0 rad/s setting
- Zero reversed propellers
- No plugin load errors and no physics aborts

## Three things that differ from the original spec

Each one was a bug that stopped the sim working, not a preference.

1. **Hull mass is 72 kg, not 70 kg.** The hull displaces 0.072 m3, which is
   72 kg of water. At 70 kg it has about 20 N of positive buoyancy and rises at
   roughly 0.47 m/s with nothing to stop it, since the water surface is visual
   only. On the tilt-rotor the hull is 71.956 kg so that hull plus nacelles plus
   props totals exactly 72.000 kg.

2. **The pool floor is a box, not a plane.** A `<plane>` collision geometry has
   an unbounded AABB, which trips an assertion in the ODE collision space
   (`aabbBound >= dMinIntExact`) and aborts Gazebo with a core dump.

3. **Quadratic drag uses `<xUabsU>`, not `<xUU>`.** `<xUU>` multiplies by `u*u`,
   dropping the sign, so drag pushes the vehicle along its own direction of
   travel as soon as a velocity component goes negative. That diverges within
   seconds and takes the collision space out with it. `<xUabsU>` uses `u*|u|`,
   the sign-correct Fossen term. Gazebo warns about this at startup.

The scope also grew well past the original spec, on request. It listed
`"Depth/heave control or vertical thrusters"` as out of scope and asked for a
passively buoyant 3-DOF planar vehicle. The tilt-rotor is a 5-DOF vehicle with
active depth control, so the world, the vehicle, the allocator and the
behaviour node were all redesigned. The old planar vehicle is still in the tree.
