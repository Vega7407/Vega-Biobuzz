# Road Runner autos: setup, tuning, measuring and testing

## What's in the code

- Four autos in the Driver Hub's **Autonomous** list, group **Biobuzz**:
  `Red - Start 1 (RR)`, `Red - Start 2 (RR)`, `Blue - Start 1 (RR)`, `Blue - Start 2 (RR)`.
- Each file (`TeamCode/.../opmodes/auto/RedStart1Auto.java` and the others) holds that auto's
  positions at the top. The shared routine is in `BiobuzzAutoBase.java`.
- Game plan, in order: spin up the flywheel and shoot the preload → drive into the garden and
  intake → drive to the tied seesaw and shoot → back into the flower and intake → shoot → park.
- The robot never strafes. For each move it turns toward the target (or away from it when
  backing up), drives straight, then turns to the measured heading.
- **Until `POSITIONS_MEASURED = true` in a file, that auto shows a message and does not move.**

### Coordinates

Each auto treats its own starting spot as **(0, 0) facing 0°**. Inches and degrees:
+x = straight ahead of the robot at the start, +y = to the robot's left, counterclockwise is positive.
This is exactly what `LocalizationTest` shows, so positions measured there can be typed straight in.

## Step 1: deploy

1. Android Studio: **Git → Pull**, then wait for the Gradle sync.
2. Connect the laptop to the robot's Wi-Fi.
3. If the Control Hub isn't in the device list, run in Android Studio's Terminal:
   `~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555`
4. Pick the Control Hub, keep **TeamCode** selected, press the green ▶.

If INIT says the hub firmware is out of date, update it with the REV Hardware Client.

## Step 2: tune Road Runner (once, about 1–2 hours)

Every tuning value in `MecanumDrive.java` is still 0, so Road Runner cannot drive yet.
Follow the official guide: https://rr.brott.dev/docs/v1-0/tuning/ (this robot uses
**drive encoders**, no dead wheels). The tuning OpModes are in the TeleOp list, group
**quickstart**. Most of them need FTC Dashboard: with the laptop on the robot's Wi-Fi, open
http://192.168.43.1:8080/dash

Order:
1. `MecanumMotorDirectionDebugger`: every wheel must spin forward. If one doesn't, stop and fix that first.
2. `ForwardPushTest` → `inPerTick`
3. `LateralPushTest` / `LateralRampLogger` → `lateralInPerTick` (needed even though you don't strafe)
4. `ForwardRampLogger` → `kS`, `kV`
5. `AngularRampLogger` → `trackWidthTicks`
6. `ManualFeedforwardTuner` → fine-tune `kV`, `kA`
7. `ManualFeedbackTuner` → `axialGain`, `lateralGain`, `headingGain`
8. `SplineTest` → final check

Type each result into `MecanumDrive.java` → `Params`, then deploy again.

## Step 3: measure the positions (for each of the four autos)

1. Put the robot exactly on that auto's starting spot, facing the way it starts in a match.
2. Run **LocalizationTest** (TeleOp list, group quickstart) and press Play.
3. Drive with gamepad 1 to each spot, in game-plan order. At each one, write down **x**, **y**
   and **heading (deg)** from the Driver Hub:
   - `PRELOAD_SHOOT`: where it shoots the preload (`0, 0, 0` if it shoots from the start)
   - `GARDEN_PICKUP`: in the garden with the intake on the balls
   - `SEESAW_SHOOT`: on the other side, lined up to the tied seesaw
   - `FLOWER_PICKUP`: backed into the flower
   - `FLOWER_SHOOT`: where it shoots the flower balls
   - `PARK`: at least half the robot inside the parking box (aim for the middle for margin)
4. Type them into the auto's file as `pose(x, y, heading)` and set `POSITIONS_MEASURED = true`.
5. If you lose track, stop LocalizationTest and start again from the starting spot.

## Step 4: first test on the field

1. Clear the field. Put the robot on the starting spot. Select the auto, press **INIT**.
2. The Driver Hub should say **Ready** and show how long shooting takes.
3. Press **Play**. Be ready to press **Stop**.
4. While it runs, the Driver Hub shows the current step, time, x, y and heading.
   The step and path also show on FTC Dashboard.
5. After it finishes, the final position stays on screen. If less than half the robot is in
   the box, adjust `PARK` and redeploy.

## Settings in `BiobuzzAutoBase.java`

| Setting | Now | What it does |
|---|---|---|
| `MAX_DRIVE_SPEED_IN_PER_SEC` | 25 | Moderate first-test speed; raise after tuning |
| `KICKS_PER_SHOOT` | 8 | Kicks at each shooting spot (4 balls) |
| `KICK_UP_SEC` / `KICK_DOWN_SEC` | 0.35 / 0.35 | How long the kicker stays up / down |
| `INTAKE_DWELL_SEC` | 0.75 | Extra intaking time at each pickup spot |
| `PARK_DEADLINE_SEC` | 24 | Anything not done by then is skipped so it can park |
| `AUTO_TIME_LIMIT_SEC` | 29.5 | Everything stops after this |
| `..._BACKWARD` | flower = true | Which moves are driven backward |

**Time check:** 3 shooting spots × 8 kicks × 0.7 s = 16.8 s of shooting, before any driving.
If the robot keeps running out of time, lower `KICKS_PER_SHOOT` or the kick times, or raise the
speed once Road Runner is tuned.
