# Setting up Vega-Biobuzz on a new laptop

The repo builds on its own: everything it needs comes from the internet the first time you build. Nothing has to be copied from another laptop for the code to compile.

## 1. Install
- **Android Studio** (current version): https://developer.android.com/studio. It includes the Java 17 runtime the build needs.
- **REV Hardware Client** (optional, for updating hub firmware): https://docs.revrobotics.com/rev-hardware-client
- **Git** (macOS: run `git --version` in Terminal and accept the install prompt).

## 2. Get the code
1. In Android Studio: **File → New → Project from Version Control**.
2. URL: `https://github.com/Vega7407/Vega-Biobuzz.git`, pick a folder, **Clone**.
3. When asked, **Trust** the project.

## 3. First build
1. Wait for **Gradle sync** to finish (bottom status bar). The first sync downloads Gradle 8.9, the FTC SDK 11.0 libraries, Road Runner and FTC Dashboard. This takes a few minutes and needs internet.
2. If Android Studio offers to install a missing Android SDK platform or the NDK, accept.
3. `local.properties` is created automatically with your own SDK path. It is gitignored on purpose; never commit it.
4. **Build → Make Project**. It should finish with `BUILD SUCCESSFUL`.

If sync fails with a Java version error: **Settings → Build, Execution, Deployment → Build Tools → Gradle → Gradle JDK** → choose the bundled **jbr-17** (or any JDK 17).

## 4. Deploy to the Control Hub
1. Power on the robot. On the laptop, join the Control Hub's Wi-Fi network (its name is shown on the Driver Hub; default password `password` unless your team changed it).
2. Connect Android Studio to the hub over Wi-Fi: in **Terminal** inside Android Studio, run
   `adb connect 192.168.43.1:5555`
   (On macOS/Linux, if `adb` isn't found: `~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555`.)
   Or plug the Control Hub in with a USB-C cable instead.
3. The device list in the toolbar should show **REV Robotics Control Hub**.
4. Make sure the run configuration next to it is **TeamCode**, then press **Run ▶**. The bottom bar will say *Launch succeeded*.
5. On the Driver Hub, the robot controller restarts; select your OpMode and press **INIT**.

## 5. REV Driver Hub
- The code runs on the **Control Hub**; the **Driver Hub** only runs the Driver Station app and the gamepads. You never deploy code to the Driver Hub.
- This project is FTC SDK **11.0**. The Driver Hub's Driver Station app, and the Control Hub's Robot Controller OS/firmware, should be on version 11.0 too, or the Driver Hub shows a version-mismatch warning and may refuse to connect. Update both with the **REV Hardware Client** (plug each hub into the laptop by USB-C).
- After deploying, pick the OpMode on the Driver Hub, press **INIT**, then **▶**.
- Gamepads: the code uses both Xbox-style names (`a`, `b`, `x`, `y`) and PlayStation names (`cross`, `circle`, `square`, `triangle`); on the Driver Hub they are the same buttons (A = Cross, B = Circle, X = Square, Y = Triangle).

## 6. Hardware config names
The names in the code must exactly match (case-sensitive) the active configuration on the Driver Hub, or the OpMode crashes on INIT. Current names used:
- Drive: `frontLeft`, `backLeft`, `frontRight`, `backRight`
- Mechanisms: `intake`, `outtake`, `turret`
- Servos: `servoKicker`, `servoStopper`, `servoFlowerLeft`, `servoFlowerRight` (QualsTeleOp/PIDtest); `servo1`, `servo2` (test OpModes); `feeder` (AutonTest)
- IMU: `imu`

Note: Road Runner's `MecanumDrive.java` still uses the quickstart names `leftFront`, `leftBack`, `rightFront`, `rightBack`, so OpModes that use `MecanumDrive` (AutonTest, testLQIandPID, motorTestDrive, turrettest) need those names, or `MecanumDrive` updated.
