# Setting up the Pedro Pathing Auto

1. Start from the Pedro Quickstart (github.com/Pedro-Pathing/Quickstart) so Gradle, `Constants.java` and the Tuning OpMode are already correct for your Pedro version. Copy this repo's `BioBuzzAutoTipHive.java` and `subsystems/Shooter.java` into that project's `teamcode` package.
2. In `Constants.java`, use `FollowerBuilder` with `.mecanumDrivetrain(...)`, `.threeWheelLocalizer(...)` and `.pathConstraints(...)`. Put your real motor names and odometry encoder names there.
3. Run the Pedro tuners in this order: localizer (forward, lateral, turn), then automatic velocity and zero-power-acceleration, then PIDs. Check that pushing the robot forward raises X, pushing it left raises Y, and turning counterclockwise raises heading.
4. Edit the poses in `BioBuzzAutoTipHive.java` (START, SHOOT, PARK) from real field measurements. Set `RED` for the red side.
5. First run with `USE_SHOOTER = false`. The robot should leave the wall and park in the loading zone (8 pts).
6. After the shooter is built, config names are `shooterLeft`, `shooterRight`, `feeder` (CR servo) and `hood`. Calibrate `Shooter.java` speeds and hood positions, then set `USE_SHOOTER = true`.
7. Limelight: set `USE_LIMELIGHT_ALIGN = true` only when you have a pipeline that reliably sees something on the hive. Config name is `limelight`. If the robot turns away from the target, flip the sign of `-AIM_KP * tx`.
