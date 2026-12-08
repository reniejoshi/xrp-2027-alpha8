# XRP 2027 Alpha 8
Offseason migration of [xrp-2026](https://github.com/reniejoshi/xrp-2026)

### Tested Versions
| Component | Version |
|---|---|
| WPILib | [2027.0.0 Alpha 8](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8) |
| GradleRIO plugin | `org.wpilib.GradleRIO` 2027.0.0-alpha-8 |
| Java | 25 |
| AdvantageKit | 27.0.0-alpha-7 |
| Commands V2 | 1.0.0 |
| PathplannerLib | 2027.0.0-alpha-4.1 |
| XRP-Vendordep | 1.0.0 |

## Migration notes (2026 to 2027)

Check this post for major changes: https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html

| 2026 | 2027 |
| :--- | :--- |
| `edu.wpi.first.*` packages | `org.wpilib.*` |
| `ChassisSpeeds` / `DifferentialDriveWheelSpeeds` | `ChassisVelocities` / `DifferentialDriveWheelVelocities` |
| `BuiltInAccelerometer` (on XRP/Romi) | Removed (use `OnboardIMU` once XRP HAL support is patched) |
| `SmartDashboard.putNumber(...)` / `Sendable` | `org.wpilib.telemetry.Telemetry.log(...)` |
| `SmartDashboard.getNumber(...)` | `org.wpilib.tunable.Tunables.addDouble(...)` |
| `SendableChooser` (`setDefaultOption` / `addOption`) | `org.wpilib.tunable.Selectable` (`addDefault` / `add`) + `Tunables.publish(...)` |
| `SendableRegistry` (`add` / `addChild` / `addLW`) | Removed (delete LiveWindow child calls or log explicitly via `Telemetry`) |
| `DriverStation.silenceJoystickConnectionWarning(true)` | Removed (converted to persistent `Alert`s; `DriverStation` split into `RobotState` & `MatchState`) |
| `robotInit()` in `TimedRobot` | `Robot()` constructor |
| `command.schedule()` (Commands v2) | `CommandScheduler.getInstance().schedule(command)` (v2) or `Scheduler.getDefault().schedule(command)` (v3) |

### Known Issues
- [Romi/XRP Accelerometer no longer accessible](https://github.com/wpilibsuite/allwpilib/issues/9456)
- [XRP Encoder not responding](https://github.com/wpilibsuite/allwpilib/pull/9095)

### XRP Details

Wi-Fi SSID: whoopie

XRP Web UI: http://192.168.42.1:5000/

### Notes and Findings
<details>
<summary>
Power cycle to troubleshoot connection issue over USB
</summary>
While the XRP is plugged into USB, press the `RESET` button to reboot the chip.
To perform a full power drain, flip the power switch OFF.
Unplug both the power and USB-C cables and wait for 5 seconds.
Plug in only USB-C and flip the switch ON.
`PICODISK` should appear in Thunar and the XRP Wi-Fi network should be detected.
</details>

<details>
<summary>
Fix Linux NetworkManager "No Internet" drop
</summary>
Open Advanced Network Configuration (`nm-connection-editor`) from XFCE Application Finder.
Double-click `whoopie`.

- General tab: set the automatic connectivitiy priority to 10.
- IPv6 Settings tab: change Method to Disabled.

Click Save (note: requires the correct password to be entered in the Wi-Fi Security tab)
</details>