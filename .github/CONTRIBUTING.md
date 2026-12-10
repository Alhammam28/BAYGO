# Contributing to BAYGO

Thank you for helping!

- **Bugs and ideas:** open an issue with what happened, what you expected, and the BAYGO version (the first line on the Driver Station).
- **Code:** fork, branch, and make sure every test passes before you open a pull request:
  ```
  gradlew :BAYGO:testDebugUnitTest :TeamCode:assembleDebug
  ```
- Every new feature comes with a simulation test in `BAYGO/src/test/java`.
- Everything in this repository is written in English: the library, the dashboard, TeamCode and the docs. `EnglishOnlyTest` checks it.
- Motor, gearbox and servo numbers come from the makers' published specs; say where a new one comes from.
- Changes to the FTC SDK itself (`FtcRobotController/`) belong in [FIRST's repository](https://github.com/FIRST-Tech-Challenge/FtcRobotController), not here.
