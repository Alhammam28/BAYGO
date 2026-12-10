# المساهمة في BAYGO · Contributing

شكراً إنك تبي تساعد!

- **مشكلة أو فكرة:** افتح Issue واكتب وش صار، ووش كنت متوقع، ونسخة BAYGO (تطلع في أول سطر بالـ Driver Station).
- **تعديل كود:** سوّ fork وbranch، وتأكد إن الاختبارات كلها تنجح قبل الـ Pull Request:
  ```
  gradlew :BAYGO:testDebugUnitTest :TeamCode:assembleDebug
  ```
- أي ميزة جديدة يكون معها اختبار محاكاة في `BAYGO/src/test/java`.
- واجهة الداشبورد بالإنجليزي، والشرح في `BAYGO/README.md` بالعربي.

---

- **Bugs and ideas:** open an issue with what happened, what you expected, and the BAYGO version (first line in the Driver Station).
- **Code:** fork, branch, and make sure every test passes before opening a pull request (command above). New features come with a simulation test in `BAYGO/src/test/java`.
- Changes to the FTC SDK itself (`FtcRobotController/`) belong in [FIRST's repository](https://github.com/FIRST-Tech-Challenge/FtcRobotController), not here.
