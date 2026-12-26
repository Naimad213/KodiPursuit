# Publishing without showing the source

JitPack: teams can also depend on `com.github.Naimad213:KodiPursuit:<tag>`. JitPack builds the tag from the repository source with `jitpack.yml`, so the repository must be public for it; the R8 rules then only obfuscate names in the built library.

The source of KodiPursuit lives only in this repository, which must be **private**. Teams get a compiled, obfuscated
library from a separate **public** repository, `KodiPursuit-maven`, served by GitHub Pages.

## One-time setup

1. In GitHub, open this repository's Settings and under "Danger Zone" change the visibility to **private**. (The history
   already pushed while it was public stays readable to anyone who cloned it earlier.)
2. Create the public repository `KodiPursuit-maven`, clone it next to this one, and turn on Pages for the `main` branch
   (Settings, Pages, "Deploy from a branch", `main`, folder `/ (root)`).

## Each release

1. Raise `version` in `TeamCode/build.gradle` (and the number in `README.md`, Step 1).
2. Run `scripts/publish-binary.sh ../KodiPursuit-maven` here. It builds the release library with R8
   (`TeamCode/proguard-rules.pro`), writes it as a Maven folder into the public clone, copies the `templates`, the public
   README (the Developing section is cut out) and `docs/CHAINING.md`, and stores `release-mappings/<version>.txt` here.
3. In the public clone run `git status`, check that only `maven/`, `templates/`, `docs/` and `README.md` changed, then
   commit and push.

## What R8 keeps and hides

The keep rules in `TeamCode/proguard-rules.pro` leave the public API readable: `KodiRobot` (and `Builder`),
`DriveConstants`, `PinpointConstants`, `TwoWheelConstants`, `KodiPursuit`, `KodiSubsystem`, `KodiMotor`, `PathStatus`,
`MotorTier`, `Point`, `MotionState`, `KodiConfig`, `KodiConfigException` and `KodiTuner`. Every other class and method is
renamed to a letter and moved into one package, so the math and the structure of the folders are not visible. The
`templates` are left out of the library on purpose: teams copy them from the public repository.

Add a new class to the keep rules if a team has to call it. A new `@Config` class needs its fields kept, otherwise
KodiVisualizer will show scrambled names.

A determined person can still decompile the library and read obfuscated code. This removes the source and the readable
names; it is not encryption.
