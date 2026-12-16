# Slingshot3D: 3D Physics Testbed

Observe rigid-body collisions, soft-body deformations, and water particle dynamics within a single Swing window. Press **L** to enter the dual-sphere drop experiment and record the rebound curves of two distinct materials.

## Execution and Compilation

After extracting the archive completely, run the application using Java 17 or later with a graphical user interface. The executable program and three skybox textures are bundled inside **Slingshot3D.jar**, enabling offline demonstration.

1. If `.jar` files are already associated with Java on your system, double-click **Slingshot3D.jar**.
2. If double-clicking opens an archive manager or fails to launch a window, open a terminal in the extracted directory and execute `java -jar Slingshot3D.jar`. You can verify your active Java version using `java -version`.
3. When running from source code, select JDK 17 or later in your IDE, configure `src` as the source root, set the project root directory as the working directory, and launch `com.slingshot3d.Main`. The source code is UTF-8 encoded and relies exclusively on standard Java and Swing.

![Three-State Shooting Range](docs/screenshots/overview.png)

## Pool Back Wall and Rim

In Level 2, press **4** to switch to the pool close-up view. Select the soft block and place objects on the ground near the back wall. Alternatively, sequentially add wooden crates and soft blocks at the pool corner, press Space to pause, and press **N** to step through the simulation frame by frame. Objects can clear the top of the pool rim, whereas the pool walls obstruct objects moving at lower elevations.

The figures below are captured from the same block-drop experiment. In Level 2, a soft block is spawned at $x = 2\text{ m}, z = 20\text{ m}$, simulated for 90 steps, and recorded at $1.50\text{ s}$.

| Checking Soft-Block Corners Only | Checking Deformed Overall Contour |
|---|---|
| ![Original Contact Model](docs/screenshots/pool-rim-before.png) | ![Revised Contact Model](docs/screenshots/pool-rim-after.png) |

The [Pool Wall Test Log](docs/pool-wall.csv) and [Baseline Model Comparison Log](docs/pool-wall-before.csv) contain the same set of 64 test cases; refer to the [Implementation Specification](docs/SPEC.md) for detailed inputs and evaluation criteria.

## Observing Level 3

1. Click **3 Domino Tower**, then click **Reset & Demo**. The application reloads Level 3 using default gravity, an iron sphere, and a $30^\circ$ elevation angle, switching directly to the domino close-up view. The automated demonstration and manual launches execute identical physics calculations.
2. Press **X** to toggle quarter-speed playback, Space to pause, and **N** to advance step by step. The close-up camera tracks only dominoes that have tilted by at least $45^\circ$. Other camera views track all targets across the entire level, including wooden crates and buoys.
3. For manual operation, click **Reset Current Level** to return to the shooter view. After launching the sphere, press **4** to observe the impact. Compare base sliding versus body rotation when the sphere strikes the center, upper edge, or lateral side of a domino. Press **1** to return.
4. The five dominoes are arranged in coral red, golden yellow, cyan-green, blue, and violet. Pip counts from one to five on the upper faces allow individual tiles to be distinguished when overlapping. Color definitions are centralized in SceneColors.java, and the right-hand control panel utilizes native light-themed Swing components.

[Initial Arrangement](docs/screenshots/domino.png)　[Toppling Process](docs/screenshots/chain.png)　[Settled State](docs/screenshots/settled.png)

![Domino Chain Reaction in Level 3](docs/screenshots/chain.png)

## Observing Level 4

Select **4 Soft Wall Challenge** and press **4** to switch to the soft-wall close-up view. Press **1** to return to the shooter view, launch the sphere, and press **4** again to observe the compression and elastic rebound of the soft blocks. You may also select the soft block from the drop-down menu and click repeatedly on the same ground area to observe how adjacent blocks separate and settle.

[Initial Soft Wall Configuration](docs/screenshots/wall.png)　[Impact on Soft Wall](docs/screenshots/wall-hit.png)　[Soft Blocks in the Pool](docs/screenshots/water-soft.png)

## Playback Speed

Free-play scenes default to **1.25×** speed. The right-hand panel allows switching to real-time (**1×**), slow motion (**0.25×**), or **1.5×**. Press **X** to toggle slow motion, and press it again to restore the previous playback multiplier. Switching scenes automatically exits slow motion. The dual-sphere experiment defaults to **1×** playback, with both plotted curves and CSV exports indexed by simulation time. Modifying playback speed does not alter gravity, collision parameters, or the fixed simulation timestep.

## Additional Demonstrations

- In the Three-State Shooting Range, inspect the 14 entities and 360 water particles listed on the right. An entire water pool occupies only a single slot in the entity list. Select an object type from the "Click Ground / Random Spawn" drop-down menu, click on the field, and observe how the node and spring counts update dynamically.
- In the pool scene, press 4 to observe water entry and buoyancy, and press X to toggle quarter-speed playback. Switch to Domino Tower or Soft Wall Challenge, then use Space to pause and N to single-step through pre- and post-collision displacements and strains.
- Press L to enter the dual-sphere experiment. Both spheres are released simultaneously with their bottom surfaces $3\text{ m}$ above the ground; under default gravity, sampling completes after $4\text{ s}$ and pauses automatically. Press R to repeat the trial. To preserve experimental results, export the CSV file before relaunching, switching scenes, or adjusting gravity. Dragging the gravity slider clears the curves and pauses the simulation upon release; press Space to initiate the next trial.
- Observe the first rebound of both spheres. Neglecting air resistance, the theoretical peak height of the first bounce equals the initial drop height multiplied by the square of the coefficient of restitution. Discrete sampling timestamps do not necessarily coincide with the exact apex.

![Dual-Sphere Drop Experiment](docs/screenshots/drop.png)

## Controls

| Action | Function |
|---|---|
| Left-click and drag sphere downward, then release | Preview trajectory and launch in free-play scenes. In side view, drag downward and to the left; press Esc to cancel. Trajectory dots indicate unobstructed motion. |
| Mouse wheel or Up/Down arrow keys | Adjust launch elevation while aiming; zoom camera otherwise. In side view, pull direction is determined by cursor position. |
| Left-click on field ground | Spawn the selected object in the region $z \ge 3\text{ m}$. Up to 80 entities are retained simultaneously. |
| Right-click and drag | Orbit camera |
| Middle-click or Shift + right-click and drag, W/A/S/D | Pan camera |
| 1 / 2 / 3 / 4 | Shooter, Side, Overview, and Close-up views (Pool in Levels 1–2, Dominoes in Level 3, Soft Wall in Level 4). Selecting a view cancels sphere tracking. |
| F / X / T | Track sphere, toggle slow motion, switch sphere material |
| Space / N | Pause/resume simulation, single-step while remaining paused |
| L / R | Toggle mode, reload or relaunch spheres in the dual-sphere experiment |

## Deliverables

- [Word Course Report](Slingshot3D_Report.docx)　Structured into five chapters; Table 1 details the implementation and verification methodology for each of the eight course requirements.
- [Experimental Data](docs/drop-earth.csv)　241 records under standard gravity, including the initial timestamp.
- [Technical Specification](docs/SPEC.md) and [Class Diagram Source](docs/class_diagram.puml).
- [Test Log](docs/test-results.txt) and [Early-Version Benchmark Timings](docs/benchmark.txt). Early benchmarks measured physics steps only; phased frame timings are detailed below.
- `src/com/slingshot3d/` contains 24 Java source files. The test suite provides SelfTest, RegressionTest, DominoTest, SoftContactTest, SoftSweep, Preview, Benchmark, WaterExperiment, FrameBenchmark, WindowRate, and PoolWallTest.
- [Pool Close-Up](docs/screenshots/pool.png) and [Complete Rebound Curves](docs/screenshots/result.png). Offline screenshots omit the real-time FPS counter.
- [Domino Input Sweep](docs/domino-sweep.csv)　Each trial runs for $6\text{ s}$, recording fallen tile count, maximum penetration overlap, minimum corner elevation, and rollback count.
- [Dense Soft-Block Spawn Sweep](docs/soft-sweep.csv)　12 trials each for Levels 2 and 4, recording center-to-center spacing, peak strain, and rollback count.

## Command-Line Reproduction

Execute the following commands from the project root directory using JDK 17 or later. The first command compiles all source and test files, and the second launches the GUI from the compiled classes. Testing suites may be run after closing the window.

```text
javac --release 17 -encoding UTF-8 -d build src/com/slingshot3d/*.java test/*.java
java -cp build com.slingshot3d.Main
java -cp build com.slingshot3d.SelfTest
java -cp build com.slingshot3d.RegressionTest
```

The following commands sequentially output the 24 soft-block trials, 66 domino trials, and physics-step timings for Level 2. The final command uses the release JAR to render an offline close-up snapshot of Level 4 (level and camera indices are zero-based).

```text
java -cp build com.slingshot3d.SoftSweep
java -cp build com.slingshot3d.DominoTest
java -cp build com.slingshot3d.Benchmark
java -jar Slingshot3D.jar --snapshot wall.png 3 3 idle 1
```

## Reproducing Experiments from Chapter 4 of the Report

After compiling the codebase in the root directory as shown above, run the following three benchmark suites individually:

```text
java -cp build com.slingshot3d.WaterExperiment
java -cp build com.slingshot3d.FrameBenchmark
java -cp build com.slingshot3d.WindowRate
```

By default, these commands generate water-local.csv, frames-local.csv, and window-local.csv in the current working directory. Subsequent runs overwrite the corresponding local files while preserving the reference samples submitted under docs. Optionally, append a custom output filename after the class name.

- [Dual-Sphere Water Entry](docs/water.csv)　The pool contains 300 particles with a quiescent water surface elevation of $1.40\text{ m}$. Both sphere centers start at an elevation of $1.50\text{ m}$ with a horizontal separation of $3\text{ m}$. Center elevations are recorded at every physics step, yielding 601 rows including the initial state.
- [Phased Frame Timing](docs/frames.csv)　Levels 2, 3, and 4 undergo 180 warm-up steps each, followed by 3 recorded runs of 180 steps per level. Each frame advances one physics step and renders the complete interface onto a $1260 \times 766$ canvas, producing 540 rows per level. Statistical methods are detailed in Table 6 of the report.
- [Real-Time Window Frame Rate](docs/window.csv)　Requires a desktop display environment. The test positions the Swing window off-screen and runs at the default 1.25× speed. Each level runs for approximately $1.1\text{ s}$ before sampling the window's FPS counter every $0.6\text{ s}$ for 8 readings, then advances to the next scene. The window closes automatically upon completion.

Both timing suites utilize the close-up camera view for each respective level. Level 2 uses a $24^\circ$ elevation angle and a 250-pixel vertical drag; Level 3 runs "Reset & Demo"; Level 4 uses a $30^\circ$ elevation angle and a 200-pixel drag. Measured timings vary depending on hardware specifications, graphics drivers, and system load.

## Assets

The three skybox panoramas are retained from the original project. Originally sourced from [Poly Haven](https://polyhaven.com/hdris), the assets are belfast_sunset_puresky, kloofendal_48d_partly_cloudy_puresky, and kloppenheim_02_puresky, licensed under CC0.
