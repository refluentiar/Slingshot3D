package com.slingshot3d;

/**
 * 命令行物理与渲染自测套件（无窗口 headless 运行），覆盖 M1–M5 全部物理、渲染、流体与容错契约。
 */
public class SelfTest {
    private static int passed = 0;
    private static int failed = 0;

    private static void check(String name, boolean cond, String detail) {
        if (cond) {
            passed++;
            System.out.println("[PASS] " + name + (detail != null ? " -> " + detail : ""));
        } else {
            failed++;
            System.out.println("[FAIL] " + name + (detail != null ? " -> " + detail : ""));
        }
    }

    public static void main(String[] args) {
        testM1Vec3();
        testM1Camera();
        testM1ProjectileParabola();
        testM1RubberBounce();
        testM2Slingshot();
        testM3StackedBoxesStable();
        testM3MomentumConservation();
        testM3Level0Knockdown();
        testM3SoftBlockDrop();
        testM3SoftImpactAndRecover();
        testM3HighSpeedWallNoTunnel();
        testM3AllLevelsStability();
        testM4VictoryMessage();
        testM5RearPouchBehindBall();
        testM5ReboundOscillation();
        testM5IronBallRange20to24m();
        testM5OverhangFallsAndFloatingCalm();
        testM5FluidSpatialHashAndSph();
        testM5FluidBuoyancy();
        testM5FluidSplashAndRubberSkip();
        testM5FluidPerfUnder4ms();
        testM5CheckpointRollback();
        testM5FluidNoIntangibleWall();
        testM5CameraCloseupAndPan();
        testM5SkyAssetsLoaded();
        testM5SoftNoFloatingRotated();
        testM5PoolOverhangTiltsNaturally();
        testM5DominoNoClippingAndSideViewAim();

        System.out.println("=== Summary: " + passed + " PASSED, " + failed + " FAILED ===");
        if (failed > 0) {
            System.exit(1);
        }
    }

    private static void testM1Vec3() {
        Vec3 a = new Vec3(1.0, 2.0, 3.0);
        Vec3 b = new Vec3(4.0, -1.0, 2.0);
        double dot = a.dot(b);
        check("M1.Vec3.dot", Math.abs(dot - 8.0) < 1e-9, "dot=" + dot);

        Vec3 c = new Vec3();
        new Vec3(1, 0, 0).cross(new Vec3(0, 1, 0), c);
        check("M1.Vec3.cross", Math.abs(c.z - 1.0) < 1e-9 && Math.abs(c.x) < 1e-9, "cross=" + c);

        Vec3 n = new Vec3(3.0, 4.0, 0.0).normalize();
        check("M1.Vec3.normalize", Math.abs(n.length() - 1.0) < 1e-9 && Math.abs(n.x - 0.6) < 1e-9, "n=" + n);

        Vec3 sum = a.copy().add(b).sub(new Vec3(5.0, 1.0, 5.0));
        check("M1.Vec3.addSub", sum.length() < 1e-9, "diff=" + sum.length());
    }

    private static void testM1Camera() {
        Camera3D cam = new Camera3D();
        cam.setViewport(1000, 700);
        cam.setPreset(0);

        double[] center = new double[3];
        boolean vis1 = cam.project(cam.getTarget(), center);
        double errX = Math.abs(center[0] - 500.0);
        double errY = Math.abs(center[1] - 350.0);
        check("M1.Camera.targetCenter", vis1 && errX < 1.0 && errY < 1.0,
            String.format("sx=%.2f, sy=%.2f", center[0], center[1]));

        double[] plusX = new double[3];
        Vec3 rightPt = new Vec3(cam.getTarget().x + 2.0, cam.getTarget().y, cam.getTarget().z);
        boolean vis2 = cam.project(rightPt, plusX);
        check("M1.Camera.plusXRight", vis2 && plusX[0] > 500.0,
            String.format("plusX sx=%.2f > 500", plusX[0]));
    }

    private static void testM1ProjectileParabola() {
        SphereProjectile ball = new SphereProjectile(0.0, 5.0, 0.0, SphereProjectile.Type.IRON);
        ball.linearDrag = 0.0;
        ball.setVelocity(0.0, 10.0, 10.0);
        ball.markLaunched();

        double h = PhysicsWorld.DT / PhysicsWorld.SUBSTEPS;
        int steps = 60 * PhysicsWorld.SUBSTEPS;
        for (int i = 0; i < steps; i++) {
            ball.update(h, -9.81);
        }
        double expectedY = 5.0 + 10.0 * 1.0 + 0.5 * (-9.81) * 1.0 * 1.0;
        double expectedZ = 10.0;
        double errY = Math.abs(ball.getPos().y - expectedY);
        double errZ = Math.abs(ball.getPos().z - expectedZ);
        check("M1.Projectile.parabola", errY < 0.05 && errZ < 0.05,
            String.format("y=%.4f (exp %.4f), z=%.4f (exp %.4f)", ball.getPos().y, expectedY, ball.getPos().z, expectedZ));
    }

    private static void testM1RubberBounce() {
        SphereProjectile ball = new SphereProjectile(0.0, 3.0, 5.0, SphereProjectile.Type.RUBBER);
        ball.linearDrag = 0.0;
        ball.setVelocity(0.0, 0.0, 0.0);
        ball.markLaunched();

        double h = PhysicsWorld.DT / PhysicsWorld.SUBSTEPS;
        int steps10s = 600 * PhysicsWorld.SUBSTEPS;
        boolean hitGround = false;
        double maxRiseAfterFirstBounce = 0.0;
        boolean bouncePeakCaptured = false;
        double prevVy = 0.0;
        boolean allFinite = true;

        for (int i = 0; i < steps10s; i++) {
            ball.update(h, -9.81);
            if (!ball.isFinite()) {
                allFinite = false;
            }
            if (!hitGround && ball.getVel().y > 0.0) {
                hitGround = true;
            }
            if (hitGround && !bouncePeakCaptured) {
                double rise = ball.getPos().y - ball.radius;
                if (rise > maxRiseAfterFirstBounce) {
                    maxRiseAfterFirstBounce = rise;
                }
                if (prevVy > 0.0 && ball.getVel().y <= 0.0) {
                    bouncePeakCaptured = true;
                }
            }
            prevVy = ball.getVel().y;
        }

        double e = ball.type.restitution;
        double expectedRise = e * e * (3.0 - ball.radius);
        double relErr = Math.abs(maxRiseAfterFirstBounce - expectedRise) / expectedRise;
        check("M1.Rubber.firstBounce", bouncePeakCaptured && relErr <= 0.15,
            String.format("rise=%.4f, expected=%.4f, relErr=%.2f%%", maxRiseAfterFirstBounce, expectedRise, relErr * 100));

        double finalErr = Math.abs(ball.getPos().y - ball.radius);
        check("M1.Rubber.settled10s", allFinite && finalErr < 0.01,
            String.format("y=%.5f, r=%.5f, diff=%.5f", ball.getPos().y, ball.radius, finalErr));
    }

    private static void testM2Slingshot() {
        PhysicsWorld world = new PhysicsWorld();
        Slingshot s = world.slingshot;
        double uRest = s.elasticPotential();
        check("M2.Slingshot.restPotentialZero", Math.abs(uRest) < 1e-9, "U_rest=" + uRest);

        s.beginAim();
        s.aimTo(0.0, 500.0, 30.0, world.gravityY, world.linearDrag);
        double lenL = s.getPouch().distance(Slingshot.FORK_LEFT);
        double lenR = s.getPouch().distance(Slingshot.FORK_RIGHT);
        double expectedU = 0.5 * Slingshot.K_BAND * (Math.pow(Math.max(0.0, lenL - Slingshot.L0), 2)
            + Math.pow(Math.max(0.0, lenR - Slingshot.L0), 2));
        double uMax = s.elasticPotential();
        check("M2.Slingshot.maxPotentialFormula", Math.abs(uMax - expectedU) < 1e-6,
            String.format("U=%.6f, exp=%.6f", uMax, expectedU));

        world.reset();
        s = world.slingshot;
        s.beginAim();
        s.aimTo(0.0, 220.0, 30.0, world.gravityY, world.linearDrag);
        double uAim = s.elasticPotential();
        Vec3 predV0 = s.predictedV0.copy();
        SphereProjectile proj = s.getLoadedProjectile();
        s.release();

        double h = PhysicsWorld.DT / PhysicsWorld.SUBSTEPS;
        int guard = 0;
        while (s.getState() == Slingshot.State.LAUNCHING && guard < 200) {
            s.update(h, world.gravityY, world.currentType, world.entities);
            guard++;
        }
        check("M2.Slingshot.launchState", s.getState() == Slingshot.State.FLYING && proj.launched,
            "state=" + s.getState() + ", substeps=" + guard);

        Vec3 actualV0 = proj.getVel().copy();
        double relDiff = actualV0.distance(predV0) / Math.max(1e-6, predV0.length());
        check("M2.Slingshot.speedAndPredict",
            actualV0.length() > 5.0 && actualV0.z > 0.0 && relDiff < 0.01,
            String.format("actual=%.3f, pred=%.3f, diff=%.3f%%", actualV0.length(), predV0.length(), relDiff * 100));

        double ke = 0.5 * proj.getMass() * actualV0.lengthSq();
        double ratio = ke / uAim;
        check("M2.Slingshot.energyConversion", ratio >= 0.4 && ratio <= 1.0,
            String.format("KE=%.2f J, U=%.2f J, ratio=%.3f", ke, uAim, ratio));

        for (int i = 0; i < 185; i++) {
            world.step();
        }
        check("M2.Slingshot.autoReload3s", s.getState() == Slingshot.State.READY && s.getLoadedProjectile() != null,
            "stateAfter3s=" + s.getState());
    }

    private static void testM3StackedBoxesStable() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        RigidBlock b1 = new RigidBlock(0.0, 0.35, 10.0, 0.35, 0.35, 0.35);
        RigidBlock b2 = new RigidBlock(0.0, 1.05, 10.0, 0.35, 0.35, 0.35);
        RigidBlock b3 = new RigidBlock(0.0, 1.75, 10.0, 0.35, 0.35, 0.35);
        world.entities.add(b1);
        world.entities.add(b2);
        world.entities.add(b3);

        for (int i = 0; i < 180; i++) {
            world.step();
        }
        double d1 = b1.getPos().distance(b1.initPos);
        double d2 = b2.getPos().distance(b2.initPos);
        double d3 = b3.getPos().distance(b3.initPos);
        double maxD = Math.max(d1, Math.max(d2, d3));
        boolean noneKnocked = !b1.knockedDown && !b2.knockedDown && !b3.knockedDown;
        check("M3.StackedBoxes.stable3s", maxD < 0.05 && noneKnocked,
            String.format("maxDisp=%.4f m, knocked=%s", maxD, !noneKnocked));
    }

    private static void testM3MomentumConservation() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        world.gravityY = 0.0;
        world.linearDrag = 0.0;

        SphereProjectile ball = new SphereProjectile(0.0, 3.0, 8.0, SphereProjectile.Type.IRON);
        ball.linearDrag = 0.0;
        ball.setVelocity(0.0, 0.0, 10.0);
        ball.markLaunched();

        RigidBlock box = new RigidBlock(0.0, 3.0, 10.0, 0.4, 0.4, 0.4, 6.0);
        world.entities.add(ball);
        world.entities.add(box);

        double p0 = ball.getMass() * ball.getVel().z + box.getMass() * box.getVel().z;
        for (int i = 0; i < 60; i++) {
            world.step();
            if (box.getVel().z > 0.5) {
                break;
            }
        }
        double p1 = ball.getMass() * ball.getVel().z + box.getMass() * box.getVel().z;
        double relErr = Math.abs(p1 - p0) / Math.max(1e-6, Math.abs(p0));
        check("M3.Collision.momentumZ", box.getVel().z > 0.5 && relErr < 0.01,
            String.format("p0=%.4f, p1=%.4f, err=%.3f%%", p0, p1, relErr * 100));
    }

    private static void testM3Level0Knockdown() {
        PhysicsWorld world = new PhysicsWorld();
        world.loadLevel(0);
        world.slingshot.beginAim();
        world.slingshot.aimTo(0.0, 260.0, 35.0, world.gravityY, world.linearDrag);
        world.slingshot.release();
        for (int i = 0; i < 240; i++) {
            world.step();
        }
        check("M3.Level0.knockdown", world.knockedCount >= 1,
            "knocked=" + world.knockedCount + "/" + world.totalTargets);
    }

    private static void testM3SoftBlockDrop() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        ElasticSoftBlock soft = new ElasticSoftBlock(0.0, 2.0, 10.0);
        world.entities.add(soft);
        for (int i = 0; i < 240; i++) {
            world.step();
        }
        boolean lengthsOk = true;
        double minR = 10.0, maxR = 0.0;
        for (int s = 0; s < ElasticSoftBlock.SPRING_COUNT; s++) {
            int a = soft.sa[s], b = soft.sb[s];
            double dx = soft.px[b] - soft.px[a];
            double dy = soft.py[b] - soft.py[a];
            double dz = soft.pz[b] - soft.pz[a];
            double ratio = Math.sqrt(dx * dx + dy * dy + dz * dz) / soft.rest[s];
            if (ratio < minR) minR = ratio;
            if (ratio > maxR) maxR = ratio;
            if (ratio < 0.7 || ratio > 1.3) {
                lengthsOk = false;
            }
        }
        check("M3.SoftBlock.drop4s", lengthsOk && soft.getPos().y > 0.3,
            String.format("ratio=[%.3f, %.3f], cy=%.3f", minR, maxR, soft.getPos().y));
    }

    private static void testM3SoftImpactAndRecover() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        ElasticSoftBlock soft = new ElasticSoftBlock(0.0, 0.48, 10.0);
        SphereProjectile ball = new SphereProjectile(0.0, 0.6, 8.2, SphereProjectile.Type.IRON);
        ball.setVelocity(0.0, 0.0, 14.0);
        ball.markLaunched();
        world.entities.add(soft);
        world.entities.add(ball);

        double peakStrain = 0.0;
        for (int i = 0; i < 180; i++) {
            world.step();
            double st = soft.maxStrain();
            if (st > peakStrain) {
                peakStrain = st;
            }
        }
        double finalStrain = soft.maxStrain();
        check("M3.SoftBlock.impactAndRecover", peakStrain > 0.05 && finalStrain < 0.03,
            String.format("peakStrain=%.4f, after3s=%.4f", peakStrain, finalStrain));
    }

    private static void testM3HighSpeedWallNoTunnel() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        world.gravityY = 0.0;
        world.linearDrag = 0.0;
        StaticWall wall = new StaticWall(0.0, 1.5, 10.0, 2.0, 1.5, 0.3);
        SphereProjectile ball = new SphereProjectile(0.0, 1.5, 7.0, SphereProjectile.Type.IRON);
        ball.linearDrag = 0.0;
        ball.setVelocity(0.0, 0.0, 25.0);
        ball.markLaunched();
        world.entities.add(wall);
        world.entities.add(ball);

        boolean tunneled = false;
        for (int i = 0; i < 120; i++) {
            world.step();
            if (ball.getPos().z > wall.getPos().z + wall.hz) {
                tunneled = true;
            }
        }
        check("M3.Wall.noTunnel25ms", !tunneled && ball.getPos().z < wall.getPos().z,
            String.format("ballZ=%.3f, wallZ=%.3f", ball.getPos().z, wall.getPos().z));
    }

    private static void testM3AllLevelsStability() {
        boolean allOk = true;
        StringBuilder sb = new StringBuilder();
        for (int lvl = 0; lvl < PhysicsWorld.LEVEL_NAMES.length; lvl++) {
            PhysicsWorld world = new PhysicsWorld();
            world.loadLevel(lvl);
            int initNonProj = countNonProjectiles(world);
            FluidPool3D pool = world.getFluidPool();
            int initFluid = (pool != null) ? pool.particleCount : 0;

            for (int shot = 0; shot < 3; shot++) {
                world.reloadBall();
                world.slingshot.beginAim();
                world.slingshot.aimTo((shot - 1) * 40.0, 260.0, 32.0, world.gravityY, world.linearDrag);
                world.slingshot.release();
                for (int t = 0; t < 400; t++) {
                    world.step();
                    for (int k = 0; k < world.entities.size(); k++) {
                        if (!world.entities.get(k).isFinite()) {
                            allOk = false;
                        }
                    }
                }
            }
            int finalNonProj = countNonProjectiles(world);
            FluidPool3D poolEnd = world.getFluidPool();
            int finalFluid = (poolEnd != null) ? poolEnd.particleCount : 0;
            if (finalNonProj != initNonProj || finalFluid != initFluid) {
                allOk = false;
            }
            sb.append("L").append(lvl).append(":").append(initNonProj).append("->").append(finalNonProj)
              .append("(F").append(finalFluid).append(") ");
        }
        check("M3.AllLevels.stability20s", allOk, sb.toString().trim());
    }

    private static int countNonProjectiles(PhysicsWorld w) {
        int cnt = 0;
        for (int i = 0; i < w.entities.size(); i++) {
            if (!(w.entities.get(i) instanceof SphereProjectile)) {
                cnt++;
            }
        }
        return cnt;
    }

    private static void testM4VictoryMessage() {
        PhysicsWorld world = new PhysicsWorld();
        world.loadLevel(0);
        for (int i = 0; i < world.entities.size(); i++) {
            PhysicalEntity3D e = world.entities.get(i);
            if (e instanceof RigidBlock && !e.isStatic()) {
                ((RigidBlock) e).knockedDown = true;
            }
        }
        world.updateStats();
        check("M4.HUD.victoryMessage",
            world.knockedCount == world.totalTargets && world.message.startsWith("全部击倒！用了 "),
            "msg=" + world.message);
    }

    private static void testM5RearPouchBehindBall() {
        PhysicsWorld world = new PhysicsWorld();
        world.slingshot.beginAim();
        world.slingshot.aimTo(45.0, 240.0, 35.0, world.gravityY, world.linearDrag);

        SphereProjectile ball = world.slingshot.getLoadedProjectile();
        Vec3 launchDir = Slingshot.POUCH_REST.copy().sub(world.slingshot.getPouch()).normalize();
        Vec3 expected = ball.getPos().copy().addScaled(launchDir, -ball.radius);

        Vec3 actual = new Vec3();
        world.slingshot.computeRearPouchCenter(actual);
        double err = actual.distance(expected);
        check("M5.Slingshot.rearPouchBehindBall", err < 1e-6,
            String.format("actual=%s, err=%.8f", actual, err));
    }

    private static void testM5ReboundOscillation() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        world.slingshot.reset();
        world.slingshot.reload(SphereProjectile.Type.IRON, world.entities);
        world.slingshot.beginAim();
        world.slingshot.aimTo(0.0, 286.0, 35.0, world.gravityY, world.linearDrag);
        world.slingshot.release();

        double maxZ = -10.0, minZ = 10.0;
        int crossings = 0;
        double prevZ = 0.0;
        boolean startedFlying = false;
        for (int i = 0; i < 150; i++) { // 2.5 s
            world.step();
            if (world.slingshot.getState() == Slingshot.State.FLYING) {
                double pz = world.slingshot.getPouch().z;
                if (!startedFlying) {
                    startedFlying = true;
                    prevZ = pz;
                } else {
                    if ((prevZ > 0.0 && pz <= 0.0) || (prevZ < 0.0 && pz >= 0.0)) {
                        crossings++;
                    }
                    prevZ = pz;
                }
                if (pz > maxZ) maxZ = pz;
                if (pz < minZ) minZ = pz;
            }
        }
        check("M5.Slingshot.reboundOscillation", maxZ > 0.35 && minZ < -0.20 && crossings >= 4,
            String.format("maxZ=%.3f, minZ=%.3f, crossings=%d", maxZ, minZ, crossings));
    }

    private static void testM5IronBallRange20to24m() {
        double[] elevs = {38.0, 42.0};
        double[] ranges = new double[2];
        boolean ok = true;
        for (int idx = 0; idx < elevs.length; idx++) {
            PhysicsWorld world = new PhysicsWorld();
            world.entities.clear();
            world.slingshot.reset();
            world.slingshot.reload(SphereProjectile.Type.IRON, world.entities);
            SphereProjectile ball = world.slingshot.getLoadedProjectile();
            world.slingshot.beginAim();
            world.slingshot.aimTo(0.0, 320.0, elevs[idx], world.gravityY, world.linearDrag);
            world.slingshot.release();

            double maxZBeforeImpact = 0.0;
            boolean landed = false;
            for (int t = 0; t < 360; t++) {
                world.step();
                if (ball.launched && !landed) {
                    maxZBeforeImpact = ball.getPos().z;
                    if (ball.getPos().y <= ball.radius + 0.01 && ball.getVel().y <= 0.0 && t > 30) {
                        landed = true;
                        break;
                    }
                }
            }
            ranges[idx] = maxZBeforeImpact;
            if (maxZBeforeImpact < 20.0 || maxZBeforeImpact > 24.5) {
                ok = false;
            }
        }
        check("M5.Range.ironBall20to24m", ok,
            String.format("el38=%.2fm, el42=%.2fm", ranges[0], ranges[1]));
    }

    private static void testM5OverhangFallsAndFloatingCalm() {
        // 1. 下层箱体移走后，上层悬空箱必须自然倾倒坠落
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        RigidBlock bot = new RigidBlock(0.0, 0.35, 10.0, 0.35, 0.35, 0.35);
        RigidBlock top = new RigidBlock(0.0, 1.05, 10.0, 0.35, 0.35, 0.35);
        world.entities.add(bot);
        world.entities.add(top);

        for (int t = 0; t < 30; t++) {
            world.step();
        }
        // 将下层箱体向 -X 推走 0.6 m，使 top 质心完全悬空
        bot.translate(-0.6, 0.0, 0.0);
        double maxTilt = 0.0;
        for (int t = 0; t < 120; t++) {
            world.step();
            if (Math.abs(top.tiltAngle) > maxTilt) {
                maxTilt = Math.abs(top.tiltAngle);
            }
        }
        boolean fell = top.getPos().y < 0.6 && top.knockedDown && maxTilt > 0.45;

        // 2. 关卡 3 金字塔与关卡 0 浮箱静置 3s 不误判击倒
        PhysicsWorld w3 = new PhysicsWorld();
        w3.loadLevel(3);
        for (int t = 0; t < 180; t++) {
            w3.step();
        }
        PhysicsWorld w0 = new PhysicsWorld();
        w0.loadLevel(0);
        for (int t = 0; t < 180; t++) {
            w0.step();
        }
        check("M5.Box.overhangFalls", fell && w3.knockedCount == 0 && w0.knockedCount == 0,
            String.format("topY=%.3f knocked=%s, L3Knocked=%d, L0Knocked=%d",
                top.getPos().y, top.knockedDown, w3.knockedCount, w0.knockedCount));
    }

    private static void testM5FluidSpatialHashAndSph() {
        FluidPool3D pool = new FluidPool3D(-2.0, 2.0, 10.0, 14.0, 1.4, 1.65, 2);
        pool.px[0] = 0.0; pool.py[0] = 0.8; pool.pz[0] = 12.0; pool.restY[0] = 0.8;
        pool.px[1] = 0.0; pool.py[1] = 0.8; pool.pz[1] = 12.15; pool.restY[1] = 0.8;
        pool.vx[0] = pool.vy[0] = pool.vz[0] = 0.0;
        pool.vx[1] = pool.vy[1] = pool.vz[1] = 0.0;

        double d0 = Math.abs(pool.pz[1] - pool.pz[0]);
        for (int i = 0; i < 40; i++) {
            pool.update(1.0 / 120.0, -9.81);
        }
        double d1 = Math.sqrt(
            Math.pow(pool.px[1] - pool.px[0], 2)
            + Math.pow(pool.py[1] - pool.py[0], 2)
            + Math.pow(pool.pz[1] - pool.pz[0], 2)
        );
        check("M5.Fluid.spatialHashAndSphRepulsion", d1 > d0 + 0.03,
            String.format("d0=%.3fm -> d1=%.3fm", d0, d1));
    }

    private static void testM5FluidBuoyancy() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        FluidPool3D pool = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 300);
        SphereProjectile iron = new SphereProjectile(-1.5, 1.5, 16.0, SphereProjectile.Type.IRON);
        iron.markLaunched();
        RigidBlock crate = new RigidBlock(0.0, 1.41, 16.0, 0.35, 0.35, 0.35, 4.2);
        crate.floatingTarget = true;
        ElasticSoftBlock soft = new ElasticSoftBlock(1.8, 1.6, 16.0);

        world.entities.add(pool);
        world.entities.add(iron);
        world.entities.add(crate);
        world.entities.add(soft);

        for (int t = 0; t < 240; t++) {
            world.step();
        }
        boolean ok = iron.getPos().y < 0.40
            && crate.getPos().y >= 1.10 && crate.getPos().y <= 1.65
            && soft.getPos().y > 1.30;
        check("M5.Fluid.buoyancyIronSinksWoodFloats", ok,
            String.format("ironY=%.3f, crateY=%.3f, softY=%.3f",
                iron.getPos().y, crate.getPos().y, soft.getPos().y));
    }

    private static void testM5FluidSplashAndRubberSkip() {
        // 1. 铁球高速砸水溅射
        PhysicsWorld w1 = new PhysicsWorld();
        w1.entities.clear();
        FluidPool3D pool1 = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 400);
        SphereProjectile iron = new SphereProjectile(0.0, 2.3, 13.8, SphereProjectile.Type.IRON);
        iron.setVelocity(0.0, -5.5, 11.0);
        iron.markLaunched();
        w1.entities.add(pool1);
        w1.entities.add(iron);

        int maxAir = 0;
        for (int t = 0; t < 90; t++) {
            w1.step();
            if (pool1.airborneCount > maxAir) {
                maxAir = pool1.airborneCount;
            }
        }

        // 2. 橡胶球浅角度掠水打水漂
        PhysicsWorld w2 = new PhysicsWorld();
        w2.entities.clear();
        FluidPool3D pool2 = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 300);
        SphereProjectile rubber = new SphereProjectile(0.0, 1.95, 13.5, SphereProjectile.Type.RUBBER);
        rubber.setVelocity(0.0, -3.5, 13.0);
        rubber.markLaunched();
        w2.entities.add(pool2);
        w2.entities.add(rubber);

        boolean skipped = false;
        boolean sawNeg = false;
        for (int t = 0; t < 60; t++) {
            w2.step();
            if (rubber.getVel().y < -0.5) {
                sawNeg = true;
            }
            if (sawNeg && rubber.getVel().y > 0.8 && rubber.getPos().y > pool2.waterY - 0.1) {
                skipped = true;
                break;
            }
        }
        check("M5.Fluid.ironSplashAndRubberSkip", maxAir >= 5 && skipped,
            String.format("maxAirborne=%d, rubberSkipped=%s", maxAir, skipped));
    }

    private static void testM5FluidPerfUnder4ms() {
        PhysicsWorld world = new PhysicsWorld();
        world.loadLevel(1); // 500 流体粒子 + 浮水金字塔
        // 预热 JIT
        for (int t = 0; t < 30; t++) {
            world.step();
        }
        long t0 = System.nanoTime();
        for (int t = 0; t < 120; t++) {
            world.step();
        }
        double avgMs = (System.nanoTime() - t0) / 1_000_000.0 / 120.0;
        check("M5.Fluid.perfUnder4ms", avgMs < 4.0,
            String.format("avgStep=%.3f ms/tick (500 particles)", avgMs));
    }

    private static void testM5CheckpointRollback() {
        PhysicsWorld world = new PhysicsWorld();
        world.loadLevel(0);
        for (int t = 0; t < 10; t++) {
            world.step();
        }
        int initEntities = world.entities.size();
        int beforeRb = world.rollbackCount;

        // 向软块注入 NaN
        for (int i = 0; i < world.entities.size(); i++) {
            if (world.entities.get(i) instanceof ElasticSoftBlock) {
                ((ElasticSoftBlock) world.entities.get(i)).px[0] = Double.NaN;
                break;
            }
        }
        world.step();
        boolean allFinite = true;
        for (int i = 0; i < world.entities.size(); i++) {
            if (!world.entities.get(i).isFinite()) {
                allFinite = false;
            }
        }
        check("M5.Checkpoint.rollbackOnNaN",
            allFinite && world.rollbackCount == beforeRb + 1 && world.entities.size() == initEntities,
            String.format("rollbacks=%d, finite=%s, entities=%d", world.rollbackCount, allFinite, world.entities.size()));
    }

    private static void testM5FluidNoIntangibleWall() {
        PhysicsWorld world = new PhysicsWorld();
        world.entities.clear();
        FluidPool3D pool = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 400);
        SphereProjectile ball = new SphereProjectile(3.1, 2.2, 16.5, SphereProjectile.Type.IRON);
        ball.setVelocity(7.5, -6.5, 0.0);
        ball.markLaunched();
        world.entities.add(pool);
        world.entities.add(ball);

        double maxPxObserved = pool.maxX;
        for (int t = 0; t < 90; t++) {
            world.step();
            for (int i = 0; i < pool.particleCount; i++) {
                if (pool.px[i] > maxPxObserved) {
                    maxPxObserved = pool.px[i];
                }
            }
        }
        // 运行至 4 秒验证粒子自然回流且总数守恒
        for (int t = 0; t < 200; t++) {
            world.step();
        }
        check("M5.Fluid.noIntangibleWall",
            maxPxObserved > pool.maxX + 0.8 && pool.particleCount == 400 && pool.isFinite(),
            String.format("maxPx=%.3f (poolMax=%.2f), count=%d", maxPxObserved, pool.maxX, pool.particleCount));
    }

    private static void testM5CameraCloseupAndPan() {
        Camera3D cam = new Camera3D();
        cam.setViewport(1000, 700);
        cam.setPreset(3);
        double initZ = cam.getTarget().z;
        for (int i = 0; i < 12; i++) {
            cam.zoom(-1);
        }
        double closeDist = cam.getDist();
        Vec3 beforePan = cam.getTarget().copy();
        cam.pan(80.0, -40.0);
        double panMoved = cam.getTarget().distance(beforePan);
        check("M5.Camera.closeupAndPan",
            initZ >= 14.0 && closeDist >= 2.2 && closeDist <= 2.6 && panMoved > 0.1,
            String.format("preset3Z=%.2f, minDist=%.2f, panMoved=%.3f", initZ, closeDist, panMoved));
    }

    private static void testM5SkyAssetsLoaded() {
        boolean ok = true;
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < SimulationPanel.SKY_NAMES.length; i++) {
            java.awt.image.BufferedImage img = SimulationPanel.getSkyImage(i);
            if (img == null || img.getWidth() < 800) {
                ok = false;
                sb.append("sky").append(i).append("=FAIL ");
            } else {
                sb.append("sky").append(i).append("=").append(img.getWidth()).append("x").append(img.getHeight()).append(" ");
            }
        }
        check("M5.Sky.assetsLoaded", ok, sb.toString().trim());
    }

    private static void testM5SoftNoFloatingRotated() {
        // 1. 第 4 关静置 3 秒，顶部软块稳固且靶阵不误判击倒
        PhysicsWorld w4 = new PhysicsWorld();
        w4.loadLevel(3);
        for (int t = 0; t < 180; t++) {
            w4.step();
        }
        ElasticSoftBlock top4 = null;
        for (int i = 0; i < w4.entities.size(); i++) {
            if (w4.entities.get(i) instanceof ElasticSoftBlock) {
                ElasticSoftBlock sb = (ElasticSoftBlock) w4.entities.get(i);
                if (top4 == null || sb.getPos().y > top4.getPos().y) {
                    top4 = sb;
                }
            }
        }
        boolean stableRest = (top4 != null && top4.getPos().y > 1.25 && w4.knockedCount == 0);

        // 2. 顶部软块绕 Z 轴旋转 45 度置于较宽间距 (x=±0.7) 下方软块之间，绝不能以 AABB 空气角悬空在 y > 1.35
        PhysicsWorld w = new PhysicsWorld();
        w.entities.clear();
        ElasticSoftBlock left = new ElasticSoftBlock(-0.7, 0.48, 10.5);
        ElasticSoftBlock right = new ElasticSoftBlock(0.7, 0.48, 10.5);
        ElasticSoftBlock top = new ElasticSoftBlock(0.0, 1.44, 10.5);
        double ang = Math.PI * 0.25;
        double c = Math.cos(ang), s = Math.sin(ang);
        for (int i = 0; i < ElasticSoftBlock.NODE_COUNT; i++) {
            double rx = top.px[i] - top.getPos().x;
            double ry = top.py[i] - top.getPos().y;
            top.px[i] = top.getPos().x + rx * c - ry * s;
            top.py[i] = top.getPos().y + rx * s + ry * c;
        }
        top.syncCenterPublic();
        w.entities.add(left);
        w.entities.add(right);
        w.entities.add(top);

        for (int t = 0; t < 180; t++) {
            w.step();
        }

        // 3. 验证近景地面多边形裁剪在相机贴近 z=10.5 时仍可正常绘制
        Camera3D cam = new Camera3D();
        cam.setViewport(1000, 700);
        cam.getTarget().set(0.0, 1.0, 10.5);
        cam.orbit(0.0, 0.0);
        for (int k = 0; k < 10; k++) cam.zoom(-1);
        Vec3[] groundQuad = {
            new Vec3(PhysicsWorld.MIN_X, 0.0, PhysicsWorld.MIN_Z),
            new Vec3(PhysicsWorld.MAX_X, 0.0, PhysicsWorld.MIN_Z),
            new Vec3(PhysicsWorld.MAX_X, 0.0, PhysicsWorld.MAX_Z),
            new Vec3(PhysicsWorld.MIN_X, 0.0, PhysicsWorld.MAX_Z)
        };
        int[] gx = new int[8], gy = new int[8];
        int gn = cam.projectClippedQuad(groundQuad, gx, gy);

        check("M5.SoftBlock.noFloatingRotated",
            stableRest && top.getPos().y < 1.15 && gn >= 3,
            String.format("L4RestTopY=%.3f, rotFallTopY=%.3f, clippedGroundVerts=%d",
                top4 != null ? top4.getPos().y : -1.0, top.getPos().y, gn));
    }

    private static void testM5PoolOverhangTiltsNaturally() {
        // Case A: 水池浮箱仅被上方木箱覆盖 1/10 宽度 (dx = 0.684, overlap = 0.076m = 10%)
        PhysicsWorld wA = new PhysicsWorld();
        wA.entities.clear();
        FluidPool3D poolA = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 360);
        RigidBlock botA = new RigidBlock(0.0, 1.26, 16.5, 0.38, 0.35, 0.38, 3.5);
        botA.floatingTarget = true;
        RigidBlock topA = new RigidBlock(0.684, 1.96, 16.5, 0.38, 0.35, 0.38, 3.5);
        topA.floatingTarget = true;
        wA.entities.add(poolA);
        wA.entities.add(botA);
        wA.entities.add(topA);

        double topMaxTilt = 0.0;
        double botMaxTilt = 0.0;
        double topMaxHorizSpd = 0.0;
        for (int t = 0; t < 180; t++) {
            wA.step();
            if (Math.abs(topA.tiltAngle) > topMaxTilt) {
                topMaxTilt = Math.abs(topA.tiltAngle);
            }
            if (Math.abs(botA.tiltAngle) > botMaxTilt) {
                botMaxTilt = Math.abs(botA.tiltAngle);
            }
            if (t < 60) {
                double hs = Math.hypot(topA.getVel().x, topA.getVel().z);
                if (hs > topMaxHorizSpd) {
                    topMaxHorizSpd = hs;
                }
            }
        }
        boolean caseAOk = topMaxTilt > 0.50 && topMaxHorizSpd < 2.8
            && topA.getPos().y < 1.62 && botMaxTilt > 0.04;

        // Case B: 对角边角仅 1/10 面积重叠 (0.24m x 0.24m ≈ 10% of 0.76m x 0.76m)
        PhysicsWorld wB = new PhysicsWorld();
        wB.entities.clear();
        FluidPool3D poolB = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 360);
        RigidBlock botB = new RigidBlock(0.0, 1.26, 16.5, 0.38, 0.35, 0.38, 3.5);
        botB.floatingTarget = true;
        RigidBlock topB = new RigidBlock(0.52, 1.96, 17.02, 0.38, 0.35, 0.38, 3.5);
        topB.floatingTarget = true;
        wB.entities.add(poolB);
        wB.entities.add(botB);
        wB.entities.add(topB);

        double cornerMaxTilt = 0.0;
        double cornerMaxHorizSpd = 0.0;
        for (int t = 0; t < 180; t++) {
            wB.step();
            if (Math.abs(topB.tiltAngle) > cornerMaxTilt) {
                cornerMaxTilt = Math.abs(topB.tiltAngle);
            }
            if (t < 60) {
                double hs = Math.hypot(topB.getVel().x, topB.getVel().z);
                if (hs > cornerMaxHorizSpd) {
                    cornerMaxHorizSpd = hs;
                }
            }
        }
        boolean caseBOk = cornerMaxTilt > 0.45 && cornerMaxHorizSpd < 2.8 && topB.getPos().y < 1.62;

        // Case C: 关卡 2 未受击的 3-2-1 浮水金字塔静置 3 秒必须保持稳定直立
        PhysicsWorld w1 = new PhysicsWorld();
        w1.loadLevel(1);
        double pyramidMaxTilt = 0.0;
        for (int t = 0; t < 180; t++) {
            w1.step();
            for (int i = 0; i < w1.entities.size(); i++) {
                PhysicalEntity3D e = w1.entities.get(i);
                if (e instanceof RigidBlock && !e.isStatic()) {
                    double at = Math.abs(((RigidBlock) e).tiltAngle);
                    if (at > pyramidMaxTilt) {
                        pyramidMaxTilt = at;
                    }
                }
            }
        }
        boolean caseCOk = w1.knockedCount == 0 && pyramidMaxTilt < 0.12;

        check("M5.Box.poolOverhangTiltsNaturally",
            caseAOk && caseBOk && caseCOk,
            String.format("A[tilt=%.2f, hs=%.2f, y=%.2f, botTilt=%.2f] B[tilt=%.2f, hs=%.2f, y=%.2f] C[knocked=%d, maxTilt=%.3f]",
                topMaxTilt, topMaxHorizSpd, topA.getPos().y, botMaxTilt,
                cornerMaxTilt, cornerMaxHorizSpd, topB.getPos().y,
                w1.knockedCount, pyramidMaxTilt));
    }

    private static void testM5DominoNoClippingAndSideViewAim() {
        // Part A: 第 3 关多米诺链式倾倒无穿模验证
        PhysicsWorld w = new PhysicsWorld();
        w.loadLevel(2);
        SphereProjectile ball = new SphereProjectile(0.0, 1.25, 8.2, SphereProjectile.Type.IRON);
        ball.setVelocity(0.0, 0.5, 16.0);
        ball.markLaunched();
        w.entities.add(ball);

        double maxObbPen = 0.0;
        double minY = 10.0;
        boolean allFinite = true;
        double[] overlapBuf = new double[6];

        // 收集前 5 块多米诺骨牌及紧邻石墙
        RigidBlock[] dominoes = new RigidBlock[5];
        int dIdx = 0;
        StaticWall wall = null;
        for (int i = 0; i < w.entities.size(); i++) {
            PhysicalEntity3D e = w.entities.get(i);
            if (e instanceof StaticWall) {
                wall = (StaticWall) e;
            } else if (e instanceof RigidBlock && !((RigidBlock) e).floatingTarget && dIdx < 5) {
                dominoes[dIdx++] = (RigidBlock) e;
            }
        }

        for (int t = 0; t < 240; t++) {
            w.step();
            for (int i = 0; i < dIdx; i++) {
                if (!dominoes[i].isFinite()) {
                    allFinite = false;
                }
                // 长牌以质心为原点，最低点由旋转后三根轴的竖直投影决定。
                double[] shape = new double[15];
                RigidBlock board = dominoes[i];
                board.getWorldObb(shape);
                double lowest = shape[1] - Math.abs(shape[4])*board.hx
                    - Math.abs(shape[7])*board.hy - Math.abs(shape[10])*board.hz;
                minY = Math.min(minY,lowest);
                for (int j = i + 1; j < dIdx; j++) {
                    double pen = PhysicsWorld.computeObbOverlap(dominoes[i], dominoes[j], overlapBuf);
                    if (pen > maxObbPen) {
                        maxObbPen = pen;
                    }
                }
                if (wall != null) {
                    double penW = PhysicsWorld.computeObbOverlap(dominoes[i], wall, overlapBuf);
                    if (penW > maxObbPen) {
                        maxObbPen = penW;
                    }
                }
            }
        }

        int knockedDominoes = 0;
        for (int i = 0; i < dIdx; i++) {
            if (dominoes[i].knockedDown || Math.abs(dominoes[i].tiltAngle) > 0.35) {
                knockedDominoes++;
            }
        }
        boolean partAOk = allFinite && knockedDominoes >= 3 && maxObbPen < 0.10 && minY >= -0.05;

        // Part B: 侧视视角与射手视角相机感知拉弓瞄准
        PhysicsWorld wAim = new PhysicsWorld();
        Camera3D cam = new Camera3D();
        cam.setViewport(1000, 700);
        cam.setPreset(1); // 侧视视角

        wAim.slingshot.beginAim();
        wAim.slingshot.aimWithCamera(-220.0, 110.0, cam, 30.0, wAim.gravityY, wAim.linearDrag);
        Vec3 vSideArc = wAim.slingshot.predictedV0.copy();

        wAim.slingshot.aimWithCamera(-240.0, 0.0, cam, 30.0, wAim.gravityY, wAim.linearDrag);
        Vec3 vSideFlat = wAim.slingshot.predictedV0.copy();

        cam.setPreset(0); // 射手视角
        wAim.slingshot.aimWithCamera(0.0, 220.0, cam, 30.0, wAim.gravityY, wAim.linearDrag);
        Vec3 vShooter = wAim.slingshot.predictedV0.copy();

        boolean partBOk = vSideArc.z > 10.0 && Math.abs(vSideArc.x) < 0.5 && vSideArc.y > 3.0
            && vSideFlat.z > 12.0 && Math.abs(vSideFlat.x) < 0.5
            && vShooter.z > 8.0 && Math.abs(vShooter.x) < 0.5;

        check("M5.Domino.noClipAndSideViewAim",
            partAOk && partBOk,
            String.format("knocked=%d/5, maxObbPen=%.4fm, minY=%.3f, vSide=(%.1f,%.1f,%.1f), vFlatZ=%.1f, vShooterZ=%.1f",
                knockedDominoes, maxObbPen, minY, vSideArc.x, vSideArc.y, vSideArc.z, vSideFlat.z, vShooter.z));
    }
}
