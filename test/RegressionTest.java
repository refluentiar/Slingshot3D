package com.slingshot3d;

import javax.swing.*;
import java.awt.*;
import java.awt.event.MouseEvent;
import java.awt.image.BufferedImage;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.Locale;

/** 模型回归、采样验证和 Swing 无窗口交互测试。 */
public final class RegressionTest {
    private static int passed;
    private static void check(String name, boolean ok) {
        if (!ok) throw new AssertionError(name);
        System.out.println("[PASS] " + name);
        passed++;
    }

    public static void main(String[] args) throws Exception {
        densityTest();
        checkpoints();
        inputAndLimits();
        DominoTest.run(RegressionTest::check);
        SoftContactTest.run(RegressionTest::check);
        dropTest(args.length == 0 ? null : args[0]);
        SwingUtilities.invokeAndWait(RegressionTest::uiTest);
        System.out.println("Regression: " + passed + " PASSED, 0 FAILED");
    }

    private static void densityTest() {
        SpatialHashGrid3D grid = new SpatialHashGrid3D(1, 2);
        grid.insert(0, -0.1, 0, 0);
        grid.insert(1, 4095.1, 0, 0);
        check("Hash.collisionAndNegativeCoordinates", SpatialHashGrid3D.hash(-1, 0, 0) ==
            SpatialHashGrid3D.hash(4095, 0, 0) && !grid.inCell(1, -1, 0, 0) && grid.inCell(0, -1, 0, 0));

        // 负坐标、同坐标、格子边界、密集区域与越过多个哈希冲突桶的粒子。
        FluidPool3D p = new FluidPool3D(-4.5, 4.5, 13, 20, 1.4, 1.65, 500);
        for (int i = 0; i < 90; i++) {
            p.px[i] = -0.15 + (i % 7) * 0.04;
            p.py[i] = 0.32 + i % 3 * 0.035;
            p.pz[i] = 15.9 + i % 5 * 0.04;
        }
        p.px[1] = p.px[0]; p.py[1] = p.py[0]; p.pz[1] = p.pz[0];
        double[] reference = new double[p.particleCount];
        double h = FluidPool3D.H_SPH;
        double norm = FluidPool3D.PARTICLE_MASS * 315 / (64 * Math.PI * Math.pow(h, 9));
        for (int i = 0; i < p.particleCount; i++) {
            for (int j = 0; j < p.particleCount; j++) {
                double x = p.px[i] - p.px[j], y = p.py[i] - p.py[j], z = p.pz[i] - p.pz[j];
                double d = Math.max(0, h*h - x*x - y*y - z*z);
                reference[i] += norm * d * d * d;
            }
        }
        p.update(1.0 / 120, -9.81);
        double err = 0;
        boolean aligned = true;
        for (int i = 0; i < p.particleCount; i++) {
            err = Math.max(err, Math.abs(p.lastDensity(i) - reference[i]));
            aligned &= p.grid.inCell(i, p.grid.cell(p.px[i]), p.grid.cell(p.py[i]), p.grid.cell(p.pz[i]));
        }
        check("SPH.bruteForceDensity maxError=" + err, err < 1e-9);
        check("SPH.gridAfterIntegration", aligned);
    }

    private static void checkpoints() {
        PhysicsWorld w = new PhysicsWorld();
        for (int i = 0; i < 9; i++) w.spawnSoft(i - 4, 5);
        ElasticSoftBlock first = (ElasticSoftBlock) w.entities.get(3);
        double before = first.px[0];
        w.checkpoint.capture(w);
        first.px[0] = Double.NaN;
        w.getFluidPool().outsideTimer[1] = 42;
        w.step();
        check("Rollback.softGrowth", w.rollbackCount == 1 && first.px[0] == before && first.isFinite());
        check("Rollback.fluidTimer", w.getFluidPool().outsideTimer[1] == 0);
        w.loadLevel(3);
        int size = w.entities.size();
        ((RigidBlock) w.entities.get(4)).tiltAngle = Double.NaN;
        w.step();
        check("Rollback.newSceneFirstTick", w.entities.size() == size && w.rollbackCount == 1 &&
            w.getFluidPool() == null && w.entities.get(4).isFinite() && w.simTime == 0);
    }

    private static void inputAndLimits() {
        PhysicsWorld w = new PhysicsWorld();
        w.slingshot.aimTo(0, 210, 30, w.gravityY, w.linearDrag);
        double speed = w.slingshot.predictedV0.length();
        w.setProjectileType(SphereProjectile.Type.RUBBER);
        check("Aim.typeRefresh", w.slingshot.predictedV0.length() > speed);
        double y = w.slingshot.predY[10];
        w.setGravity(15);
        check("Aim.gravityRefresh", w.slingshot.predY[10] < y);
        while (w.entities.size() < PhysicsWorld.MAX_ENTITIES) w.spawnBlock(-8, 9);
        check("Spawn.atLimit", !w.spawnSoft(0, 6) && w.entities.size() == 80);
        w.slingshot.release();
        for (int i = 0; i < 115; i++) w.slingshot.update(1.0 / 240, w.gravityY, w.currentType, w.entities);
        w.reloadBall();
        check("Reload.atLimit", w.entities.size() == 80 && w.entities.contains(w.slingshot.getLoadedProjectile()));
        w.reset();
        check("Reset.clearsCounters", w.rollbackCount == 0 && w.lastStepMs == 0 && w.message.isEmpty());
    }

    private static void dropTest(String csvFile) throws Exception {
        PhysicsWorld w = new PhysicsWorld();
        for (double gravity : new double[]{9.81, 1, 20}) {
            w.setGravity(gravity);
            w.startExperiment();
            DropExperiment ex = w.experiment;
            for (int i = 0; i < 600 && !w.paused; i++) w.step();
            check("Drop.complete g=" + gravity, ex.finished() && w.paused &&
                Math.abs(w.simTime - ex.durationSeconds) < 1e-8 && w.rollbackCount == 0);
            check("Drop.equalTime g=" + gravity, ex.iron.impactIndex() == ex.rubber.impactIndex()
                && Math.abs(ex.iron.impactIndex()*PhysicsWorld.DT - Math.sqrt(6 / gravity)) < 0.02);
            check("Drop.peakError g=" + gravity, Math.abs(ex.iron.measured()/ex.iron.expected - 1) < 0.045
                && Math.abs(ex.rubber.measured()/ex.rubber.expected - 1) < 0.02);
            System.out.printf(Locale.ROOT, "g=%.2f impact=%.6f s iron=%.8f m rubber=%.8f m%n",
                gravity, ex.iron.impactIndex() * PhysicsWorld.DT, ex.iron.measured(), ex.rubber.measured());
            if (gravity == 9.81) {
                String csv = ex.csv();
                String[] rows = csv.split("\r\n");
                check("Drop.csv", rows.length == 242 && rows[1].startsWith("0.000000,9.81,3.00000000,3.00000000,")
                    && rows[241].startsWith("4.000000,") && rows[241].split(",").length == 8);
                if (csvFile != null) Files.write(Paths.get(csvFile), csv.getBytes(StandardCharsets.UTF_8));
                w.startExperiment();
                for (int i = 0; i < 240; i++) w.step();
                check("Drop.repeatability", csv.equals(w.experiment.csv()));
            }
        }
        w.setGravity(9.81);
        check("Drop.changedGravity", w.paused && w.experiment.ticks() == 0 && w.simTime == 0);
        w.reloadBall();
        check("Drop.isolateEntities", !w.spawnRandom(0) && !w.spawnRandom(1) && w.entities.size() == 2);
        w.loadLevel(0);
        check("Drop.restoreScene", w.experiment == null && !w.paused && w.slingshot.getLoadedProjectile() != null
            && w.linearDrag == 0.02 && w.fluidParticleCount == 360);
    }

    private static JButton find(Container panel, String prefix) {
        for (Component c : panel.getComponents()) {
            if (c instanceof JButton && ((JButton)c).getText().startsWith(prefix)) return (JButton)c;
            if (c instanceof Container) {
                JButton b = find((Container)c, prefix);
                if (b != null) return b;
            }
        }
        return null;
    }

    private static void uiTest() {
        PhysicsWorld w = new PhysicsWorld();
        SimulationPanel sim = new SimulationPanel(w, new Camera3D());
        ControlPanel panel = new ControlPanel(w, sim);
        try {
            sim.setSize(800, 600);
            Graphics2D g = new BufferedImage(800, 600, BufferedImage.TYPE_INT_RGB).createGraphics();
            sim.paint(g);
            double[] p = new double[3];
            sim.camera.project(w.slingshot.getPouch(), p);
            int x = (int)p[0], y = (int)p[1];
            sim.dispatchEvent(new MouseEvent(sim, MouseEvent.MOUSE_PRESSED, 1, 0, x, y, 1, false, MouseEvent.BUTTON1));
            sim.dispatchEvent(new MouseEvent(sim, MouseEvent.MOUSE_DRAGGED, 2, MouseEvent.BUTTON1_DOWN_MASK, x, y+160, 0, false));
            check("Swing.aim", w.slingshot.getState()==Slingshot.State.AIMING && w.slingshot.predictedV0.length()>0);
            sim.getActionMap().get("cancel").actionPerformed(null);
            sim.dispatchEvent(new MouseEvent(sim, MouseEvent.MOUSE_RELEASED, 3, 0, x, y+160, 1, false, MouseEvent.BUTTON1));
            check("Swing.cancelDrag", w.slingshot.getState()==Slingshot.State.READY && w.entities.size()==14);
            find(panel, "双球实验").doClick(0);
            sim.getActionMap().get("singleStep").actionPerformed(null);
            check("Swing.labStep", w.paused && w.experiment.ticks()==1);
            sim.paint(g);
            sim.getActionMap().get("experiment").actionPerformed(null);
            find(panel, "2 飞溅水池").doClick(0);
            check("Swing.scene", w.experiment==null && w.levelIndex==1 && w.fluidParticleCount==500);
            int n = w.softCount;
            find(panel, "随机软块").doClick(0);
            check("Swing.addSoft", w.softCount==n+1);
            find(panel, "重置当前关卡").doClick(0);
            check("Swing.reset", w.softCount==n);
            JButton third=find(panel, "3 多米诺塔");
            third.doClick(0);
            check("Swing.firstStyle",third.getClass()==JButton.class &&
                third.getBackground().equals(new Color(185,220,250)) && panel.getBackground().getRed()>180);
            find(panel, "4 骨牌特写").doClick(0);
            check("Swing.dominoCamera",sim.camera.getPresetIndex()==3 && sim.camera.getTarget().z==12);
            w.setGravity(4);
            w.paused=true;
            w.setProjectileType(SphereProjectile.Type.RUBBER);
            find(panel, "重置并演示").doClick(0);
            for (int i=0;i<220;i++) w.step();
            check("Swing.dominoDemo",!w.paused && w.gravityY==-9.81 && w.slingshot.getShots()==1
                && w.currentType==SphereProjectile.Type.IRON && w.knockedCount==5);
            find(panel,"重置当前关卡").doClick(0);
            check("Swing.dominoReset",w.knockedCount==0 && w.slingshot.getShots()==0 && w.simTime==0);
            // 走一次真实的鼠标事件路径，小窗口的有效拖动距离会被等比放大。
            sim.paint(g);
            sim.camera.project(w.slingshot.getPouch(),p);
            x=(int)p[0];
            y=(int)p[1];
            int dy=(int)Math.round(200/Math.max(1,300.0/Math.max(120,sim.getHeight()-y-16)));
            sim.dispatchEvent(new MouseEvent(sim,MouseEvent.MOUSE_PRESSED,5,0,x,y,1,false,MouseEvent.BUTTON1));
            sim.dispatchEvent(new MouseEvent(sim,MouseEvent.MOUSE_DRAGGED,6,MouseEvent.BUTTON1_DOWN_MASK,x,y+dy,0,false));
            sim.dispatchEvent(new MouseEvent(sim,MouseEvent.MOUSE_RELEASED,7,0,x,y+dy,1,false,MouseEvent.BUTTON1));
            for (int i=0;i<260;i++) w.step();
            check("Swing.dominoMouseRelease",w.slingshot.getShots()==1 && w.knockedCount==5 && w.rollbackCount==0);
            find(panel,"4 软墙攻防").doClick(0);
            JButton wall=find(panel,"4 软墙特写");
            check("Swing.noPhantomPool",wall!=null && find(panel,"4 水池特写")==null && w.getFluidPool()==null);
            wall.doClick(0);
            check("Swing.wallView",sim.camera.getPresetName().equals("软墙特写") &&
                Math.abs(sim.camera.getTarget().z-10.5)<0.5);
            sim.selectView(0);
            sim.getActionMap().get("view3").actionPerformed(null);
            check("Swing.wallKey",sim.camera.getPresetName().equals("软墙特写"));
            w.playback.select(PlaybackClock.Rate.FAST);
            sim.getActionMap().get("toggleSlowMo").actionPerformed(null);
            check("Swing.slowToggle",w.playback.rate()==PlaybackClock.Rate.SLOW);
            sim.getActionMap().get("toggleSlowMo").actionPerformed(null);
            check("Swing.restoreRate",w.playback.rate()==PlaybackClock.Rate.FAST);
            sim.getActionMap().get("toggleSlowMo").actionPerformed(null);
            find(panel,"2 飞溅水池").doClick(0);
            find(panel,"4 水池特写").doClick(0);
            check("Swing.poolRestored",sim.camera.getPresetName().equals("水池特写") &&
                w.playback.rate()==PlaybackClock.Rate.FAST && w.getFluidPool()!=null);
            g.dispose();
        } finally {
            panel.stopTimers();
        }
    }
}

