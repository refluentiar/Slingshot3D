package com.slingshot3d;

import javax.imageio.ImageIO;
import javax.swing.SwingUtilities;
import java.awt.Graphics2D;
import java.awt.image.BufferedImage;
import java.io.File;

/**
 * 程序入口，支持正常 Swing 窗口启动与无窗口 --snapshot 渲染截图模式。
 */
public class Main {
    public static void main(String[] args) throws Exception {
        if (args.length >= 1 && "--snapshot".equals(args[0])) {
            String outPath = (args.length >= 2) ? args[1] : "snapshot.png";
            int level = (args.length >= 3) ? Integer.parseInt(args[2]) : 0;
            int view = (args.length >= 4) ? Integer.parseInt(args[3]) : 0;
            String mode = (args.length >= 5) ? args[4] : "idle";
            int skyIdx = (args.length >= 6) ? Integer.parseInt(args[5]) : 0;
            renderSnapshot(outPath, level, view, mode, skyIdx);
            return;
        }

        SwingUtilities.invokeLater(new Runnable() {
            @Override
            public void run() {
                MainFrame frame = new MainFrame();
                frame.setVisible(true);
            }
        });
    }

    private static void renderSnapshot(String outPath, int level, int view, String mode, int skyIdx) throws Exception {
        PhysicsWorld world = new PhysicsWorld();
        world.loadLevel(level);
        Camera3D cam = new Camera3D();
        cam.setSceneView(world.levelIndex,view);
        SimulationPanel panel = new SimulationPanel(world, cam);
        panel.setSkyTheme(skyIdx);
        panel.setSize(1000, 700);
        cam.setViewport(1000, 700);
        cam.updateBasis();

        if ("drop".equalsIgnoreCase(mode)) {
            panel.switchScene(-1);
            for (int i = 0; i < 86; i++) world.step();
            world.paused = true;
        } else if ("overhang".equalsIgnoreCase(mode)) {
            world.entities.clear();
            FluidPool3D pool = new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 500);
            RigidBlock bot = new RigidBlock(-0.3, 1.26, 16.5, 0.38, 0.35, 0.38, 3.5);
            bot.floatingTarget = true;
            RigidBlock top = new RigidBlock(0.384, 1.96, 16.5, 0.38, 0.35, 0.38, 3.5);
            top.floatingTarget = true;
            world.entities.add(pool);
            world.entities.add(bot);
            world.entities.add(top);
            world.slingshot.reload(world.currentType, world.entities);
            cam.setPreset(3);
            cam.getTarget().set(0.05, 1.55, 16.5);
            for (int k = 0; k < 5; k++) {
                cam.zoom(-1);
            }
            cam.updateBasis();
            for (int i = 0; i < 20; i++) {
                world.step();
            }
        } else if ("domino".equalsIgnoreCase(mode)) {
            panel.demonstrateDominoes();
            for (int i=0; i<120; i++) world.step();
            world.paused=true;
        } else if ("sideaim".equalsIgnoreCase(mode)) {
            world.loadLevel(2);
            cam.setPreset(1);
            cam.updateBasis();
            for (int i = 0; i < 30; i++) {
                world.step();
            }
            world.slingshot.beginAim();
            world.slingshot.aimWithCamera(-220.0, 110.0, cam, 30.0, world.gravityY, world.linearDrag);
        } else {
            for (int i = 0; i < 60; i++) {
                world.step();
            }
        }
        if ("aim".equalsIgnoreCase(mode)) {
            panel.setElevationDeg(35);
            world.slingshot.beginAim();
            world.slingshot.aimTo(0.0, 286.0, 35.0, world.gravityY, world.linearDrag);
        } else if ("rebound".equalsIgnoreCase(mode)) {
            world.slingshot.beginAim();
            world.slingshot.aimTo(0.0, 286.0, 35.0, world.gravityY, world.linearDrag);
            world.slingshot.release();
            for (int i = 0; i < 18; i++) {
                world.step();
            }
        } else if ("slack".equalsIgnoreCase(mode)) {
            world.slingshot.beginAim();
            world.slingshot.aimTo(0.0, 286.0, 35.0, world.gravityY, world.linearDrag);
            world.slingshot.release();
            for (int i = 0; i < 140; i++) {
                world.step();
            }
        } else if ("flight".equalsIgnoreCase(mode)) {
            world.slingshot.beginAim();
            world.slingshot.aimTo(0.0, 286.0, 38.0, world.gravityY, world.linearDrag);
            world.slingshot.release();
            for (int i = 0; i < 50; i++) {
                world.step();
            }
        } else if ("splash".equalsIgnoreCase(mode)) {
            world.slingshot.beginAim();
            world.slingshot.aimTo(0.0, 250.0, 24.0, world.gravityY, world.linearDrag);
            world.slingshot.release();
            for (int i = 0; i < 118; i++) {
                world.step();
            }
        }

        BufferedImage img = new BufferedImage(1000, 700, BufferedImage.TYPE_INT_ARGB);
        Graphics2D g2 = img.createGraphics();
        panel.paint(g2);
        g2.dispose();

        File outFile = new File(outPath);
        File parent = outFile.getParentFile();
        if (parent != null && !parent.exists()) {
            parent.mkdirs();
        }
        ImageIO.write(img, "png", outFile);
        System.out.println("Snapshot written: " + outFile.getAbsolutePath());
    }
}
