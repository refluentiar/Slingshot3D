package com.slingshot3d;

import java.awt.*;
import java.awt.image.BufferedImage;
import java.io.*;
import javax.imageio.ImageIO;
import javax.swing.*;

/** 不创建 JFrame，直接让 Swing 布局、绘制与桌面窗口相同的两个面板。 */
public final class Preview {
    private static void layout(Container c) {
        c.doLayout();
        for (Component child : c.getComponents()) if (child instanceof Container) layout((Container)child);
    }

    public static void main(String[] args) throws Exception {
        File target = new File(args.length == 0 ? "docs/screenshots" : args[0]);
        target.mkdirs();
        SwingUtilities.invokeAndWait(() -> {
            PhysicsWorld w = new PhysicsWorld();
            SimulationPanel canvas = new SimulationPanel(w, new Camera3D());
            ControlPanel controls = new ControlPanel(w, canvas);
            JPanel page = new JPanel(new BorderLayout());
            page.add(canvas, BorderLayout.CENTER);
            JScrollPane scroller = new JScrollPane(controls);
            scroller.setHorizontalScrollBarPolicy(JScrollPane.HORIZONTAL_SCROLLBAR_NEVER);
            scroller.setPreferredSize(new Dimension(328, 760));
            scroller.setBorder(null);
            page.add(scroller, BorderLayout.EAST);
            try {
                page.setSize(1260, 766);
                for (int i = 0; i < 60; i++) w.step();
                capture(page, controls, new File(target, "overview.png"));
                canvas.switchScene(1);
                canvas.selectView(3);
                canvas.setSkyTheme(1);
                canvas.setElevationDeg(24);
                for (int i = 0; i < 60; i++) w.step();
                w.slingshot.aimTo(0,250,24,w.gravityY,w.linearDrag);
                w.slingshot.release();
                int splash = 0;
                for (int i = 0; i < 155; i++) {
                    w.step();
                    if (w.getFluidPool().activeSprayCount > 10 && ++splash == 12) break;
                }
                w.paused = true;
                capture(page, controls, new File(target,"pool.png"));
                w.paused = false;
                canvas.switchScene(1);
                canvas.selectView(3);
                for (int i=0;i<4;i++) w.spawnSoft(0,15.4);
                for (int i=0;i<250;i++) w.step();
                w.paused=true;
                capture(page, controls, new File(target,"water-soft.png"));
                w.paused=false;
                canvas.switchScene(2);
                canvas.selectView(3);
                capture(page, controls, new File(target,"domino.png"));
                canvas.demonstrateDominoes();
                for (int i=0; i<120; i++) w.step();
                w.paused=true;
                capture(page, controls, new File(target,"chain.png"));
                w.paused = false;
                for (int i=120; i<240; i++) w.step();
                w.paused=true;
                capture(page, controls, new File(target,"settled.png"));
                w.paused=false;
                canvas.switchScene(3);
                canvas.selectView(3);
                for (int i=0;i<90;i++) w.step();
                capture(page, controls, new File(target,"wall.png"));
                w.slingshot.beginAim();
                w.slingshot.aimTo(0,200,30,w.gravityY,w.linearDrag);
                w.slingshot.release();
                for (int i=0;i<94;i++) w.step();
                w.paused=true;
                capture(page, controls, new File(target,"wall-hit.png"));
                canvas.switchScene(-1);
                canvas.setSkyTheme(0);
                for (int i = 0; i < 86; i++) w.step();
                w.paused = true;
                capture(page, controls, new File(target,"drop.png"));
                w.paused = false;
                while (!w.experiment.finished()) w.step();
                capture(page, controls, new File(target,"result.png"));
                System.out.println("Full panel preferred size " + controls.getPreferredSize());
                page.setSize(950, 570);
                capture(page, controls, new File(target,"small.png"));
                System.out.println("Small panel preferred size " + controls.getPreferredSize());
            } catch (IOException e) {
                throw new UncheckedIOException(e);
            } finally { controls.stopTimers(); }
        });
    }

    private static void capture(JPanel page, ControlPanel controls, File output) throws IOException {
        controls.sync();
        layout(page);
        layout(page);
        System.out.println(output + "  " + controls.getSize() + " min=" + controls.getPreferredSize());
        BufferedImage image = new BufferedImage(page.getWidth(), page.getHeight(), BufferedImage.TYPE_INT_RGB);
        Graphics2D g = image.createGraphics();
        page.printAll(g);
        g.dispose();
        ImageIO.write(image, "png", output);
    }
}

