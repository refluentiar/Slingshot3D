package com.slingshot3d;

import java.awt.*;
import java.awt.image.BufferedImage;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.Locale;
import javax.swing.*;

/** 同步离屏测试。普通运行没有接触计时开销。以一物理步加一次全界面绘制为一帧。 */
public final class FrameBenchmark {
    private static final int WIDTH=1260, HEIGHT=766, STEPS=180, ROUNDS=3;
    private static final class MeasuredWorld extends PhysicsWorld {
        long contacts;
        @Override void solveSubstepContacts(boolean boards, FluidPool3D pool) {
            long begin=System.nanoTime();
            super.solveSubstepContacts(boards,pool);
            contacts+=System.nanoTime()-begin;
        }
    }

    private static void layout(Container c) {
        c.doLayout();
        for (Component child:c.getComponents()) if(child instanceof Container pane) layout(pane);
    }

    private static void measure(PrintWriter out, int scene, int round) {
        MeasuredWorld w=new MeasuredWorld();
        SimulationPanel panel=new SimulationPanel(w,new Camera3D());
        ControlPanel control=new ControlPanel(w,panel);
        JScrollPane rail=new JScrollPane(control);
        rail.setPreferredSize(new Dimension(328,HEIGHT));
        rail.setHorizontalScrollBarPolicy(JScrollPane.HORIZONTAL_SCROLLBAR_NEVER);
        JPanel root=new JPanel(new BorderLayout());
        root.add(panel,BorderLayout.CENTER);
        root.add(rail,BorderLayout.EAST);
        root.setSize(WIDTH,HEIGHT);
        BufferedImage image=new BufferedImage(WIDTH,HEIGHT,BufferedImage.TYPE_INT_RGB);
        Graphics2D g=image.createGraphics();
        StringBuilder rows=new StringBuilder();
        try {
            control.stopTimers();
            if (scene==3) panel.demonstrateDominoes();
            else {
                panel.switchScene(scene-1);
                panel.selectView(3);
                int pull=scene==2 ? 250 : 200;
                int angle=scene==2 ? 24 : 30;
                panel.setElevationDeg(angle);
                w.slingshot.beginAim();
                w.slingshot.aimTo(0,pull,angle,w.gravityY,w.linearDrag);
                w.slingshot.release();
            }
            control.sync();
            layout(root);
            layout(root);
            root.paint(g);
            long first=w.completedSteps;
            for (int i=1;i<=STEPS;i++) {
                w.contacts=0;
                long a=System.nanoTime();
                w.step();
                long b=System.nanoTime();
                panel.updateFollow();
                if (i%12==0) control.sync();
                root.paint(g);
                long c=System.nanoTime();
                if (w.rollbackCount!=0 || w.completedSteps!=first+i || w.contacts>b-a)
                    throw new AssertionError("Invalid sample in scene "+scene);
                rows.append(scene).append(',').append(round).append(',').append(i).append(',')
                    .append(w.contacts).append(',').append(b-a).append(',').append(c-b)
                    .append(',').append(c-a).append(',').append(w.contactCount).append('\n');
            }
            if (round>0) out.print(rows);
        } finally { g.dispose(); control.stopTimers(); }
    }

    public static void main(String[] args) throws Exception {
        Locale.setDefault(Locale.ROOT);
        Path file=Path.of(args.length==0 ? "frames-local.csv" : args[0]);
        try (PrintWriter out=new PrintWriter(Files.newBufferedWriter(file,StandardCharsets.UTF_8))) {
            out.println("level,round,frame,contacts_ns,physics_ns,view_ns,frame_ns,contact_count");
            for(int r=0;r<=ROUNDS;r++) for(int scene=2;scene<=4;scene++) {
                int level=scene, round=r;
                SwingUtilities.invokeAndWait(()->measure(out,level,round));
                System.out.println("scene "+scene+" round "+r+" finished");
            }
            if(out.checkError()) throw new IOException(file.toString());
        }
    }
}
