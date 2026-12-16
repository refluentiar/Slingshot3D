package com.slingshot3d;

import java.awt.*;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.Locale;
import javax.swing.*;

/** 使用真实 Swing 窗口的 FPS 计数器。窗口置于屏幕外，不占据前台。需图形桌面。 */
public final class WindowRate {
    private static SimulationPanel canvas(Container root) {
        for(Component c:root.getComponents()) {
            if (c instanceof SimulationPanel p) return p;
            if (c instanceof Container child) {
                SimulationPanel p=canvas(child);
                if (p!=null) return p;
            }
        }
        return null;
    }
    public static void main(String[] args) throws Exception {
        if(GraphicsEnvironment.isHeadless()) throw new IllegalStateException("WindowRate needs a desktop");
        MainFrame[] frame=new MainFrame[1];
        SimulationPanel[] panel=new SimulationPanel[1];
        Path file=Path.of(args.length==0 ? "window-local.csv" : args[0]);
        try (PrintWriter out=new PrintWriter(Files.newBufferedWriter(file,StandardCharsets.UTF_8))) {
            SwingUtilities.invokeAndWait(()->{
                MainFrame f=frame[0]=new MainFrame();
                f.setAutoRequestFocus(false);
                f.setFocusableWindowState(false);
                f.setLocation(-24000,-24000);
                f.setVisible(true);
                panel[0]=canvas(f);
            });
            out.println("level,sample,canvas_width,canvas_height,simulation_s,fps,rollbacks");
            for(int level=2;level<=4;level++) {
                int l=level;
                SimulationPanel p=panel[0];
                SwingUtilities.invokeAndWait(()->{
                    if(l==3) p.demonstrateDominoes();
                    else {
                        p.switchScene(l-1);
                        p.selectView(3);
                        int angle=l==2?24:30;
                        p.setElevationDeg(angle);
                        PhysicsWorld w=p.world;
                        w.slingshot.beginAim();
                        w.slingshot.aimTo(0,l==2?250:200,angle,w.gravityY,w.linearDrag);
                        w.slingshot.release();
                    }
                });
                Thread.sleep(1100);
                for (int i=1;i<=8;i++) {
                    int k=i;
                    Thread.sleep(600);
                    SwingUtilities.invokeAndWait(()->{
                        if(!p.isShowing() || p.getFps()<=0 || p.world.rollbackCount!=0)
                            throw new IllegalStateException("No valid frame sample");
                        out.printf(Locale.ROOT,"%d,%d,%d,%d,%.6f,%d,%d%n",l,k,p.getWidth(),p.getHeight(),
                            p.world.simTime,p.getFps(),p.world.rollbackCount);
                    });
                }
            }
            if(out.checkError()) throw new IOException(file.toString());
        } finally {
            SwingUtilities.invokeAndWait(()->{if(frame[0]!=null) frame[0].dispose();});
        }
    }
}
