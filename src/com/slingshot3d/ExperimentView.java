package com.slingshot3d;

import java.awt.*;
import java.awt.geom.Path2D;
import java.util.Locale;

/** 实验视图只负责投影标注和读数，所有采样值来自 DropExperiment。 */
final class ExperimentView {
    private static final Color IRON = new Color(119, 207, 255);
    private static final Color RUBBER = new Color(255, 153, 99);
    private static final Color LIGHT = new Color(227, 237, 245);
    private static final Color MUTED = new Color(157, 182, 203);
    private static final Font FONT = ControlPanel.font(12, false);
    private static final Font TITLE = ControlPanel.font(14, true);

    private ExperimentView() {}

    static int chartHeight(int h) { return Math.max(146, Math.min(202, h / 4)); }

    static void paint(Graphics2D g, DropExperiment exp, Camera3D cam, int w, int h) {
        int top = h - chartHeight(h);
        label(g, cam, exp.iron, IRON, "铁球", exp.ticks());
        label(g, cam, exp.rubber, RUBBER, "橡胶球", exp.ticks());
        g.setColor(new Color(15, 28, 43));
        g.fillRect(0, top, w, h - top);
        g.setColor(new Color(48, 71, 91));
        g.fillRect(0, top, w, 1);
        g.setFont(TITLE);
        g.setColor(LIGHT);
        g.drawString("球底离地高度  /  m", 22, top + 26);
        g.setFont(FONT);
        legend(g, w - 198, top + 22, IRON, "铁球");
        legend(g, w - 117, top + 22, RUBBER, "橡胶球");
        int x0 = 43, x1 = w - 36, y0 = h - 30, y1 = top + 43;
        for (int i = 0; i <= 3; i++) {
            int y = y0 - (y0 - y1) * i / 3;
            g.setColor(new Color(48, 69, 89));
            g.drawLine(x0, y, x1, y);
            g.setColor(MUTED);
            g.drawString(Integer.toString(i), 22, y + 4);
        }
        for (int i = 0; i <= exp.durationSeconds; i++) {
            int x = x0 + (x1 - x0) * i / exp.durationSeconds;
            g.setColor(MUTED);
            g.drawString(i + (i == exp.durationSeconds ? " s" : ""), x - 3, y0 + 19);
        }
        curve(g, exp, exp.iron, IRON, x0, x1, y0, y1);
        curve(g, exp, exp.rubber, RUBBER, x0, x1, y0, y1);
    }

    private static void legend(Graphics2D g, int x, int y, Color c, String label) {
        g.setColor(c);
        g.fillOval(x, y - 5, 8, 8);
        g.setColor(LIGHT);
        g.drawString(label, x + 15, y + 4);
    }

    private static void label(Graphics2D g, Camera3D cam, DropExperiment.Track t,
                              Color c, String name, int tick) {
        double[] p = new double[3];
        if (!cam.project(t.ball.pos, p)) return;
        int x = (int) p[0], y = (int) (p[1] - cam.focal() * t.ball.radius / p[2]) - 12;
        if (y < 80) y = (int) (p[1] + cam.focal() * t.ball.radius / p[2]) + 36;
        g.setFont(FONT);
        String text = String.format(Locale.ROOT, "%s   %.2f m", name, t.at(tick));
        int width = g.getFontMetrics().stringWidth(text) + 24;
        g.setColor(new Color(10, 24, 39, 221));
        g.fillRoundRect(x - width / 2, y - 23, width, 27, 12, 12);
        g.setColor(c);
        g.drawString(text, x - width / 2 + 12, y - 5);
    }

    private static void curve(Graphics2D g, DropExperiment exp, DropExperiment.Track t, Color c,
                              int x0, int x1, int y0, int y1) {
        double dx = (x1 - x0) * PhysicsWorld.DT / exp.durationSeconds;
        double dy = (y0 - y1) / DropExperiment.HEIGHT;
        Path2D line = new Path2D.Double();
        line.moveTo(x0, y1);
        for (int i = 1; i <= exp.ticks(); i++) line.lineTo(x0 + i * dx, y0 - dy * t.at(i));
        g.setColor(c);
        g.setStroke(new BasicStroke(t == exp.iron ? 3.4f : 1.9f));
        g.draw(line);
        if (t.peakIndex() >= 0) {
            int x = (int) Math.round(x0 + t.peakIndex() * dx);
            int y = (int) Math.round(y0 - t.measured() * dy);
            g.fillOval(x - 4, y - 4, 8, 8);
            g.drawString(String.format(Locale.ROOT, "%.3f m", t.measured()), x + 8, y - 9);
        }
    }
}

