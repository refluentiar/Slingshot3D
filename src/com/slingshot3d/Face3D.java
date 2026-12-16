package com.slingshot3d;

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.MultipleGradientPaint;
import java.awt.RadialGradientPaint;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Point2D;
import java.util.List;

/**
 * 3D 可绘制图元（多边形、球体圆盘、线段），集成画家算法深度排序、背面剔除与定向漫反射着色。
 */
public class Face3D {
    public enum Kind {
        POLY, CIRCLE, LINE, FLUID
    }

    public final Kind kind;
    public final double depth;
    private final int[] px;
    private final int[] py;
    private final int n;
    private final double cx, cy, cr;
    private final Color fill;
    private final Color stroke;
    private final float strokeWidth;
    private List<Face3D> decoration;

    // 贴花跟随所属面统一排序，不让背面的点数穿到前面的牌上。
    void decorate(Face3D detail) {
        if (decoration==null) decoration = new java.util.ArrayList<>();
        decoration.add(detail);
    }

    private static final double LX;
    private static final double LY;
    private static final double LZ;

    static {
        double len = Math.sqrt(0.4 * 0.4 + 0.9 * 0.9 + 0.3 * 0.3);
        LX = -0.4 / len;
        LY = 0.9 / len;
        LZ = -0.3 / len;
    }

    private Face3D(Kind kind, double depth, int[] px, int[] py, int n,
                   double cx, double cy, double cr,
                   Color fill, Color stroke, float strokeWidth) {
        this.kind = kind;
        this.depth = depth;
        this.px = px;
        this.py = py;
        this.n = n;
        this.cx = cx;
        this.cy = cy;
        this.cr = cr;
        this.fill = fill;
        this.stroke = stroke;
        this.strokeWidth = strokeWidth;
    }

    public static Face3D polygon(int[] xs, int[] ys, int n, double depth, Color fill, Color stroke, float strokeW) {
        return new Face3D(Kind.POLY, depth, xs, ys, n, 0, 0, 0, fill, stroke, strokeW);
    }

    public static Face3D circle(double cx, double cy, double r, double depth, Color fill, Color stroke) {
        return new Face3D(Kind.CIRCLE, depth, null, null, 0, cx, cy, r, fill, stroke, 1.2f);
    }

    public static Face3D line(double x1, double y1, double x2, double y2, double depth, Color stroke, float width) {
        int[] xs = {(int) Math.round(x1), (int) Math.round(x2)};
        int[] ys = {(int) Math.round(y1), (int) Math.round(y2)};
        return new Face3D(Kind.LINE, depth, xs, ys, 2, 0, 0, 0, null, stroke, width);
    }

    public static Face3D fluidDot(double cx, double cy, double r, double depth, Color outer, Color core) {
        return new Face3D(Kind.FLUID, depth, null, null, 0, cx, cy, r, outer, core, 1.0f);
    }

    public void draw(Graphics2D g2) {
        if (kind == Kind.POLY) {
            if (fill != null) {
                g2.setColor(fill);
                g2.fillPolygon(px, py, n);
            }
            if (stroke != null) {
                g2.setColor(stroke);
                g2.setStroke(new BasicStroke(strokeWidth));
                g2.drawPolygon(px, py, n);
            }
            if (decoration!=null) for (Face3D d:decoration) d.draw(g2);
        } else if (kind == Kind.CIRCLE) {
            float r = (float) Math.max(1.5, cr);
            if (fill != null) {
                if (r >= 3.5f) {
                    Color hi = brighten(fill, 1.45);
                    Color mid = fill;
                    Color sh = darken(fill, 0.45);
                    float fx = (float) (cx - r * 0.3);
                    float fy = (float) (cy - r * 0.3);
                    RadialGradientPaint paint = new RadialGradientPaint(
                        new Point2D.Float((float) cx, (float) cy),
                        r,
                        new Point2D.Float(fx, fy),
                        new float[]{0.0f, 0.55f, 1.0f},
                        new Color[]{hi, mid, sh},
                        MultipleGradientPaint.CycleMethod.NO_CYCLE
                    );
                    g2.setPaint(paint);
                } else {
                    g2.setColor(fill);
                }
                g2.fill(new Ellipse2D.Double(cx - r, cy - r, r * 2.0, r * 2.0));
            }
            if (stroke != null) {
                g2.setColor(stroke);
                g2.setStroke(new BasicStroke(strokeWidth));
                g2.draw(new Ellipse2D.Double(cx - r, cy - r, r * 2.0, r * 2.0));
            }
        } else if (kind == Kind.LINE) {
            if (stroke != null) {
                g2.setColor(stroke);
                g2.setStroke(new BasicStroke(strokeWidth, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
                g2.drawLine(px[0], py[0], px[1], py[1]);
            }
        } else if (kind == Kind.FLUID) {
            int r = Math.max(2, (int) Math.round(cr));
            int d = r * 2;
            int x0 = (int) Math.round(cx - r);
            int y0 = (int) Math.round(cy - r);
            if (fill != null) {
                g2.setColor(fill);
                g2.fillOval(x0, y0, d, d);
            }
            if (stroke != null && r >= 3) {
                int ir = Math.max(1, (int) Math.round(r * 0.48));
                int ix = (int) Math.round(cx - r * 0.25 - ir);
                int iy = (int) Math.round(cy - r * 0.25 - ir);
                g2.setColor(stroke);
                g2.fillOval(ix, iy, ir * 2, ir * 2);
            }
        }
    }

    public static Color shade(Color base, double nx, double ny, double nz) {
        double ndl = Math.max(0.0, nx * LX + ny * LY + nz * LZ);
        double b = 0.66 + 0.38 * ndl;
        int r = clampColor((int) Math.round(base.getRed() * b));
        int g = clampColor((int) Math.round(base.getGreen() * b + 4 * (1-ndl)));
        int bl = clampColor((int) Math.round(base.getBlue() * b + 13 * (1-ndl)));
        return new Color(r, g, bl, base.getAlpha());
    }

    private static Color brighten(Color c, double f) {
        return new Color(
            clampColor((int) Math.round(c.getRed() * f + 45)),
            clampColor((int) Math.round(c.getGreen() * f + 45)),
            clampColor((int) Math.round(c.getBlue() * f + 45)),
            c.getAlpha()
        );
    }

    private static Color darken(Color c, double f) {
        return new Color(
            clampColor((int) Math.round(c.getRed() * f)),
            clampColor((int) Math.round(c.getGreen() * f)),
            clampColor((int) Math.round(c.getBlue() * f)),
            c.getAlpha()
        );
    }

    private static int clampColor(int v) {
        return Math.max(0, Math.min(255, v));
    }

    public static Face3D addQuad(List<Face3D> out, Camera3D cam,
                               Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3,
                               double nx, double ny, double nz,
                               Color base, Color edge, boolean cullBack) {
        if (cullBack) {
            double cx = 0.25 * (p0.x + p1.x + p2.x + p3.x);
            double cy = 0.25 * (p0.y + p1.y + p2.y + p3.y);
            double cz = 0.25 * (p0.z + p1.z + p2.z + p3.z);
            double vx = cam.eye.x - cx;
            double vy = cam.eye.y - cy;
            double vz = cam.eye.z - cz;
            if (vx * nx + vy * ny + vz * nz <= 0.0) {
                return null;
            }
        }
        double[] s0 = new double[3];
        double[] s1 = new double[3];
        double[] s2 = new double[3];
        double[] s3 = new double[3];
        if (!cam.project(p0, s0) || !cam.project(p1, s1)
            || !cam.project(p2, s2) || !cam.project(p3, s3)) {
            return null;
        }
        int[] xs = {
            (int) Math.round(s0[0]), (int) Math.round(s1[0]),
            (int) Math.round(s2[0]), (int) Math.round(s3[0])
        };
        int[] ys = {
            (int) Math.round(s0[1]), (int) Math.round(s1[1]),
            (int) Math.round(s2[1]), (int) Math.round(s3[1])
        };
        double avgDepth = 0.25 * (s0[2] + s1[2] + s2[2] + s3[2]);
        Color shaded = shade(base, nx, ny, nz);
        Face3D face = polygon(xs, ys, 4, avgDepth, shaded, edge, 1.0f);
        out.add(face);
        return face;
    }

    /**
     * 绘制六面体：corners 按 i + 2*j + 4*k 索引排列。
     */
    public static void addBox(List<Face3D> out, Camera3D cam, Vec3[] c, Color base, Color edge) {
        double cx = 0, cy = 0, cz = 0;
        for (int i = 0; i < 8; i++) {
            cx += c[i].x;
            cy += c[i].y;
            cz += c[i].z;
        }
        cx *= 0.125;
        cy *= 0.125;
        cz *= 0.125;

        int[][] faces = {
            {0, 1, 3, 2}, // -Z
            {4, 5, 7, 6}, // +Z
            {0, 4, 6, 2}, // -X
            {1, 5, 7, 3}, // +X
            {0, 1, 5, 4}, // -Y
            {2, 3, 7, 6}  // +Y
        };
        Vec3 e1 = new Vec3();
        Vec3 e2 = new Vec3();
        Vec3 n = new Vec3();
        for (int f = 0; f < 6; f++) {
            Vec3 p0 = c[faces[f][0]];
            Vec3 p1 = c[faces[f][1]];
            Vec3 p2 = c[faces[f][2]];
            Vec3 p3 = c[faces[f][3]];
            e1.set(p1).sub(p0);
            e2.set(p3).sub(p0);
            e1.cross(e2, n).normalize();
            double fx = 0.25 * (p0.x + p1.x + p2.x + p3.x) - cx;
            double fy = 0.25 * (p0.y + p1.y + p2.y + p3.y) - cy;
            double fz = 0.25 * (p0.z + p1.z + p2.z + p3.z) - cz;
            if (n.x * fx + n.y * fy + n.z * fz < 0.0) {
                n.scale(-1.0);
            }
            addQuad(out, cam, p0, p1, p2, p3, n.x, n.y, n.z, base, edge, true);
        }
    }

    public static void addBeam(List<Face3D> out, Camera3D cam, Vec3 a, Vec3 b, double halfW, Color color) {
        Vec3 axis = new Vec3(b.x - a.x, b.y - a.y, b.z - a.z);
        double len = axis.length();
        if (len < 1e-6) {
            return;
        }
        axis.scale(1.0 / len);
        Vec3 ref = (Math.abs(axis.y) < 0.9) ? new Vec3(0, 1, 0) : new Vec3(1, 0, 0);
        Vec3 u = new Vec3();
        Vec3 v = new Vec3();
        axis.cross(ref, u).normalize();
        axis.cross(u, v).normalize();
        u.scale(halfW);
        v.scale(halfW);

        Vec3[] corners = new Vec3[8];
        for (int k = 0; k < 2; k++) {
            Vec3 basePt = (k == 0) ? a : b;
            for (int j = 0; j < 2; j++) {
                double sv = (j == 0) ? -1.0 : 1.0;
                for (int i = 0; i < 2; i++) {
                    double su = (i == 0) ? -1.0 : 1.0;
                    corners[i + 2 * j + 4 * k] = new Vec3(
                        basePt.x + su * u.x + sv * v.x,
                        basePt.y + su * u.y + sv * v.y,
                        basePt.z + su * u.z + sv * v.z
                    );
                }
            }
        }
        addBox(out, cam, corners, color, color.darker());
    }

    public static void addLine(List<Face3D> out, Camera3D cam, Vec3 a, Vec3 b, Color color, float width) {
        double[] seg = new double[6];
        if (cam.clipLine(a, b, seg)) {
            double depth = 0.5 * (seg[2] + seg[5]);
            out.add(line(seg[0], seg[1], seg[3], seg[4], depth, color, width));
        }
    }
}
