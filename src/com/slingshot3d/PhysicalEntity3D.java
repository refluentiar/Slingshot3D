package com.slingshot3d;

import java.awt.Color;
import java.awt.Graphics2D;
import java.util.List;

/**
 * 三维物理实体抽象基类，定义统一标识、运动状态、多态步进、渲染收集与地面阴影绘制。
 */
public abstract class PhysicalEntity3D {
    private static int nextId = 1;

    public final int id;
    protected final Vec3 pos = new Vec3();
    protected final Vec3 vel = new Vec3();
    protected double mass;
    protected double invMass;
    protected double restitution;
    protected double friction;
    public double submergedRatio = 0.0;

    protected PhysicalEntity3D(double x, double y, double z, double mass, double restitution, double friction) {
        this.id = nextId++;
        this.pos.set(x, y, z);
        this.mass = mass;
        this.invMass = (mass > 0.0) ? (1.0 / mass) : 0.0;
        this.restitution = restitution;
        this.friction = friction;
    }

    public abstract void update(double h, double g);

    public abstract void collectFaces(List<Face3D> out, Camera3D cam);

    public abstract double kineticEnergy();

    public abstract double boundingRadius();

    public abstract String typeName();

    public double potentialEnergy(double g) {
        return mass * Math.abs(g) * Math.max(0.0, pos.y);
    }

    public void applyImpulse(double px, double py, double pz) {
        if (invMass > 0.0) {
            vel.x += px * invMass;
            vel.y += py * invMass;
            vel.z += pz * invMass;
        }
    }

    public void translate(double dx, double dy, double dz) {
        pos.x += dx;
        pos.y += dy;
        pos.z += dz;
    }

    public boolean isStatic() {
        return false;
    }

    public boolean isFinite() {
        return pos.isFinite() && vel.isFinite();
    }

    public double shadowRadius() {
        return boundingRadius();
    }

    public void drawShadow(Graphics2D g2, Camera3D cam) {
        double sr = shadowRadius();
        if (sr <= 0.01) {
            return;
        }
        double height = Math.max(0.0, pos.y - sr);
        double alpha = Math.max(0.08, Math.min(0.45, 0.45 - 0.03 * height));
        final int segs = 16;
        int[] xs = new int[segs];
        int[] ys = new int[segs];
        double[] proj = new double[3];
        Vec3 pt = new Vec3();
        for (int i = 0; i < segs; i++) {
            double ang = (2.0 * Math.PI * i) / segs;
            pt.set(pos.x + sr * Math.cos(ang), 0.01, pos.z + sr * Math.sin(ang));
            if (!cam.project(pt, proj)) {
                return;
            }
            xs[i] = (int) Math.round(proj[0]);
            ys[i] = (int) Math.round(proj[1]);
        }
        g2.setColor(new Color(0, 0, 0, (int) (alpha * 255)));
        g2.fillPolygon(xs, ys, segs);
    }

    public Vec3 getPos() {
        return pos;
    }

    public Vec3 getVel() {
        return vel;
    }

    public double getMass() {
        return mass;
    }

    public double getInvMass() {
        return invMass;
    }

    public double getRestitution() {
        return restitution;
    }

    public double getFriction() {
        return friction;
    }

    public static Color tintUnderwater(Color base, double ratio) {
        if (ratio <= 0.05) {
            return base;
        }
        double t = Math.max(0.0, Math.min(1.0, ratio)) * 0.45;
        int r = (int) Math.round(base.getRed() * (1.0 - t) + 20.0 * t);
        int g = (int) Math.round(base.getGreen() * (1.0 - t) + 110.0 * t);
        int b = (int) Math.round(base.getBlue() * (1.0 - t) + 165.0 * t);
        return new Color(Math.max(0, Math.min(255, r)),
            Math.max(0, Math.min(255, g)),
            Math.max(0, Math.min(255, b)),
            base.getAlpha());
    }
}
