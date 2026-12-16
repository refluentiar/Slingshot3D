package com.slingshot3d;

import java.awt.Color;
import java.util.List;

/**
 * 刚体弹丸球体：支持铁球与高弹橡胶球切换，带 30 点定长环形飞行尾迹缓冲。
 */
public class SphereProjectile extends PhysicalEntity3D {
    public enum Type {
        IRON(0.26, 3.5, 0.25, SceneColors.STEEL, "铁球"),
        RUBBER(0.26, 1.6, 0.82, SceneColors.RUBBER, "高弹橡胶球");

        public final double radius;
        public final double mass;
        public final double restitution;
        public final Color color;
        public final String label;

        Type(double radius, double mass, double restitution, Color color, String label) {
            this.radius = radius;
            this.mass = mass;
            this.restitution = restitution;
            this.color = color;
            this.label = label;
        }
    }

    public static final int TRAIL_CAPACITY = 30;
    private static final double MAX_SPEED = 40.0;

    public final Type type;
    public final double radius;
    public boolean launched = false;
    public double linearDrag = 0.02;
    public double skipCooldown = 0.0;

    private final double[] trail = new double[TRAIL_CAPACITY * 3];
    private int trailHead = 0;
    private int trailCount = 0;
    private int subStepCounter = 0;

    public SphereProjectile(double x, double y, double z, Type type) {
        super(x, y, z, type.mass, type.restitution, 0.35);
        this.type = type;
        this.radius = type.radius;
    }

    public void setVelocity(double vx, double vy, double vz) {
        vel.set(vx, vy, vz);
    }

    public void setPosition(double x, double y, double z) {
        pos.set(x, y, z);
    }

    public void markLaunched() {
        this.launched = true;
        clearTrail();
        recordTrailPoint();
    }

    public void clearTrail() {
        trailHead = 0;
        trailCount = 0;
        subStepCounter = 0;
    }

    private void recordTrailPoint() {
        int idx = trailHead * 3;
        trail[idx] = pos.x;
        trail[idx + 1] = pos.y;
        trail[idx + 2] = pos.z;
        trailHead = (trailHead + 1) % TRAIL_CAPACITY;
        if (trailCount < TRAIL_CAPACITY) {
            trailCount++;
        }
    }

    @Override
    public void update(double h, double g) {
        if (!launched) {
            return;
        }
        if (skipCooldown > 0.0) {
            skipCooldown = Math.max(0.0, skipCooldown - h);
        }
        vel.y += g * h;
        if (linearDrag > 0.0) {
            double damp = Math.max(0.0, 1.0 - linearDrag * h);
            vel.scale(damp);
        }
        double speed = vel.length();
        if (speed > MAX_SPEED) {
            vel.scale(MAX_SPEED / speed);
        }
        pos.addScaled(vel, h);

        if (pos.y < radius) {
            pos.y = radius;
            if (vel.y < 0.0) {
                vel.y = (Math.abs(vel.y) < 0.5) ? 0.0 : (-vel.y * restitution);
            }
            double hs = Math.hypot(vel.x, vel.z);
            if (hs > 1e-8) {
                double dec = 0.15 * Math.abs(g) * h;
                double ns = Math.max(0.0, hs - dec);
                double factor = ns / hs;
                vel.x *= factor;
                vel.z *= factor;
            }
        }

        double minX = PhysicsWorld.MIN_X + radius;
        double maxX = PhysicsWorld.MAX_X - radius;
        double minZ = PhysicsWorld.MIN_Z + radius;
        double maxZ = PhysicsWorld.MAX_Z - radius;
        double maxY = PhysicsWorld.MAX_Y - radius;

        if (pos.x < minX) {
            pos.x = minX;
            if (vel.x < 0) vel.x = -vel.x * restitution;
        } else if (pos.x > maxX) {
            pos.x = maxX;
            if (vel.x > 0) vel.x = -vel.x * restitution;
        }
        if (pos.z < minZ) {
            pos.z = minZ;
            if (vel.z < 0) vel.z = -vel.z * restitution;
        } else if (pos.z > maxZ) {
            pos.z = maxZ;
            if (vel.z > 0) vel.z = -vel.z * restitution;
        }
        if (pos.y > maxY) {
            pos.y = maxY;
            if (vel.y > 0) vel.y = -vel.y * restitution;
        }

        subStepCounter++;
        if (subStepCounter % 2 == 0) {
            recordTrailPoint();
        }
    }

    @Override
    public void collectFaces(List<Face3D> out, Camera3D cam) {
        double[] proj = new double[3];
        if (cam.project(pos, proj)) {
            double pxR = Math.max(2.0, cam.focal() * radius / proj[2]);
            Color col = tintUnderwater(type.color, submergedRatio);
            out.add(Face3D.circle(proj[0], proj[1], pxR, proj[2], col, type.color.darker().darker()));
        }
        if (launched && trailCount >= 2) {
            int start = (trailHead - trailCount + TRAIL_CAPACITY) % TRAIL_CAPACITY;
            Vec3 a = new Vec3();
            Vec3 b = new Vec3();
            for (int i = 0; i < trailCount - 1; i++) {
                int ia = ((start + i) % TRAIL_CAPACITY) * 3;
                int ib = ((start + i + 1) % TRAIL_CAPACITY) * 3;
                a.set(trail[ia], trail[ia + 1], trail[ia + 2]);
                b.set(trail[ib], trail[ib + 1], trail[ib + 2]);
                // 轨迹末端位于球体内，近景时不让它盖住高光。
                if (b.distance(pos)<radius) continue;
                double t = (double) (i + 1) / (trailCount - 1);
                int alpha = Math.max(20, Math.min(180, (int) (t * 170)));
                Color c = new Color(type.color.getRed(), type.color.getGreen(), type.color.getBlue(), alpha);
                Face3D.addLine(out, cam, a, b, c, 2.2f);
            }
        }
    }

    @Override
    public double kineticEnergy() {
        return 0.5 * mass * vel.lengthSq();
    }

    @Override
    public double boundingRadius() {
        return radius;
    }

    @Override
    public String typeName() {
        return type.label;
    }
}
