package com.slingshot3d;

import java.awt.Color;
import java.awt.Graphics2D;
import java.util.List;

/**
 * 普通木箱使用有向包围盒和绕底棱的单轴倾覆近似。三维骨牌运动见 DominoBlock。
 */
public class RigidBlock extends PhysicalEntity3D {
    private static final double MAX_SPEED = 40.0;

    public double hx;
    public double hy;
    public double hz;
    public final Vec3 initPos = new Vec3();
    public boolean knockedDown = false;
    public boolean floatingTarget = false;
    private Color customColor = null;

    public double tiltAngle = 0.0;
    public double tiltOmega = 0.0;
    public boolean tiltAboutX = true;
    public double tiltPivot = 0.0;

    public boolean hasSupport = false;
    public boolean hasBoxSupport = false;
    public boolean grounded = false;
    public double supMinX, supMaxX, supMinZ, supMaxZ;
    public double supportTiltX = 0.0;
    public double supportTiltZ = 0.0;
    public double loadWeightSum = 0.0;
    public double loadTorqueX = 0.0;
    public double loadTorqueZ = 0.0;

    public RigidBlock(double x, double y, double z, double hx, double hy, double hz, double mass) {
        super(x, y, z, mass, 0.28, 0.24);
        this.hx = hx;
        this.hy = hy;
        this.hz = hz;
        this.tiltPivot = hz;
        this.initPos.set(x, y, z);
    }

    public RigidBlock(double x, double y, double z, double hx, double hy, double hz) {
        this(x, y, z, hx, hy, hz, 4.5);
    }

    public void setCustomColor(Color c) {
        this.customColor = c;
    }

    public void resetSupport() {
        hasSupport = false;
        hasBoxSupport = false;
        grounded = (pos.y - hy <= 0.015);
        supportTiltX = 0.0;
        supportTiltZ = 0.0;
        loadWeightSum = 0.0;
        loadTorqueX = 0.0;
        loadTorqueZ = 0.0;
        if (grounded) {
            hasSupport = true;
            supMinX = pos.x - hx;
            supMaxX = pos.x + hx;
            supMinZ = pos.z - hz;
            supMaxZ = pos.z + hz;
        }
    }

    public void recordSupport(double minX, double maxX, double minZ, double maxZ, RigidBlock bot) {
        hasBoxSupport = true;
        if (!hasSupport) {
            hasSupport = true;
            supMinX = minX;
            supMaxX = maxX;
            supMinZ = minZ;
            supMaxZ = maxZ;
        } else {
            if (minX < supMinX) supMinX = minX;
            if (maxX > supMaxX) supMaxX = maxX;
            if (minZ < supMinZ) supMinZ = minZ;
            if (maxZ > supMaxZ) supMaxZ = maxZ;
        }
        if (bot != null && !bot.isStatic() && Math.abs(bot.tiltAngle) > 0.08) {
            if (bot.tiltAboutX) {
                supportTiltZ += Math.sin(bot.tiltAngle);
            } else {
                supportTiltX += Math.sin(bot.tiltAngle);
            }
        }
        if (bot != null) {
            bot.recordEccentricLoad(this.mass, 0.5 * (minX + maxX), 0.5 * (minZ + maxZ));
        }
    }

    public void recordEccentricLoad(double topMass, double cx, double cz) {
        if (isStatic()) {
            return;
        }
        loadWeightSum += topMass;
        loadTorqueX += topMass * (cx - pos.x);
        loadTorqueZ += topMass * (cz - pos.z);
    }

    public void applyOverhangTopple(double h, double g) {
        if (isStatic()) {
            return;
        }
        double ag = Math.abs(g);

        // 1. 浮水/水中箱体受偏心载荷时，产生静水偏心倾覆力矩
        boolean eccentricDrive = false;
        if ((floatingTarget || submergedRatio > 0.10) && !grounded && loadWeightSum > 1e-6) {
            double avgArmX = loadTorqueX / loadWeightSum;
            double avgArmZ = loadTorqueZ / loadWeightSum;
            double ratioX = Math.abs(avgArmX) / Math.max(0.1, hx);
            double ratioZ = Math.abs(avgArmZ) / Math.max(0.1, hz);
            if (ratioX > 0.62 || ratioZ > 0.62) {
                boolean wantX = ratioZ > ratioX;
                double ratio = wantX ? ratioZ : ratioX;
                double arm = wantX ? avgArmZ : avgArmX;
                double dir = Math.signum(arm);
                if (Math.abs(tiltAngle) < 0.15 && Math.abs(tiltOmega) < 0.5 && tiltAboutX != wantX) {
                    tiltAboutX = wantX;
                    tiltAngle = 0.0;
                    tiltOmega = 0.0;
                    tiltPivot = wantX ? hz : hx;
                }
                if (tiltAboutX == wantX) {
                    double factor = Math.min(1.0, (ratio - 0.55) / 0.45);
                    tiltOmega += dir * ag * 1.15 * factor * h;
                    eccentricDrive = true;
                }
            }
        }

        // 2. 箱体支撑悬空与倾斜传递判定（即使在水中同样生效）
        boolean boxSupported = hasBoxSupport && !grounded;
        boolean overhanging = false;
        double ovX = 0.0;
        double ovZ = 0.0;

        if (boxSupported) {
            if (Math.abs(supportTiltX) > 0.08) {
                double dir = Math.signum(supportTiltX);
                vel.x += dir * ag * 0.35 * h;
                if (Math.abs(tiltAngle) < 0.12 && tiltAboutX) {
                    tiltAboutX = false;
                    tiltAngle = 0.0;
                    tiltOmega = 0.0;
                    tiltPivot = hx;
                }
                if (!tiltAboutX) {
                    tiltOmega += dir * 4.5 * h;
                }
            }
            if (Math.abs(supportTiltZ) > 0.08) {
                double dir = Math.signum(supportTiltZ);
                vel.z += dir * ag * 0.35 * h;
                if (Math.abs(tiltAngle) < 0.12 && !tiltAboutX) {
                    tiltAboutX = true;
                    tiltAngle = 0.0;
                    tiltOmega = 0.0;
                    tiltPivot = hz;
                }
                if (tiltAboutX) {
                    tiltOmega += dir * 4.5 * h;
                }
            }

            if (pos.x < supMinX - 0.008) {
                ovX = pos.x - supMinX;
            } else if (pos.x > supMaxX + 0.008) {
                ovX = pos.x - supMaxX;
            }
            if (pos.z < supMinZ - 0.008) {
                ovZ = pos.z - supMinZ;
            } else if (pos.z > supMaxZ + 0.008) {
                ovZ = pos.z - supMaxZ;
            }

            if (Math.abs(ovX) > 0.0 || Math.abs(ovZ) > 0.0) {
                overhanging = true;
                boolean wantAboutX = Math.abs(ovZ) > Math.abs(ovX);
                if (Math.abs(tiltAngle) < 0.18 && tiltAboutX != wantAboutX) {
                    tiltAboutX = wantAboutX;
                    tiltAngle = 0.0;
                    tiltOmega = 0.0;
                    tiltPivot = wantAboutX ? hz : hx;
                }
            }
        }

        // 3. 绕真实支撑支点的倒立摆动力学积分
        double halfDepth = tiltAboutX ? hz : hx;
        if (Math.abs(tiltAngle) > 1e-6 || Math.abs(tiltOmega) > 1e-6 || overhanging) {
            double s;
            if (Math.abs(tiltAngle) > 1e-5) {
                s = (tiltAngle >= 0.0) ? 1.0 : -1.0;
            } else if (Math.abs(tiltOmega) > 1e-5) {
                s = (tiltOmega >= 0.0) ? 1.0 : -1.0;
            } else {
                double ov = tiltAboutX ? ovZ : ovX;
                s = (ov >= 0.0) ? 1.0 : -1.0;
            }

            double inertia = (halfDepth * halfDepth + hy * hy) / 3.0;
            if (grounded) {
                tiltPivot = halfDepth;
                double p = tiltPivot;
                double absT = Math.abs(tiltAngle);
                double alpha = s * ag * (hy * Math.sin(absT) - p * Math.cos(absT)) / (inertia + p * p + hy * hy);
                tiltOmega += alpha * h;
                tiltOmega *= Math.max(0.0, 1.0 - 0.65 * h);
            } else if (boxSupported) {
                double edgePos;
                if (tiltAboutX) {
                    edgePos = (s > 0.0) ? (supMaxZ - pos.z) : (pos.z - supMinZ);
                } else {
                    edgePos = (s > 0.0) ? (supMaxX - pos.x) : (pos.x - supMinX);
                }
                double targetPivot = Math.max(-halfDepth, Math.min(halfDepth, edgePos));
                if (Math.abs(tiltAngle) < 0.03) {
                    tiltPivot = targetPivot;
                } else {
                    double prevP = tiltPivot;
                    double blend = Math.min(1.0, 14.0 * h);
                    tiltPivot = prevP + (targetPivot - prevP) * blend;
                    double dp = tiltPivot - prevP;
                    double cosT = Math.cos(tiltAngle);
                    double sinAbsT = Math.sin(Math.abs(tiltAngle));
                    if (tiltAboutX) {
                        pos.z -= s * dp * (1.0 - cosT);
                    } else {
                        pos.x -= s * dp * (1.0 - cosT);
                    }
                    pos.y -= dp * sinAbsT;
                }

                double absT = Math.abs(tiltAngle);
                double alpha = s * ag * (hy * Math.sin(absT) - targetPivot * Math.cos(absT))
                    / (inertia + targetPivot * targetPivot + hy * hy);
                tiltOmega += alpha * h;
                tiltOmega *= Math.max(0.0, 1.0 - 0.55 * h);

                if (targetPivot < -0.008) {
                    double slideAcc = s * ag * (0.08 + 0.52 * Math.sin(absT)) * h;
                    if (tiltAboutX) {
                        vel.z += slideAcc;
                    } else {
                        vel.x += slideAcc;
                    }
                }
            } else if (submergedRatio > 0.05) {
                double prevP = tiltPivot;
                double blend = Math.min(1.0, 6.0 * h);
                tiltPivot = prevP * (1.0 - blend);
                double dp = tiltPivot - prevP;
                double cosT = Math.cos(tiltAngle);
                double sinAbsT = Math.sin(Math.abs(tiltAngle));
                if (tiltAboutX) {
                    pos.z -= s * dp * (1.0 - cosT);
                } else {
                    pos.x -= s * dp * (1.0 - cosT);
                }
                pos.y -= dp * sinAbsT;

                double thetaC = Math.atan2(halfDepth, hy);
                double L = Math.sqrt(halfDepth * halfDepth + hy * hy);
                double alpha = s * (0.45 * submergedRatio) * (3.0 * ag / (4.0 * L)) * Math.sin(Math.abs(tiltAngle) - thetaC);
                tiltOmega += alpha * h;
                tiltOmega *= Math.max(0.0, 1.0 - (0.6 + 2.2 * submergedRatio) * h);
            } else {
                tiltOmega *= Math.max(0.0, 1.0 - 0.15 * h);
            }

            tiltAngle += tiltOmega * h;

            if (!overhanging && !eccentricDrive && Math.abs(tiltAngle) < 0.01 && Math.abs(tiltOmega) < 0.05) {
                tiltAngle = 0.0;
                tiltOmega = 0.0;
                tiltPivot = halfDepth;
            } else if (Math.abs(tiltAngle) >= Math.PI * 0.5) {
                double sgn = (tiltAngle >= 0.0) ? 1.0 : -1.0;
                double p = Math.max(-halfDepth, Math.min(halfDepth, tiltPivot));
                double slide = sgn * Math.min(1.2, Math.abs(tiltOmega) * 0.14);
                double oldHy = hy;
                if (tiltAboutX) {
                    double oldHz = hz;
                    hy = oldHz;
                    hz = oldHy;
                    pos.y = Math.max(hy, pos.y - oldHy + p);
                    pos.z += sgn * (p + oldHy);
                    vel.z += slide;
                } else {
                    double oldHx = hx;
                    hy = oldHx;
                    hx = oldHy;
                    pos.y = Math.max(hy, pos.y - oldHy + p);
                    pos.x += sgn * (p + oldHy);
                    vel.x += slide;
                }
                clampToArenaBounds();
                tiltAngle = 0.0;
                tiltOmega = 0.0;
                tiltPivot = tiltAboutX ? hz : hx;
                knockedDown = true;
            }
        } else {
            tiltPivot = halfDepth;
        }

        if (!knockedDown) {
            if (Math.abs(tiltAngle) >= Math.PI * 0.35) {
                knockedDown = true;
            } else if (floatingTarget) {
                double hDist = Math.hypot(pos.x - initPos.x, pos.z - initPos.z);
                if (hDist > 0.95 || pos.distance(initPos) > 1.1) {
                    knockedDown = true;
                }
            } else if (pos.distance(initPos) > 0.75) {
                knockedDown = true;
            }
        }
    }

    public double effectiveInertia() {
        double halfDepth = tiltAboutX ? hz : hx;
        double p = Math.max(-halfDepth, Math.min(halfDepth, tiltPivot));
        return mass * ((halfDepth * halfDepth + hy * hy) / 3.0 + p * p + hy * hy);
    }

    /**
     * 输出与 collectFaces 完全一致的旋转后 OBB 世界坐标几何：
     * [0..2]=中心 C, [3..5]=轴 U(hx), [6..8]=轴 V(hy), [9..11]=轴 W(hz), [12..14]=世界支点 P。
     */
    public void getWorldObb(double[] out15) {
        double cosT = Math.cos(tiltAngle);
        double sinT = Math.sin(tiltAngle);
        double halfDepth = tiltAboutX ? hz : hx;
        double p = Math.max(-halfDepth, Math.min(halfDepth, tiltPivot));
        double s = (tiltAngle >= 0.0) ? 1.0 : -1.0;

        if (Math.abs(tiltAngle) <= 1e-5) {
            out15[0] = pos.x;
            out15[1] = pos.y;
            out15[2] = pos.z;
            out15[3] = 1.0; out15[4] = 0.0; out15[5] = 0.0;
            out15[6] = 0.0; out15[7] = 1.0; out15[8] = 0.0;
            out15[9] = 0.0; out15[10] = 0.0; out15[11] = 1.0;
            out15[12] = pos.x + (tiltAboutX ? 0.0 : s * p);
            out15[13] = pos.y - hy;
            out15[14] = pos.z + (tiltAboutX ? s * p : 0.0);
            return;
        }

        if (tiltAboutX) {
            double sp = s * p;
            out15[0] = pos.x;
            out15[1] = pos.y - hy + hy * cosT + sp * sinT;
            out15[2] = pos.z + sp - sp * cosT + hy * sinT;
            out15[3] = 1.0; out15[4] = 0.0; out15[5] = 0.0;
            out15[6] = 0.0; out15[7] = cosT; out15[8] = sinT;
            out15[9] = 0.0; out15[10] = -sinT; out15[11] = cosT;
            out15[12] = pos.x;
            out15[13] = pos.y - hy;
            out15[14] = pos.z + sp;
        } else {
            double sp = s * p;
            out15[0] = pos.x + sp - sp * cosT + hy * sinT;
            out15[1] = pos.y - hy + hy * cosT + sp * sinT;
            out15[2] = pos.z;
            out15[3] = cosT; out15[4] = -sinT; out15[5] = 0.0;
            out15[6] = sinT; out15[7] = cosT; out15[8] = 0.0;
            out15[9] = 0.0; out15[10] = 0.0; out15[11] = 1.0;
            out15[12] = pos.x + sp;
            out15[13] = pos.y - hy;
            out15[14] = pos.z;
        }
    }

    public void addTiltImpulse(double jx, double jz, double contactY) {
        if (isStatic()) {
            return;
        }
        if (Math.abs(tiltAngle) < 0.02 && Math.abs(tiltOmega) < 0.02) {
            tiltAboutX = Math.abs(jz) >= Math.abs(jx);
            tiltPivot = tiltAboutX ? hz : hx;
        }
        double jh = tiltAboutX ? jz : jx;
        double halfDepth = tiltAboutX ? hz : hx;
        double L = Math.sqrt(halfDepth * halfDepth + hy * hy);
        double arm = Math.max(0.05, contactY - (pos.y - hy));
        double inertia = (4.0 / 3.0) * mass * L * L;
        if (inertia > 1e-8) {
            tiltOmega += (jh * arm * 1.5) / inertia;
        }
    }

    @Override
    public void update(double h, double g) {
        vel.y += g * h;
        double damp = Math.max(0.0, 1.0 - 0.015 * h);
        vel.scale(damp);
        double spd = vel.length();
        if (spd > MAX_SPEED) {
            vel.scale(MAX_SPEED / spd);
        }
        pos.addScaled(vel, h);

        if (pos.y - hy < 0.0) {
            pos.y = hy;
            if (vel.y < 0.0) {
                vel.y = (Math.abs(vel.y) > 0.8) ? (-vel.y * restitution) : 0.0;
            }
            double hs = Math.hypot(vel.x, vel.z);
            if (hs > 1e-8) {
                double dec = friction * Math.abs(g) * h;
                double ns = Math.max(0.0, hs - dec);
                double f = ns / hs;
                vel.x *= f;
                vel.z *= f;
            }
        }

        clampToArenaBounds();
    }

    private void clampToArenaBounds() {
        double minX = PhysicsWorld.MIN_X + hx;
        double maxX = PhysicsWorld.MAX_X - hx;
        double minZ = PhysicsWorld.MIN_Z + hz;
        double maxZ = PhysicsWorld.MAX_Z - hz;
        double maxY = PhysicsWorld.MAX_Y - hy;
        if (pos.x < minX) { pos.x = minX; if (vel.x < 0) vel.x = -vel.x * restitution; }
        if (pos.x > maxX) { pos.x = maxX; if (vel.x > 0) vel.x = -vel.x * restitution; }
        if (pos.z < minZ) { pos.z = minZ; if (vel.z < 0) vel.z = -vel.z * restitution; }
        if (pos.z > maxZ) { pos.z = maxZ; if (vel.z > 0) vel.z = -vel.z * restitution; }
        if (pos.y > maxY) { pos.y = maxY; if (vel.y > 0) vel.y = -vel.y * restitution; }
    }

    protected Color getBaseColor() {
        Color raw = (customColor != null) ? customColor : SceneColors.WOOD;
        return tintUnderwater(raw, submergedRatio);
    }

    protected Color getEdgeColor() {
        return knockedDown ? new Color(254, 198, 114) : customColor==null ? new Color(116, 70, 42) : customColor.darker().darker();
    }

    @Override
    public void collectFaces(List<Face3D> out, Camera3D cam) {
        Vec3[] corners = new Vec3[8];
        double cosT = Math.cos(tiltAngle);
        double sinT = Math.sin(tiltAngle);
        double s = (tiltAngle >= 0.0) ? 1.0 : -1.0;
        boolean tilting = Math.abs(tiltAngle) > 1e-5;

        double halfDepth = tiltAboutX ? hz : hx;
        double p = Math.max(-halfDepth, Math.min(halfDepth, tiltPivot));
        double pivX = tiltAboutX ? 0.0 : s * p;
        double pivY = -hy;
        double pivZ = tiltAboutX ? s * p : 0.0;

        for (int k = 0; k < 2; k++) {
            double lz0 = (k == 0) ? -hz : hz;
            for (int j = 0; j < 2; j++) {
                double ly0 = (j == 0) ? -hy : hy;
                for (int i = 0; i < 2; i++) {
                    double lx0 = (i == 0) ? -hx : hx;
                    double rx = lx0;
                    double ry = ly0;
                    double rz = lz0;
                    if (tilting) {
                        double dx = lx0 - pivX;
                        double dy = ly0 - pivY;
                        double dz = lz0 - pivZ;
                        if (tiltAboutX) {
                            double nz = dz * cosT + dy * sinT;
                            double ny = dy * cosT - dz * sinT;
                            rz = pivZ + nz;
                            ry = pivY + ny;
                        } else {
                            double nx = dx * cosT + dy * sinT;
                            double ny = dy * cosT - dx * sinT;
                            rx = pivX + nx;
                            ry = pivY + ny;
                        }
                    }
                    corners[i + 2 * j + 4 * k] = new Vec3(pos.x + rx, pos.y + ry, pos.z + rz);
                }
            }
        }
        Face3D.addBox(out, cam, corners, getBaseColor(), getEdgeColor());

        // 为普通木箱添加近景对角加固木条线
        if (customColor == null && !isStatic() && hx >= 0.28 && hy >= 0.28) {
            Color brace = tintUnderwater(new Color(127, 65, 30, 149), submergedRatio);
            Face3D.addLine(out, cam, corners[0], corners[3], brace, 1.3f); // -Z 面
            Face3D.addLine(out, cam, corners[4], corners[7], brace, 1.3f); // +Z 面
            Face3D.addLine(out, cam, corners[0], corners[6], brace, 1.3f); // -X 面
            Face3D.addLine(out, cam, corners[1], corners[7], brace, 1.3f); // +X 面
        }
    }

    @Override
    public boolean isFinite() {
        return super.isFinite() && Double.isFinite(tiltAngle) && Double.isFinite(tiltOmega)
            && Double.isFinite(tiltPivot) && Double.isFinite(hx) && Double.isFinite(hy) && Double.isFinite(hz);
    }

    @Override
    public double kineticEnergy() {
        return 0.5 * mass * vel.lengthSq();
    }

    @Override
    public double boundingRadius() {
        return Math.sqrt(hx * hx + hy * hy + hz * hz);
    }

    @Override
    public double shadowRadius() {
        return Math.max(hx, hz) * 1.15;
    }

    @Override
    public void drawShadow(Graphics2D g2, Camera3D cam) {
        double height = Math.max(0.0, pos.y - hy);
        double alpha = Math.max(0.08, Math.min(0.42, 0.42 - 0.03 * height));
        Vec3[] pts = {
            new Vec3(pos.x - hx, 0.01, pos.z - hz),
            new Vec3(pos.x + hx, 0.01, pos.z - hz),
            new Vec3(pos.x + hx, 0.01, pos.z + hz),
            new Vec3(pos.x - hx, 0.01, pos.z + hz)
        };
        int[] xs = new int[4];
        int[] ys = new int[4];
        double[] proj = new double[3];
        for (int i = 0; i < 4; i++) {
            if (!cam.project(pts[i], proj)) {
                return;
            }
            xs[i] = (int) Math.round(proj[0]);
            ys[i] = (int) Math.round(proj[1]);
        }
        g2.setColor(new Color(0, 0, 0, (int) (alpha * 255)));
        g2.fillPolygon(xs, ys, 4);
    }

    @Override
    public String typeName() {
        return "目标木箱";
    }
}
