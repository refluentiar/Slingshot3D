package com.slingshot3d;

/**
 * 三维轨道透视相机，支持球坐标旋转、微距缩放（2.2m–45m）、平移、弹丸追踪与 4 个预设视角。
 */
public class Camera3D {
    private double yaw = 0.0;
    private double pitch = 0.27;
    private double dist = 15.8;
    private final Vec3 target = new Vec3(0.0, 1.4, 6.8);
    private final double fovDeg = 55.0;

    private int width = 900;
    private int height = 700;

    public final Vec3 eye = new Vec3();
    private final Vec3 fwd = new Vec3();
    private final Vec3 right = new Vec3();
    private final Vec3 up = new Vec3();
    private final Vec3 worldUp = new Vec3(0.0, 1.0, 0.0);

    private int presetIndex = 0;
    private String detailName="水池特写";
    private static final String[] PRESET_NAMES = {"射手视角", "侧视弹道", "全景高空", "水池特写"};

    public Camera3D() {
        setPreset(0);
    }

    public void setViewport(int w, int h) {
        this.width = Math.max(1, w);
        this.height = Math.max(1, h);
    }

    public int getWidth() {
        return width;
    }

    public int getHeight() {
        return height;
    }

    public double getYaw() {
        return yaw;
    }

    public double getPitch() {
        return pitch;
    }

    public double getDist() {
        return dist;
    }

    public double focal() {
        return height / (2.0 * Math.tan(Math.toRadians(fovDeg) * 0.5));
    }

    public void updateBasis() {
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);
        double sy = Math.sin(yaw);
        double cy = Math.cos(yaw);

        eye.set(
            target.x + dist * (-sy * cp),
            target.y + dist * sp,
            target.z + dist * (-cy * cp)
        );
        fwd.set(target).sub(eye).normalize();
        worldUp.cross(fwd, right).normalize();
        fwd.cross(right, up).normalize();
    }

    public void getBasis(Vec3 outRight, Vec3 outUp, Vec3 outFwd) {
        outRight.set(right);
        outUp.set(up);
        outFwd.set(fwd);
    }

    public boolean project(Vec3 p, double[] out) {
        double dx = p.x - eye.x;
        double dy = p.y - eye.y;
        double dz = p.z - eye.z;
        double depth = dx * fwd.x + dy * fwd.y + dz * fwd.z;
        if (depth < 0.1) {
            return false;
        }
        double f = focal();
        double rx = dx * right.x + dy * right.y + dz * right.z;
        double uy = dx * up.x + dy * up.y + dz * up.z;
        out[0] = width * 0.5 + f * rx / depth;
        out[1] = height * 0.5 - f * uy / depth;
        out[2] = depth;
        return true;
    }

    public boolean clipLine(Vec3 a, Vec3 b, double[] out6) {
        final double zNear = 0.1;
        double dax = a.x - eye.x, day = a.y - eye.y, daz = a.z - eye.z;
        double dbx = b.x - eye.x, dby = b.y - eye.y, dbz = b.z - eye.z;
        double za = dax * fwd.x + day * fwd.y + daz * fwd.z;
        double zb = dbx * fwd.x + dby * fwd.y + dbz * fwd.z;

        if (za < zNear && zb < zNear) {
            return false;
        }

        double ax = a.x, ay = a.y, az = a.z;
        double bx = b.x, by = b.y, bz = b.z;
        if (za < zNear) {
            double t = (zNear - za) / (zb - za);
            ax = a.x + t * (b.x - a.x);
            ay = a.y + t * (b.y - a.y);
            az = a.z + t * (b.z - a.z);
        } else if (zb < zNear) {
            double t = (zNear - zb) / (za - zb);
            bx = b.x + t * (a.x - b.x);
            by = b.y + t * (a.y - b.y);
            bz = b.z + t * (a.z - b.z);
        }

        double[] pA = new double[3];
        double[] pB = new double[3];
        if (!project(new Vec3(ax, ay, az), pA)) {
            return false;
        }
        if (!project(new Vec3(bx, by, bz), pB)) {
            return false;
        }
        out6[0] = pA[0];
        out6[1] = pA[1];
        out6[2] = pA[2];
        out6[3] = pB[0];
        out6[4] = pB[1];
        out6[5] = pB[2];
        return true;
    }

    /**
     * 对世界空间四边形执行近平面（zNear = 0.1）Sutherland-Hodgman 裁剪并投影到屏幕坐标。
     * outX / outY 长度至少为 8，返回裁剪后多边形顶点数（< 3 表示完全不可见）。
     */
    public int projectClippedQuad(Vec3[] quad4, int[] outX, int[] outY) {
        final double zNear = 0.1;
        double[] cx = new double[8];
        double[] cy = new double[8];
        double[] cz = new double[8];
        int n = 4;
        for (int i = 0; i < 4; i++) {
            double dx = quad4[i].x - eye.x;
            double dy = quad4[i].y - eye.y;
            double dz = quad4[i].z - eye.z;
            cx[i] = dx * right.x + dy * right.y + dz * right.z;
            cy[i] = dx * up.x + dy * up.y + dz * up.z;
            cz[i] = dx * fwd.x + dy * fwd.y + dz * fwd.z;
        }

        double[] ox = new double[8];
        double[] oy = new double[8];
        double[] oz = new double[8];
        int outN = 0;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            boolean inA = cz[i] >= zNear;
            boolean inB = cz[j] >= zNear;
            if (inA && inB) {
                ox[outN] = cx[j]; oy[outN] = cy[j]; oz[outN] = cz[j];
                outN++;
            } else if (inA && !inB) {
                double t = (zNear - cz[i]) / (cz[j] - cz[i]);
                ox[outN] = cx[i] + t * (cx[j] - cx[i]);
                oy[outN] = cy[i] + t * (cy[j] - cy[i]);
                oz[outN] = zNear;
                outN++;
            } else if (!inA && inB) {
                double t = (zNear - cz[i]) / (cz[j] - cz[i]);
                ox[outN] = cx[i] + t * (cx[j] - cx[i]);
                oy[outN] = cy[i] + t * (cy[j] - cy[i]);
                oz[outN] = zNear;
                outN++;
                ox[outN] = cx[j]; oy[outN] = cy[j]; oz[outN] = cz[j];
                outN++;
            }
        }

        if (outN < 3) {
            return 0;
        }
        double f = focal();
        double halfW = width * 0.5;
        double halfH = height * 0.5;
        for (int i = 0; i < outN; i++) {
            outX[i] = (int) Math.round(halfW + f * ox[i] / oz[i]);
            outY[i] = (int) Math.round(halfH - f * oy[i] / oz[i]);
        }
        return outN;
    }

    public Vec3 screenToGround(int sx, int sy) {
        double f = focal();
        double nx = (sx - width * 0.5) / f;
        double ny = (height * 0.5 - sy) / f;
        double dx = fwd.x + right.x * nx + up.x * ny;
        double dy = fwd.y + right.y * nx + up.y * ny;
        double dz = fwd.z + right.z * nx + up.z * ny;
        if (Math.abs(dy) < 1e-6) {
            return null;
        }
        double t = -eye.y / dy;
        if (t <= 0.0) {
            return null;
        }
        return new Vec3(eye.x + dx * t, 0.0, eye.z + dz * t);
    }

    static String detailFor(int levelIndex) {
        return switch (levelIndex) {
            case 2 -> "骨牌特写";
            case 3 -> "软墙特写";
            default -> "水池特写";
        };
    }

    /** 按钮、数字 4 和离线截图共用这一入口。 */
    public void setSceneView(int levelIndex,int view) {
        setPreset(view);
        if(presetIndex!=3) return;
        detailName=detailFor(levelIndex);
        if (levelIndex==2) {
            target.set(0,0.76,12.00);
            yaw=-1.00;
            pitch=0.29;
            dist=5.82;
        } else if(levelIndex==3) {
            target.set(0,0.91,10.80);
            yaw=-0.52;
            pitch=0.20;
            dist=5.5;
        }
        updateBasis();
    }

    public void setPreset(int idx) {
        detailName=PRESET_NAMES[3];
        presetIndex = Math.max(0, Math.min(PRESET_NAMES.length - 1, idx));
        if (presetIndex == 0) {
            target.set(0.0, 1.4, 6.8);
            yaw = 0.0;
            pitch = 0.27;
            dist = 15.8;
        } else if (presetIndex == 1) {
            target.set(0.0, 2.0, 10.5);
            yaw = -Math.PI * 0.5;
            pitch = 0.14;
            dist = 24.0;
        } else if (presetIndex == 2) {
            target.set(0.0, 0.0, 10.5);
            yaw = -0.35;
            pitch = 1.02;
            dist = 31.0;
        } else {
            target.set(0.0, 1.25, 16.0);
            yaw = -0.42;
            pitch = 0.24;
            dist = 6.2;
        }
        updateBasis();
    }

    public void frameExperiment() {
        setPreset(0);
        target.set(0, 1.65, 9.0);
        pitch = 0.12;
        dist = 6.6;
        updateBasis();
    }

    public void orbit(double dx, double dy) {
        yaw += dx * 0.008;
        pitch = Math.max(0.05, Math.min(1.45, pitch + dy * 0.008));
        updateBasis();
    }

    public void zoom(int wheelRotation) {
        double step = Math.max(0.45, dist * 0.12);
        dist = Math.max(2.2, Math.min(45.0, dist + wheelRotation * step));
        updateBasis();
    }

    public void pan(double screenDx, double screenDy) {
        double scale = dist * 0.002;
        double fLen = Math.hypot(fwd.x, fwd.z);
        double fx = (fLen > 1e-6) ? fwd.x / fLen : 0.0;
        double fz = (fLen > 1e-6) ? fwd.z / fLen : 1.0;

        target.x -= right.x * screenDx * scale - fx * screenDy * scale;
        target.z -= right.z * screenDx * scale - fz * screenDy * scale;
        clampTarget();
        updateBasis();
    }

    public void panWorld(double forward, double strafe) {
        double fLen = Math.hypot(fwd.x, fwd.z);
        double fx = (fLen > 1e-6) ? fwd.x / fLen : 0.0;
        double fz = (fLen > 1e-6) ? fwd.z / fLen : 1.0;
        target.x += fx * forward + right.x * strafe;
        target.z += fz * forward + right.z * strafe;
        clampTarget();
        updateBasis();
    }

    public void followPoint(Vec3 p, double alpha) {
        target.x += (p.x - target.x) * alpha;
        target.y += (Math.max(0.5, p.y) - target.y) * alpha;
        target.z += (p.z - target.z) * alpha;
        dist += (7.5 - dist) * (alpha * 0.5);
        clampTarget();
        updateBasis();
    }

    private void clampTarget() {
        target.x = Math.max(-10.0, Math.min(10.0, target.x));
        target.y = Math.max(0.0, Math.min(6.0, target.y));
        target.z = Math.max(-3.0, Math.min(23.0, target.z));
    }

    public Vec3 getTarget() {
        return target;
    }

    public int getPresetIndex() {
        return presetIndex;
    }

    public String getPresetName() {
        return presetIndex==3 ? detailName : PRESET_NAMES[presetIndex];
    }
}
