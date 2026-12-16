package com.slingshot3d;

import java.awt.Color;
import java.util.List;

/**
 * 理想三维弹性软块：由 2×2×2=8 个质点与 28 条结构/剪切/体对角弹簧组成，呈现受击凹陷、回弹与应变着色。
 */
public class ElasticSoftBlock extends PhysicalEntity3D {
    public static final int NODE_COUNT = 8;
    public static final int SPRING_COUNT = 28;
    public static final double SIDE = 0.8;
    public static final double NODE_MASS = 0.5;
    public static final double RN = 0.08;
    private static final double MAX_SPEED = 40.0;

    public static final int[][] FACES = {
        {0, 1, 3, 2}, // -Z
        {4, 5, 7, 6}, // +Z
        {0, 4, 6, 2}, // -X
        {1, 5, 7, 3}, // +X
        {0, 1, 5, 4}, // -Y
        {2, 3, 7, 6}  // +Y
    };

    public final double[] px = new double[NODE_COUNT];
    public final double[] py = new double[NODE_COUNT];
    public final double[] pz = new double[NODE_COUNT];
    public final double[] vx = new double[NODE_COUNT];
    public final double[] vy = new double[NODE_COUNT];
    public final double[] vz = new double[NODE_COUNT];
    private final double[] fx = new double[NODE_COUNT];
    private final double[] fy = new double[NODE_COUNT];
    private final double[] fz = new double[NODE_COUNT];

    public final int[] sa = new int[SPRING_COUNT];
    public final int[] sb = new int[SPRING_COUNT];
    public final double[] rest = new double[SPRING_COUNT];
    public final double[] k = new double[SPRING_COUNT];
    public final double[] c = new double[SPRING_COUNT];

    private final Color restColor;

    public ElasticSoftBlock(double cx, double cy, double cz) {
        this(cx,cy,cz,0);
    }

    ElasticSoftBlock(double cx, double cy, double cz, int colorIndex) {
        super(cx, cy, cz, NODE_COUNT * NODE_MASS, 0.45, 0.35);
        restColor=SceneColors.soft(colorIndex);
        double half = SIDE * 0.5;
        for (int kk = 0; kk < 2; kk++) {
            for (int j = 0; j < 2; j++) {
                for (int i = 0; i < 2; i++) {
                    int idx = i + 2 * j + 4 * kk;
                    px[idx] = cx + (i == 0 ? -half : half);
                    py[idx] = cy + (j == 0 ? -half : half);
                    pz[idx] = cz + (kk == 0 ? -half : half);
                }
            }
        }

        int s = 0;
        for (int a = 0; a < NODE_COUNT; a++) {
            int ai = a & 1, aj = (a >> 1) & 1, ak = (a >> 2) & 1;
            for (int b = a + 1; b < NODE_COUNT; b++) {
                int bi = b & 1, bj = (b >> 1) & 1, bk = (b >> 2) & 1;
                int diff = Math.abs(ai - bi) + Math.abs(aj - bj) + Math.abs(ak - bk);
                sa[s] = a;
                sb[s] = b;
                if (diff == 1) {
                    rest[s] = SIDE;
                    k[s] = 600.0;
                    c[s] = 2.0;
                } else if (diff == 2) {
                    rest[s] = SIDE * Math.sqrt(2.0);
                    k[s] = 400.0;
                    c[s] = 1.5;
                } else {
                    rest[s] = SIDE * Math.sqrt(3.0);
                    k[s] = 300.0;
                    c[s] = 1.0;
                }
                s++;
            }
        }
        syncCenter();
    }

    private void syncCenter() {
        double sx = 0, sy = 0, sz = 0;
        double svx = 0, svy = 0, svz = 0;
        for (int i = 0; i < NODE_COUNT; i++) {
            sx += px[i]; sy += py[i]; sz += pz[i];
            svx += vx[i]; svy += vy[i]; svz += vz[i];
        }
        double invN = 1.0 / NODE_COUNT;
        pos.set(sx * invN, sy * invN, sz * invN);
        vel.set(svx * invN, svy * invN, svz * invN);
    }

    public void syncCenterPublic() {
        syncCenter();
    }

    /**
     * 计算当前变形/旋转状态下 6 个外表面的真实中心坐标与单位外法向（零对象分配）。
     */
    public void computeFacePlanes(double[] outCenter18, double[] outNormal18) {
        syncCenter();
        for (int f = 0; f < 6; f++) {
            int i0 = FACES[f][0];
            int i1 = FACES[f][1];
            int i2 = FACES[f][2];
            int i3 = FACES[f][3];
            double fcx = 0.25 * (px[i0] + px[i1] + px[i2] + px[i3]);
            double fcy = 0.25 * (py[i0] + py[i1] + py[i2] + py[i3]);
            double fcz = 0.25 * (pz[i0] + pz[i1] + pz[i2] + pz[i3]);

            double d1x = px[i2] - px[i0], d1y = py[i2] - py[i0], d1z = pz[i2] - pz[i0];
            double d2x = px[i3] - px[i1], d2y = py[i3] - py[i1], d2z = pz[i3] - pz[i1];
            double nx = d1y * d2z - d1z * d2y;
            double ny = d1z * d2x - d1x * d2z;
            double nz = d1x * d2y - d1y * d2x;
            double len = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1e-9) {
                double inv = 1.0 / len;
                nx *= inv; ny *= inv; nz *= inv;
            } else {
                nx = 0.0; ny = 1.0; nz = 0.0;
            }
            if (nx * (fcx - pos.x) + ny * (fcy - pos.y) + nz * (fcz - pos.z) < 0.0) {
                nx = -nx; ny = -ny; nz = -nz;
            }
            int off = f * 3;
            outCenter18[off] = fcx;
            outCenter18[off + 1] = fcy;
            outCenter18[off + 2] = fcz;
            outNormal18[off] = nx;
            outNormal18[off + 1] = ny;
            outNormal18[off + 2] = nz;
        }
    }

    @Override
    public void update(double h, double g) {
        for (int i = 0; i < NODE_COUNT; i++) {
            fx[i] = 0.0;
            fy[i] = NODE_MASS * g;
            fz[i] = 0.0;
        }

        for (int s = 0; s < SPRING_COUNT; s++) {
            int a = sa[s];
            int b = sb[s];
            double dx = px[b] - px[a];
            double dy = py[b] - py[a];
            double dz = pz[b] - pz[a];
            double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (len < 1e-8) {
                continue;
            }
            double invL = 1.0 / len;
            double nx = dx * invL;
            double ny = dy * invL;
            double nz = dz * invL;
            double dvn = (vx[b] - vx[a]) * nx + (vy[b] - vy[a]) * ny + (vz[b] - vz[a]) * nz;
            double fMag = k[s] * (len - rest[s]) + c[s] * dvn;

            double ffx = fMag * nx;
            double ffy = fMag * ny;
            double ffz = fMag * nz;
            fx[a] += ffx; fy[a] += ffy; fz[a] += ffz;
            fx[b] -= ffx; fy[b] -= ffy; fz[b] -= ffz;
        }

        double invM = 1.0 / NODE_MASS;
        double minX = PhysicsWorld.MIN_X + RN, maxX = PhysicsWorld.MAX_X - RN;
        double minZ = PhysicsWorld.MIN_Z + RN, maxZ = PhysicsWorld.MAX_Z - RN;
        double maxY = PhysicsWorld.MAX_Y - RN;

        for (int i = 0; i < NODE_COUNT; i++) {
            vx[i] += fx[i] * invM * h;
            vy[i] += fy[i] * invM * h;
            vz[i] += fz[i] * invM * h;

            double spd = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
            if (spd > MAX_SPEED) {
                double sc = MAX_SPEED / spd;
                vx[i] *= sc; vy[i] *= sc; vz[i] *= sc;
            }

            px[i] += vx[i] * h;
            py[i] += vy[i] * h;
            pz[i] += vz[i] * h;

            if (py[i] < RN) {
                py[i] = RN;
                if (vy[i] < 0.0) {
                    vy[i] = (Math.abs(vy[i]) < 0.3) ? 0.0 : (-vy[i] * 0.45);
                }
                vx[i] *= 0.9;
                vz[i] *= 0.9;
            }
            if (px[i] < minX) { px[i] = minX; if (vx[i] < 0) vx[i] = -vx[i] * 0.45; }
            if (px[i] > maxX) { px[i] = maxX; if (vx[i] > 0) vx[i] = -vx[i] * 0.45; }
            if (pz[i] < minZ) { pz[i] = minZ; if (vz[i] < 0) vz[i] = -vz[i] * 0.45; }
            if (pz[i] > maxZ) { pz[i] = maxZ; if (vz[i] > 0) vz[i] = -vz[i] * 0.45; }
            if (py[i] > maxY) { py[i] = maxY; if (vy[i] > 0) vy[i] = -vy[i] * 0.45; }
        }

        // 结构棱长安全夹紧 [0.6, 1.4] * L0
        for (int s = 0; s < SPRING_COUNT; s++) {
            if (k[s] < 550.0) {
                continue; // 仅对 12 条结构棱执行长度保险
            }
            int a = sa[s];
            int b = sb[s];
            double dx = px[b] - px[a];
            double dy = py[b] - py[a];
            double dz = pz[b] - pz[a];
            double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double lo = 0.6 * rest[s];
            double hi = 1.4 * rest[s];
            if (len > 1e-8 && (len < lo || len > hi)) {
                double target = Math.max(lo, Math.min(hi, len));
                double corr = 0.5 * (target - len) / len;
                px[a] -= dx * corr; py[a] -= dy * corr; pz[a] -= dz * corr;
                px[b] += dx * corr; py[b] += dy * corr; pz[b] += dz * corr;
            }
        }

        syncCenter();
    }

    public void nearestNodes(double nx, double ny, double nz, int[] out4) {
        double[] scores = new double[NODE_COUNT];
        int[] order = new int[NODE_COUNT];
        for (int i = 0; i < NODE_COUNT; i++) {
            scores[i] = px[i] * nx + py[i] * ny + pz[i] * nz;
            order[i] = i;
        }
        // 选出前 4 个最大投影节点
        for (int i = 0; i < 4; i++) {
            int best = i;
            for (int j = i + 1; j < NODE_COUNT; j++) {
                if (scores[order[j]] > scores[order[best]]) {
                    best = j;
                }
            }
            int tmp = order[i];
            order[i] = order[best];
            order[best] = tmp;
            out4[i] = order[i];
        }
    }

    public void patchVelocity(int[] idx4, Vec3 out) {
        double svx = 0, svy = 0, svz = 0;
        for (int i = 0; i < 4; i++) {
            int n = idx4[i];
            svx += vx[n]; svy += vy[n]; svz += vz[n];
        }
        out.set(svx * 0.25, svy * 0.25, svz * 0.25);
    }

    public void applyPatchImpulse(int[] idx4, double ppx, double ppy, double ppz) {
        double dvx = (ppx * 0.25) / NODE_MASS;
        double dvy = (ppy * 0.25) / NODE_MASS;
        double dvz = (ppz * 0.25) / NODE_MASS;
        for (int i = 0; i < 4; i++) {
            int n = idx4[i];
            vx[n] += dvx;
            vy[n] += dvy;
            vz[n] += dvz;
        }
        syncCenter();
    }

    public void movePatch(int[] idx4, double dx, double dy, double dz) {
        for (int i = 0; i < 4; i++) {
            int n = idx4[i];
            px[n] += dx;
            py[n] += dy;
            pz[n] += dz;
        }
        syncCenter();
    }

    public void bounds(double[] out6) {
        double minX = px[0], maxX = px[0];
        double minY = py[0], maxY = py[0];
        double minZ = pz[0], maxZ = pz[0];
        for (int i = 1; i < NODE_COUNT; i++) {
            if (px[i] < minX) minX = px[i];
            if (px[i] > maxX) maxX = px[i];
            if (py[i] < minY) minY = py[i];
            if (py[i] > maxY) maxY = py[i];
            if (pz[i] < minZ) minZ = pz[i];
            if (pz[i] > maxZ) maxZ = pz[i];
        }
        out6[0] = minX - RN; out6[1] = minY - RN; out6[2] = minZ - RN;
        out6[3] = maxX + RN; out6[4] = maxY + RN; out6[5] = maxZ + RN;
    }

    @Override
    public void applyImpulse(double ppx, double ppy, double ppz) {
        double dvx = (ppx / NODE_COUNT) / NODE_MASS;
        double dvy = (ppy / NODE_COUNT) / NODE_MASS;
        double dvz = (ppz / NODE_COUNT) / NODE_MASS;
        for (int i = 0; i < NODE_COUNT; i++) {
            vx[i] += dvx;
            vy[i] += dvy;
            vz[i] += dvz;
        }
        syncCenter();
    }

    @Override
    public void translate(double dx, double dy, double dz) {
        for (int i = 0; i < NODE_COUNT; i++) {
            px[i] += dx;
            py[i] += dy;
            pz[i] += dz;
        }
        syncCenter();
    }

    @Override
    public double kineticEnergy() {
        double ke = 0.0;
        for (int i = 0; i < NODE_COUNT; i++) {
            ke += 0.5 * NODE_MASS * (vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
        }
        return ke;
    }

    public double elasticEnergy() {
        double ee = 0.0;
        for (int s = 0; s < SPRING_COUNT; s++) {
            int a = sa[s], b = sb[s];
            double dx = px[b] - px[a];
            double dy = py[b] - py[a];
            double dz = pz[b] - pz[a];
            double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double ext = len - rest[s];
            ee += 0.5 * k[s] * ext * ext;
        }
        return ee;
    }

    public double maxStrain() {
        double max = 0.0;
        for (int s = 0; s < SPRING_COUNT; s++) {
            int a = sa[s], b = sb[s];
            double dx = px[b] - px[a];
            double dy = py[b] - py[a];
            double dz = pz[b] - pz[a];
            double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double st = Math.abs(len / rest[s] - 1.0);
            if (st > max) {
                max = st;
            }
        }
        return max;
    }

    @Override
    public boolean isFinite() {
        if (!super.isFinite()) {
            return false;
        }
        for (int i = 0; i < NODE_COUNT; i++) {
            if (!Double.isFinite(px[i]) || !Double.isFinite(py[i]) || !Double.isFinite(pz[i])
                || !Double.isFinite(vx[i]) || !Double.isFinite(vy[i]) || !Double.isFinite(vz[i])) {
                return false;
            }
        }
        return true;
    }

    @Override
    public double boundingRadius() {
        double maxR = 0.8;
        for (int i = 0; i < NODE_COUNT; i++) {
            double dx = px[i] - pos.x;
            double dy = py[i] - pos.y;
            double dz = pz[i] - pos.z;
            double r = Math.sqrt(dx * dx + dy * dy + dz * dz) + RN;
            if (r > maxR) {
                maxR = r;
            }
        }
        return maxR;
    }

    @Override
    public double shadowRadius() {
        return 0.6;
    }

    @Override
    public String typeName() {
        return "弹性软块";
    }

    private Color strainColor(double eps) {
        Color target = eps<0 ? new Color(0x555FD9) : new Color(0xFF627F);
        return SceneColors.mix(restColor,target,Math.abs(eps)/0.25);
    }

    @Override
    public void collectFaces(List<Face3D> out, Camera3D cam) {
        Vec3[] pts = new Vec3[NODE_COUNT];
        for (int i = 0; i < NODE_COUNT; i++) {
            pts[i] = new Vec3(px[i], py[i], pz[i]);
        }

        Vec3 d1 = new Vec3();
        Vec3 d2 = new Vec3();
        Vec3 n = new Vec3();
        for (int f = 0; f < 6; f++) {
            int i0 = FACES[f][0], i1 = FACES[f][1], i2 = FACES[f][2], i3 = FACES[f][3];
            Vec3 p0 = pts[i0], p1 = pts[i1], p2 = pts[i2], p3 = pts[i3];
            d1.set(p2).sub(p0);
            d2.set(p3).sub(p1);
            d1.cross(d2, n).normalize();
            double fcX = 0.25 * (p0.x + p1.x + p2.x + p3.x) - pos.x;
            double fcY = 0.25 * (p0.y + p1.y + p2.y + p3.y) - pos.y;
            double fcZ = 0.25 * (p0.z + p1.z + p2.z + p3.z) - pos.z;
            if (n.x * fcX + n.y * fcY + n.z * fcZ < 0.0) {
                n.scale(-1.0);
            }
            double avgEps = 0.25 * (
                (p0.distance(p1) / SIDE - 1.0)
                + (p1.distance(p2) / SIDE - 1.0)
                + (p2.distance(p3) / SIDE - 1.0)
                + (p3.distance(p0) / SIDE - 1.0)
            );
            Color base = tintUnderwater(strainColor(avgEps), submergedRatio);
            // 只描可见面的边线，防止背面和相邻块的棱线穿透表面。
            Face3D.addQuad(out, cam, p0, p1, p2, p3, n.x, n.y, n.z, base,
                    SceneColors.mix(base,Color.WHITE,0.50),true);
        }
    }
}
