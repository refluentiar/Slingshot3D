package com.slingshot3d;

import java.awt.Color;
import java.awt.Graphics2D;
import java.util.List;

/**
 * 三维流体水池与 SPH 粒子流体系统：
 * - 基于 SpatialHashGrid3D 加速局部邻域密度与压力排斥求解
 * - 无空气墙约束：飞越池壁的水花自由沿抛物线向外飞散并落地散落，超时静默回流守恒
 * - 集成 240 个预分配飞沫微粒与速度拖尾、10x8 波浪水面与扩散涟漪环
 */
public class FluidPool3D extends PhysicalEntity3D {
    public static final double PARTICLE_RADIUS = 0.12;
    public static final double PARTICLE_MASS = 0.10;
    public static final double H_SPH = 0.35;
    public static final double H2 = H_SPH * H_SPH;
    public static final double WATER_DENSITY = 25.0;

    private static final double POLY6 = 315.0 / (64.0 * Math.PI * Math.pow(H_SPH, 9));
    private static final double SPIKY_GRAD = 45.0 / (Math.PI * Math.pow(H_SPH, 6));
    private static final double REST_DENSITY = 4.2;
    private static final double GAS_K = 18.0;
    private static final double XSPH_EPS = 0.08;
    private static final double MAX_ACCEL = 120.0;
    private static final double MAX_SPEED = 14.0;
    private static final double WALL_THICK = 0.14;
    private static final int MAX_RIPPLES = 8;
    private static final int MAX_SPRAY = 240;

    public final double minX, maxX, minZ, maxZ;
    public final double waterY;
    public final double wallHeight;
    public final int particleCount;

    public final double[] px, py, pz;
    public final double[] vx, vy, vz;
    public final double[] restY;
    public final double[] outsideTimer;
    private final double[] rho;
    private final double[] pressure;
    private final double[] ax, ay, az;
    private final double[] dvx, dvy, dvz;
    // 密度和作用力使用同一批邻居对，普通帧复用缓冲，密集堆积时按需扩容。
    private int[] pairA, pairB;
    private double[] pairR2;
    private int pairCount;

    // 预分配轻量飞沫微粒缓冲（零分配）
    private final double[] spX = new double[MAX_SPRAY];
    private final double[] spY = new double[MAX_SPRAY];
    private final double[] spZ = new double[MAX_SPRAY];
    private final double[] spVx = new double[MAX_SPRAY];
    private final double[] spVy = new double[MAX_SPRAY];
    private final double[] spVz = new double[MAX_SPRAY];
    private final double[] spLife = new double[MAX_SPRAY];
    private final double[] spMaxLife = new double[MAX_SPRAY];
    private final double[] spSize = new double[MAX_SPRAY];
    private int sprayCursor = 0;
    private long spraySeed = 918273L;

    public final SpatialHashGrid3D grid;

    private final double[] ripX = new double[MAX_RIPPLES];
    private final double[] ripZ = new double[MAX_RIPPLES];
    private final double[] ripAmp = new double[MAX_RIPPLES];
    private final double[] ripAge = new double[MAX_RIPPLES];
    private int ripCursor = 0;

    private double waveClock = 0.0;
    private double sprayCooldown = 0.0;
    public double avgSpeed = 0.0;
    public int airborneCount = 0;
    public int activeSprayCount = 0;
    public String statusText = "平静";

    public FluidPool3D(double minX, double maxX, double minZ, double maxZ,
                       double waterY, double wallHeight, int particleCount) {
        super(0.5 * (minX + maxX), 0.5 * waterY, 0.5 * (minZ + maxZ), 0.0, 0.2, 0.1);
        this.minX = minX;
        this.maxX = maxX;
        this.minZ = minZ;
        this.maxZ = maxZ;
        this.waterY = waterY;
        this.wallHeight = wallHeight;
        this.particleCount = particleCount;

        this.px = new double[particleCount];
        this.py = new double[particleCount];
        this.pz = new double[particleCount];
        this.vx = new double[particleCount];
        this.vy = new double[particleCount];
        this.vz = new double[particleCount];
        this.restY = new double[particleCount];
        this.outsideTimer = new double[particleCount];
        this.rho = new double[particleCount];
        this.pressure = new double[particleCount];
        this.ax = new double[particleCount];
        this.ay = new double[particleCount];
        this.az = new double[particleCount];
        this.dvx = new double[particleCount];
        this.dvy = new double[particleCount];
        this.dvz = new double[particleCount];

        int capacity = Math.max(16, particleCount * 4);
        pairA = new int[capacity];
        pairB = new int[capacity];
        pairR2 = new double[capacity];
        this.grid = new SpatialHashGrid3D(H_SPH, particleCount);
        initParticles();
    }

    private void initParticles() {
        double spanX = (maxX - minX) - 2.0 * PARTICLE_RADIUS;
        double spanZ = (maxZ - minZ) - 2.0 * PARTICLE_RADIUS;
        int nx = Math.max(1, (int) Math.round(Math.sqrt(particleCount * spanX / Math.max(0.5, spanZ) / 3.0)));
        int nz = Math.max(1, (int) Math.ceil((double) particleCount / (3.0 * nx)));

        int idx = 0;
        long seed = 1337L;
        for (int i = 0; i < particleCount; i++) {
            seed = (seed * 6364136223846793005L + 1442695040888963407L);
            double jx = ((seed >>> 16) & 0xFF) / 255.0 - 0.5;
            seed = (seed * 6364136223846793005L + 1442695040888963407L);
            double jz = ((seed >>> 16) & 0xFF) / 255.0 - 0.5;
            seed = (seed * 6364136223846793005L + 1442695040888963407L);
            double jy = ((seed >>> 16) & 0xFF) / 255.0;

            double frac = (double) i / particleCount;
            double y;
            if (frac < 0.25) {
                y = 0.25 + jy * 0.47;
            } else if (frac < 0.55) {
                y = 0.72 + jy * 0.36;
            } else {
                y = 1.08 + jy * Math.max(0.05, waterY - 1.12);
            }

            int layerIdx = idx % (nx * nz);
            int ix = layerIdx % nx;
            int iz = layerIdx / nx;
            double x = minX + PARTICLE_RADIUS + ((ix + 0.5 + jx * 0.6) / nx) * spanX;
            double z = minZ + PARTICLE_RADIUS + ((iz + 0.5 + jz * 0.6) / nz) * spanZ;
            x = clamp(x, minX + PARTICLE_RADIUS, maxX - PARTICLE_RADIUS);
            z = clamp(z, minZ + PARTICLE_RADIUS, maxZ - PARTICLE_RADIUS);

            px[i] = x;
            py[i] = y;
            pz[i] = z;
            restY[i] = y;
            outsideTimer[i] = 0.0;
            vx[i] = 0.0;
            vy[i] = 0.0;
            vz[i] = 0.0;
            idx++;
        }
        rebuildGrid();
    }

    public void rebuildGrid() {
        grid.clear();
        for (int i = 0; i < particleCount; i++) {
            grid.insert(i, px[i], py[i], pz[i]);
        }
    }

    public void addRipple(double x, double z, double amp) {
        if (x < minX - 0.5 || x > maxX + 0.5 || z < minZ - 0.5 || z > maxZ + 0.5) {
            return;
        }
        ripX[ripCursor] = x;
        ripZ[ripCursor] = z;
        ripAmp[ripCursor] = Math.min(0.28, amp);
        ripAge[ripCursor] = 0.001;
        ripCursor = (ripCursor + 1) % MAX_RIPPLES;
    }

    public double waveHeight(double x, double z) {
        double h = 0.025 * Math.sin(x * 1.4 + waveClock * 2.2) * Math.cos(z * 1.3 - waveClock * 1.7);
        for (int r = 0; r < MAX_RIPPLES; r++) {
            double age = ripAge[r];
            if (age <= 0.0 || age > 3.5) {
                continue;
            }
            double d = Math.hypot(x - ripX[r], z - ripZ[r]);
            double front = age * 3.2;
            double diff = d - front;
            double env = Math.exp(-age * 1.2) * Math.exp(-diff * diff * 1.6);
            h += ripAmp[r] * env * Math.cos(diff * 5.0);
        }
        return h;
    }

    private double nextRand() {
        spraySeed = spraySeed * 6364136223846793005L + 1442695040888963407L;
        return ((spraySeed >>> 16) & 0xFFFF) / 65535.0;
    }

    public void emitSpray(double cx, double cy, double cz, double impactSpd, int count) {
        double clampSpd = Math.min(14.0, impactSpd);
        for (int i = 0; i < count; i++) {
            int slot = sprayCursor;
            sprayCursor = (sprayCursor + 1) % MAX_SPRAY;
            double ang = (2.0 * Math.PI * i) / count + (nextRand() - 0.5) * 0.45;
            double rad = 0.12 + nextRand() * 0.25;
            double vr = (1.6 + nextRand() * 3.8) * (0.45 + 0.07 * clampSpd);
            double vy0 = (2.2 + nextRand() * 4.5) * (0.45 + 0.06 * clampSpd);

            spX[slot] = cx + Math.cos(ang) * rad;
            spY[slot] = Math.max(waterY + 0.03, cy);
            spZ[slot] = cz + Math.sin(ang) * rad;
            spVx[slot] = Math.cos(ang) * vr;
            spVy[slot] = vy0;
            spVz[slot] = Math.sin(ang) * vr;
            double life = 0.70 + nextRand() * 0.65;
            spLife[slot] = life;
            spMaxLife[slot] = life;
            spSize[slot] = 0.04 + nextRand() * 0.045;
        }
    }

    @Override
    public boolean isStatic() {
        return true;
    }

    private void addPair(int i, int j, double r2) {
        if (pairCount == pairA.length) {
            int n = pairCount * 2;
            pairA = java.util.Arrays.copyOf(pairA, n);
            pairB = java.util.Arrays.copyOf(pairB, n);
            pairR2 = java.util.Arrays.copyOf(pairR2, n);
        }
        pairA[pairCount] = i;
        pairB[pairCount] = j;
        pairR2[pairCount++] = r2;
    }

    // 1. 自贡献单独处理。只查自身格和按 (z,y,x) 排序较大的 13 个格。
    private void accumulateDensity() {
        pairCount = 0;
        java.util.Arrays.fill(rho, PARTICLE_MASS * POLY6 * H2 * H2 * H2);
        for (int i = 0; i < particleCount; i++) {
            int cx = grid.cell(px[i]), cy = grid.cell(py[i]), cz = grid.cell(pz[i]);
            for (int z = cz; z <= cz + 1; z++) {
                for (int y = z == cz ? cy : cy - 1; y <= cy + 1; y++) {
                    int startX = z == cz && y == cy ? cx : cx - 1;
                    for (int x = startX; x <= cx + 1; x++) {
                        boolean same = x == cx && y == cy && z == cz;
                        int head = grid.head[SpatialHashGrid3D.hash(x, y, z)];
                        for (int j = head; j != -1; j = grid.next[j]) {
                            if ((same && j <= i) || !grid.inCell(j, x, y, z)) continue;
                            double rx = px[i] - px[j], ry = py[i] - py[j], rz = pz[i] - pz[j];
                            double r2 = rx * rx + ry * ry + rz * rz;
                            if (r2 >= H2) continue;
                            double diff = H2 - r2;
                            double density = PARTICLE_MASS * POLY6 * diff * diff * diff;
                            rho[i] += density;
                            rho[j] += density;
                            if (r2 > 1e-10) addPair(i, j, r2);
                        }
                    }
                }
            }
        }
        for (int i = 0; i < particleCount; i++) {
            rho[i] = Math.max(REST_DENSITY * 0.5, rho[i]);
            pressure[i] = GAS_K * Math.max(0.0, rho[i] - REST_DENSITY);
        }
    }

    // 2. 等质量粒子对的压力和速度平滑项大小相同、方向相反。
    private void accumulateForces() {
        for (int i = 0; i < particleCount; i++) {
            ax[i] = ay[i] = az[i] = dvx[i] = dvy[i] = dvz[i] = 0;
        }
        for (int k = 0; k < pairCount; k++) {
            int i = pairA[k], j = pairB[k];
            double r = Math.sqrt(pairR2[k]), hr = H_SPH - r;
            double f = PARTICLE_MASS * 0.5 * (pressure[i] + pressure[j])
                * SPIKY_GRAD * hr * hr / (rho[i] * rho[j] * r);
            double fx = f * (px[i] - px[j]), fy = f * (py[i] - py[j]), fz = f * (pz[i] - pz[j]);
            ax[i] += fx; ay[i] += fy; az[i] += fz;
            ax[j] -= fx; ay[j] -= fy; az[j] -= fz;
            double d = H2 - pairR2[k];
            double w = XSPH_EPS * PARTICLE_MASS * POLY6 * d * d * d / (0.5 * (rho[i] + rho[j]));
            double ux = w * (vx[j] - vx[i]), uy = w * (vy[j] - vy[i]), uz = w * (vz[j] - vz[i]);
            dvx[i] += ux; dvy[i] += uy; dvz[i] += uz;
            dvx[j] -= ux; dvy[j] -= uy; dvz[j] -= uz;
        }
        for (int i = 0; i < particleCount; i++) {
            double a2 = ax[i] * ax[i] + ay[i] * ay[i] + az[i] * az[i];
            if (a2 > MAX_ACCEL * MAX_ACCEL) {
                double scale = MAX_ACCEL / Math.sqrt(a2);
                ax[i] *= scale; ay[i] *= scale; az[i] *= scale;
            }
        }
    }

    double lastDensity(int i) { return rho[i]; }

    @Override
    public void update(double h, double g) {
        waveClock += h;
        if (sprayCooldown > 0.0) {
            sprayCooldown = Math.max(0.0, sprayCooldown - h);
        }
        for (int r = 0; r < MAX_RIPPLES; r++) {
            if (ripAge[r] > 0.0 && ripAge[r] <= 4.0) {
                ripAge[r] += h;
            }
        }

        // 更新飞沫微粒（纯重力抛体自由外溅，无空气墙阻挡）
        int aliveSpray = 0;
        for (int i = 0; i < MAX_SPRAY; i++) {
            if (spLife[i] <= 0.0) {
                continue;
            }
            spLife[i] -= h;
            if (spLife[i] <= 0.0) {
                spLife[i] = 0.0;
                continue;
            }
            spVy[i] += g * h;
            double air = Math.max(0.0, 1.0 - 0.15 * h);
            spVx[i] *= air;
            spVy[i] *= air;
            spVz[i] *= air;
            spX[i] += spVx[i] * h;
            spY[i] += spVy[i] * h;
            spZ[i] += spVz[i] * h;

            if (spY[i] < 0.04) {
                spY[i] = 0.04;
                if (spVy[i] < 0.0) {
                    spVy[i] = -spVy[i] * 0.25;
                }
                spVx[i] *= 0.6;
                spVz[i] *= 0.6;
            }
            aliveSpray++;
        }
        activeSprayCount = aliveSpray;

        rebuildGrid();

        accumulateDensity();
        accumulateForces();

        // 3. 积分与无空气墙边界约束
        double sumSpd = 0.0;
        int airborne = 0;
        double bMinX = minX + PARTICLE_RADIUS, bMaxX = maxX - PARTICLE_RADIUS;
        double bMinZ = minZ + PARTICLE_RADIUS, bMaxZ = maxZ - PARTICLE_RADIUS;
        double arenaMinX = PhysicsWorld.MIN_X + PARTICLE_RADIUS;
        double arenaMaxX = PhysicsWorld.MAX_X - PARTICLE_RADIUS;
        double arenaMinZ = PhysicsWorld.MIN_Z + PARTICLE_RADIUS;
        double arenaMaxZ = PhysicsWorld.MAX_Z - PARTICLE_RADIUS;
        double arenaMaxY = PhysicsWorld.MAX_Y - PARTICLE_RADIUS;

        for (int i = 0; i < particleCount; i++) {
            boolean wasInsideXZ = (px[i] >= minX && px[i] <= maxX && pz[i] >= minZ && pz[i] <= maxZ);

            vx[i] += ax[i] * h + dvx[i];
            vy[i] += ay[i] * h + dvy[i];
            vz[i] += az[i] * h + dvz[i];

            if (!wasInsideXZ || py[i] > waterY) {
                vy[i] += g * h;
                double air = Math.max(0.0, 1.0 - 0.12 * h);
                vx[i] *= air;
                vy[i] *= air;
                vz[i] *= air;
                if (py[i] > waterY + 0.18) {
                    airborne++;
                }
            } else {
                double targetY = restY[i] + waveHeight(px[i], pz[i]);
                vy[i] += 14.0 * (targetY - py[i]) * h;
                double dampH = Math.max(0.0, 1.0 - 1.4 * h);
                double dampV = Math.max(0.0, 1.0 - 1.8 * h);
                vx[i] *= dampH;
                vz[i] *= dampH;
                vy[i] *= dampV;
            }

            double spd = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
            if (spd > MAX_SPEED) {
                double sc = MAX_SPEED / spd;
                vx[i] *= sc;
                vy[i] *= sc;
                vz[i] *= sc;
                spd = MAX_SPEED;
            }
            sumSpd += spd;

            px[i] += vx[i] * h;
            py[i] += vy[i] * h;
            pz[i] += vz[i] * h;

            if (py[i] < PARTICLE_RADIUS) {
                py[i] = PARTICLE_RADIUS;
                if (vy[i] < 0.0) {
                    vy[i] = -vy[i] * (wasInsideXZ ? 0.35 : 0.25);
                }
                if (!wasInsideXZ) {
                    vx[i] *= 0.65;
                    vz[i] *= 0.65;
                }
            }
            if (py[i] > arenaMaxY) {
                py[i] = arenaMaxY;
                if (vy[i] > 0.0) {
                    vy[i] = -vy[i] * 0.3;
                }
            }

            if (wasInsideXZ) {
                outsideTimer[i] = 0.0;
                if (py[i] <= wallHeight) {
                    // 仅在水池壁高度以内阻挡池内粒子；飞越 wallHeight 则自由抛射出池外
                    if (px[i] < bMinX) { px[i] = bMinX; if (vx[i] < 0) vx[i] = -vx[i] * 0.35; }
                    if (px[i] > bMaxX) { px[i] = bMaxX; if (vx[i] > 0) vx[i] = -vx[i] * 0.35; }
                    if (pz[i] < bMinZ) { pz[i] = bMinZ; if (vz[i] < 0) vz[i] = -vz[i] * 0.35; }
                    if (pz[i] > bMaxZ) { pz[i] = bMaxZ; if (vz[i] > 0) vz[i] = -vz[i] * 0.35; }
                }
            } else {
                // 池外飞溅水花：自由受大场地边界约束，若低处碰到池壁外侧则向外弹开
                if (px[i] < arenaMinX) { px[i] = arenaMinX; if (vx[i] < 0) vx[i] = -vx[i] * 0.3; }
                if (px[i] > arenaMaxX) { px[i] = arenaMaxX; if (vx[i] > 0) vx[i] = -vx[i] * 0.3; }
                if (pz[i] < arenaMinZ) { pz[i] = arenaMinZ; if (vz[i] < 0) vz[i] = -vz[i] * 0.3; }
                if (pz[i] > arenaMaxZ) { pz[i] = arenaMaxZ; if (vz[i] > 0) vz[i] = -vz[i] * 0.3; }

                if (py[i] <= wallHeight) {
                    collidePointBasinWalls(px, py, pz, vx, vy, vz, i, PARTICLE_RADIUS, 0.25);
                }
                if (py[i] <= PARTICLE_RADIUS + 0.06) {
                    outsideTimer[i] += h;
                    if (outsideTimer[i] > 1.5 && spd < 1.2) {
                        px[i] = clamp(px[i], bMinX, bMaxX);
                        pz[i] = clamp(pz[i], bMinZ, bMaxZ);
                        py[i] = restY[i];
                        vx[i] = 0.0;
                        vy[i] = 0.0;
                        vz[i] = 0.0;
                        outsideTimer[i] = 0.0;
                    }
                }
            }
        }

        // 物体耦合先于下一次流体更新，必须使用积分后的粒子位置。
        rebuildGrid();
        avgSpeed = sumSpd / Math.max(1, particleCount);
        airborneCount = airborne + aliveSpray / 4;
        if (airborne >= 15 || aliveSpray >= 20 || avgSpeed > 0.85) {
            statusText = "剧烈飞溅";
        } else if (airborne >= 4 || aliveSpray >= 4 || avgSpeed > 0.25) {
            statusText = "水花飞溅";
        } else {
            statusText = "平静";
        }
    }

    public void coupleSphere(SphereProjectile s, double h, double g) {
        if (!s.launched) {
            return;
        }
        collideSphereBasinWalls(s);

        double r = s.radius;
        if (s.pos.x < minX || s.pos.x > maxX || s.pos.z < minZ || s.pos.z > maxZ) {
            return;
        }
        if (s.pos.y - r > waterY + 0.04) {
            return;
        }

        // 高弹橡胶球浅角度高速掠水打水漂
        double vh = Math.hypot(s.vel.x, s.vel.z);
        if (s.type == SphereProjectile.Type.RUBBER && s.skipCooldown <= 0.0
            && s.pos.y > waterY - 0.35 && s.vel.y < -0.5 && vh > 5.0
            && Math.abs(s.vel.y) / vh < 0.75) {
            double impactSpd = s.vel.length();
            s.vel.y = Math.abs(s.vel.y) * 0.68;
            s.vel.x *= 0.78;
            s.vel.z *= 0.78;
            s.pos.y = waterY + r * 0.5;
            s.skipCooldown = 0.18;
            addRipple(s.pos.x, s.pos.z, 0.22);
            splashNearbyParticles(s.pos.x, waterY - 0.08, s.pos.z, s.vel.x, -impactSpd, s.vel.z, impactSpd * 0.75, h);
            emitSpray(s.pos.x, waterY + 0.04, s.pos.z, impactSpd * 0.85, 20);
            return;
        }

        double sub = clamp((waterY - (s.pos.y - r)) / (2.0 * r), 0.0, 1.0);
        if (sub <= 0.0) {
            return;
        }
        s.submergedRatio = Math.max(s.submergedRatio, sub);

        double fullVol = (4.0 / 3.0) * Math.PI * r * r * r;
        double vSub = fullVol * sub * sub * (3.0 - 2.0 * sub);
        double buoyAccel = (WATER_DENSITY * vSub * Math.abs(g)) / s.mass;
        s.vel.y += buoyAccel * h;

        double spd = s.vel.length();
        double dragFactor = (1.6 * sub * spd + 1.2 * sub) / s.mass;
        double damp = Math.max(0.0, 1.0 - dragFactor * h);
        s.vel.scale(damp);

        if (spd > 1.5 && s.pos.y > waterY - 0.65) {
            addRipple(s.pos.x, s.pos.z, Math.min(0.25, spd * 0.025));
            splashNearbyParticles(s.pos.x, s.pos.y, s.pos.z, s.vel.x, s.vel.y, s.vel.z, spd, h);
            if (sprayCooldown <= 0.0 && spd > 2.2) {
                emitSpray(s.pos.x, waterY + 0.03, s.pos.z, spd, 26);
                sprayCooldown = 0.04;
            }
        }
    }

    private StaticWall[] boardWalls;

    // 四面池壁的有效形状由所有固体共用，内沿比水面边界向内收 0.02 m。
    StaticWall[] boardWalls() {
        if (boardWalls==null) {
            double x=0.5*(minX+maxX), z=0.5*(minZ+maxZ), y=0.5*wallHeight;
            double t=0.5*(WALL_THICK+0.02), d=WALL_THICK-t;
            double w=0.5*(maxX-minX)+WALL_THICK, l=0.5*(maxZ-minZ)+WALL_THICK;
            boardWalls=new StaticWall[] {
                new StaticWall(minX-d,y,z,t,y,l), new StaticWall(maxX+d,y,z,t,y,l),
                new StaticWall(x,y,minZ-d,w,y,t), new StaticWall(x,y,maxZ+d,w,y,t)
            };
        }
        return boardWalls;
    }

    // 旋转长牌用局部体积采样近似排水体积和浮心。转矩同样通过质心惯量计算。
    private final Vec3 buoyancyPoint = new Vec3(), arm = new Vec3(), torque = new Vec3(), dw = new Vec3();
    private void coupleBoard(DominoBlock b, double h, double g) {
        if (b.pos.z<minZ-1 || b.pos.z>maxZ+1 || b.pos.x<minX-1 || b.pos.x>maxX+1
            || b.bottom()>=waterY) return;
        double wet=0;
        arm.set(0,0,0);
        for (int i=0;i<4;i++) for (int j=0;j<8;j++) for (int k=0;k<2;k++) {
            Vec3 p=buoyancyPoint.set(b.pos).addScaled(b.axis[0],b.hx*(i-1.5)/2)
                .addScaled(b.axis[1],b.hy*(j-3.5)/4).addScaled(b.axis[2],b.hz*(k-0.5));
            if (p.x<minX || p.x>maxX || p.z<minZ || p.z>maxZ) continue;
            double weight=clamp(0.5+(waterY-p.y)/0.16,0,1);
            wet+=weight;
            arm.addScaled(p.sub(b.pos),weight);
        }
        if (wet<=0) return;
        arm.scale(1.0/wet);
        double f=wet/64.0;
        double lift=WATER_DENSITY*8*b.hx*b.hy*b.hz*f*Math.abs(g)*h;
        b.submergedRatio=Math.max(f,b.submergedRatio);
        b.vel.y+=lift*b.invMass;
        torque.set(-arm.z*lift,0,arm.x*lift);
        b.inverseInertia(torque,dw);
        b.spin.add(dw).scale(Math.max(0,1-3*h*f));
        double speed=b.vel.length();
        b.vel.scale(Math.max(0,1-(2+speed)*h*f));
        if (speed>1.5 && sprayCooldown<=0) {
            addRipple(b.pos.x,b.pos.z,Math.min(0.2,0.02*speed));
            splashNearbyParticles(b.pos.x,waterY,b.pos.z,b.vel.x,b.vel.y,b.vel.z,speed,h);
            emitSpray(b.pos.x,waterY+0.04,b.pos.z,speed,16);
            sprayCooldown=0.05;
        }
    }

    public void coupleBlock(RigidBlock b, double h, double g) {
        if (b instanceof DominoBlock) {
            coupleBoard((DominoBlock)b,h,g);
            return;
        }
        if (b.isStatic()) {
            return;
        }
        collideBlockBasinWalls(b);

        double oxMin = Math.max(minX, b.pos.x - b.hx);
        double oxMax = Math.min(maxX, b.pos.x + b.hx);
        double ozMin = Math.max(minZ, b.pos.z - b.hz);
        double ozMax = Math.min(maxZ, b.pos.z + b.hz);
        if (oxMax <= oxMin || ozMax <= ozMin) {
            return;
        }
        double subH = clamp(waterY - (b.pos.y - b.hy), 0.0, 2.0 * b.hy);
        if (subH <= 0.0) {
            return;
        }
        double overlapArea = (oxMax - oxMin) * (ozMax - ozMin);
        double baseArea = Math.max(1e-6, 4.0 * b.hx * b.hz);
        double subFrac = (overlapArea / baseArea) * (subH / (2.0 * b.hy));
        b.submergedRatio = Math.max(b.submergedRatio, subFrac);

        double vSub = overlapArea * subH;
        double buoyAccel = (WATER_DENSITY * vSub * Math.abs(g)) / b.mass;
        b.vel.y += buoyAccel * h;

        double spd = b.vel.length();
        double dampH = Math.max(0.0, 1.0 - (1.8 * subFrac + 0.8 * subFrac * spd) * h);
        double dampV = Math.max(0.0, 1.0 - (2.6 * subFrac + 1.1 * subFrac * Math.abs(b.vel.y)) * h);
        b.vel.x *= dampH;
        b.vel.z *= dampH;
        b.vel.y *= dampV;
        b.tiltOmega *= Math.max(0.0, 1.0 - 3.0 * subFrac * h);

        if (spd > 1.3) {
            addRipple(b.pos.x, b.pos.z, Math.min(0.22, spd * 0.025));
            splashNearbyParticles(b.pos.x, b.pos.y, b.pos.z, b.vel.x, b.vel.y, b.vel.z, spd * 0.75, h);
            if (sprayCooldown <= 0.0 && spd > 2.0) {
                emitSpray(b.pos.x, waterY + 0.04, b.pos.z, spd * 0.85, 16);
                sprayCooldown = 0.05;
            }
        }
    }

    public void coupleSoftBlock(ElasticSoftBlock soft, double h, double g) {
        collideSoftBasinWalls(soft);
        double vNode = 0.512 / ElasticSoftBlock.NODE_COUNT;
        double maxSub = 0.0;
        for (int i = 0; i < ElasticSoftBlock.NODE_COUNT; i++) {
            if (soft.px[i] < minX || soft.px[i] > maxX || soft.pz[i] < minZ || soft.pz[i] > maxZ) {
                continue;
            }
            double frac = clamp((waterY - (soft.py[i] - 0.20)) / 0.40, 0.0, 1.0);
            if (frac <= 0.0) {
                continue;
            }
            if (frac > maxSub) {
                maxSub = frac;
            }
            soft.vy[i] += (WATER_DENSITY * vNode * frac * Math.abs(g) / ElasticSoftBlock.NODE_MASS) * h;
            double spd = Math.sqrt(soft.vx[i] * soft.vx[i] + soft.vy[i] * soft.vy[i] + soft.vz[i] * soft.vz[i]);
            double damp = Math.max(0.0, 1.0 - (2.2 * frac + 1.1 * frac * spd) * h);
            soft.vx[i] *= damp;
            soft.vy[i] *= damp;
            soft.vz[i] *= damp;
            if (spd > 1.6) {
                addRipple(soft.px[i], soft.pz[i], 0.14);
                splashNearbyParticles(soft.px[i], soft.py[i], soft.pz[i], soft.vx[i], soft.vy[i], soft.vz[i], spd * 0.6, h);
            }
        }
        soft.submergedRatio = Math.max(soft.submergedRatio, maxSub);
    }

    /**
     * 有界皇冠水花耦合：将受击粒子向径向外推 + 适当上冲的目标速度平滑混合，避免每子步无上限叠加造成垂直水柱。
     */
    private void splashNearbyParticles(double sx, double sy, double sz,
                                       double svx, double svy, double svz, double impactSpd, double h) {
        final double radius = 1.25;
        final double r2Max = radius * radius;
        double crownRad = Math.min(7.5, 2.2 + impactSpd * 0.48);
        double crownUp = Math.min(8.2, 2.4 + impactSpd * 0.52);
        double blendBase = Math.min(1.0, 22.0 * h);

        // 按影响球的包围盒确定格号，半径 1.25 m 可能跨越 4 格。
        int x0 = grid.cell(sx - radius), x1 = grid.cell(sx + radius);
        int y0 = grid.cell(sy - radius), y1 = grid.cell(sy + radius);
        int z0 = grid.cell(sz - radius), z1 = grid.cell(sz + radius);
        for (int z = z0; z <= z1; z++) {
            for (int y = y0; y <= y1; y++) {
                for (int x = x0; x <= x1; x++) {
                    int j = grid.head[SpatialHashGrid3D.hash(x, y, z)];
                    while (j != -1) {
                        if (!grid.inCell(j, x, y, z)) {
                            j = grid.next[j];
                            continue;
                        }
                        double rx = px[j] - sx;
                        double ry = py[j] - sy;
                        double rz = pz[j] - sz;
                        double d2 = rx * rx + ry * ry + rz * rz;
                        if (d2 < r2Max) {
                            double d = Math.sqrt(d2);
                            double w = 1.0 - d / radius;
                            double rHoriz = Math.hypot(rx, rz);
                            double nx, nz;
                            if (rHoriz > 0.06) {
                                nx = rx / rHoriz;
                                nz = rz / rHoriz;
                            } else {
                                double ang = (j * 2.3999632); // 黄金角均匀外扩
                                nx = Math.cos(ang);
                                nz = Math.sin(ang);
                            }

                            double targetVx = nx * crownRad + svx * 0.25;
                            double targetVz = nz * crownRad + svz * 0.25;
                            double targetVy = crownUp * (0.65 + 0.35 * w) + Math.abs(svy) * 0.15;
                            double alpha = blendBase * w;

                            vx[j] = clamp(vx[j] + (targetVx - vx[j]) * alpha, -MAX_SPEED, MAX_SPEED);
                            vz[j] = clamp(vz[j] + (targetVz - vz[j]) * alpha, -MAX_SPEED, MAX_SPEED);
                            vy[j] = clamp(vy[j] + (targetVy - vy[j]) * alpha, -MAX_SPEED, MAX_SPEED);
                        }
                        j = grid.next[j];
                    }
                }
            }
        }
    }

    private void collideSphereBasinWalls(SphereProjectile s) {
        double r = s.radius;
        if (!nearWall(s.pos.x-r,s.pos.y-r,s.pos.z-r,s.pos.x+r,s.pos.z+r)) return;
        for (StaticWall wall:boardWalls()) collideSphereWallBox(s,wall);
    }

    private void collideSphereWallBox(SphereProjectile s,StaticWall wall) {
        double bx0=wall.pos.x-wall.hx, bx1=wall.pos.x+wall.hx;
        double by0=wall.pos.y-wall.hy, by1=wall.pos.y+wall.hy;
        double bz0=wall.pos.z-wall.hz, bz1=wall.pos.z+wall.hz;
        double qx = clamp(s.pos.x, bx0, bx1);
        double qy = clamp(s.pos.y, by0, by1);
        double qz = clamp(s.pos.z, bz0, bz1);
        double dx = s.pos.x - qx;
        double dy = s.pos.y - qy;
        double dz = s.pos.z - qz;
        double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= s.radius*s.radius) return;
        double nx,ny,nz,pen;
        if (d2>1e-16) {
            double d=Math.sqrt(d2);
            nx=dx/d; ny=dy/d; nz=dz/d;
            pen=s.radius-d;
        } else {
            // 挤压使球心进入墙内时，最近点与球心重合。取最近可达表面，禁止向地底校正。
            double tx=wall.hx-Math.abs(s.pos.x-wall.pos.x);
            double tz=wall.hz-Math.abs(s.pos.z-wall.pos.z);
            double ty=by1-s.pos.y;
            nx=ny=nz=0;
            if (ty<=tx && ty<=tz) ny=1;
            else if (tx<tz) nx=s.pos.x<wall.pos.x ? -1 : 1;
            else nz=s.pos.z<wall.pos.z ? -1 : 1;
            pen=s.radius+Math.min(ty,Math.min(tx,tz));
        }
        s.translate(nx * pen, ny * pen, nz * pen);
        double vn = s.vel.x * nx + s.vel.y * ny + s.vel.z * nz;
        if (vn < 0.0) {
            double j = -(1.0 + s.restitution * 0.6) * vn;
            s.vel.x += j * nx;
            s.vel.y += j * ny;
            s.vel.z += j * nz;
        }
    }

    // 与骨牌共用四面有限高度的静态墙。各实例复用临时数组，不在每个子步分配。
    private final SoftContacts wallContacts = new SoftContacts();
    private final double[] blockFrame = new double[15], wallFrame = new double[15];
    private final double[] wallHit = new double[8], support = new double[3], bounds = new double[6];

    // 检查接触时不重复施加浮力、阻力或水花。骨牌由独立的多点接触求解器处理。
    void constrainSolids(List<PhysicalEntity3D> bodies) {
        for (int i=0; i<bodies.size(); i++) {
            PhysicalEntity3D e=bodies.get(i);
            if (e instanceof ElasticSoftBlock s) collideSoftBasinWalls(s);
            else if (e instanceof RigidBlock b && !b.isStatic() && !(b instanceof DominoBlock))
                collideBlockBasinWalls(b);
            else if (e instanceof SphereProjectile s && s.launched) collideSphereBasinWalls(s);
        }
    }

    // 盒子完全在池内、池外或池沿上方时，跳过精确测试。
    private boolean nearWall(double x0,double y0,double z0,double x1,double z1) {
        return y0<wallHeight && x1>minX-WALL_THICK && x0<maxX+WALL_THICK &&
                z1>minZ-WALL_THICK && z0<maxZ+WALL_THICK &&
                (x0<minX+0.02 || x1>maxX-0.02 || z0<minZ+0.02 || z1>maxZ-0.02);
    }

    private void collideSoftBasinWalls(ElasticSoftBlock s) {
        s.bounds(bounds);
        if (!nearWall(bounds[0],bounds[1],bounds[2],bounds[3],bounds[5])) return;
        // 两面墙交汇时，沿一个法线校正后需要复查另一面。
        for (int pass=0;pass<4;pass++) {
            boolean hit=false;
            for (StaticWall wall:boardWalls()) hit |= wallContacts.solveWall(s,wall);
            if (!hit) return;
        }
    }

    private void collideBlockBasinWalls(RigidBlock b) {
        b.getWorldObb(blockFrame);
        double x=blockFrame[0], y=blockFrame[1], z=blockFrame[2];
        double rx=projectedRadius(b,0), ry=projectedRadius(b,1), rz=projectedRadius(b,2);
        if (!nearWall(x-rx,y-ry,z-rz,x+rx,z+rz)) return;
        for (int pass=0;pass<4;pass++) {
            boolean hit=false;
            for (StaticWall wall:boardWalls()) {
                wall.getWorldObb(wallFrame);
                if (!PhysicsWorld.testObbSat(wall,wallFrame,b,blockFrame,wallHit)) continue;
                double nx=wallHit[0], ny=wallHit[1], nz=wallHit[2], depth=wallHit[3]+1e-8;
                // 与绘制共用旋转中心和局部轴。接触点速度包括箱体绕底棱转动的分量。
                double arm=0;
                if (Math.abs(b.tiltAngle)>1e-5 || Math.abs(b.tiltOmega)>1e-5) {
                    PhysicsWorld.obbSupportPoint(b,blockFrame,wall.pos.x,wall.pos.y,wall.pos.z,
                            -nx,-ny,-nz,support);
                    double dy=support[1]-blockFrame[13];
                    arm=b.tiltAboutX ? dy*nz-(support[2]-blockFrame[14])*ny
                                     : dy*nx-(support[0]-blockFrame[12])*ny;
                }
                double vn=b.vel.x*nx+b.vel.y*ny+b.vel.z*nz+arm*b.tiltOmega;
                if (vn<0) {
                    double invI=1/b.effectiveInertia();
                    double bounce=vn>-.6 ? 0 : (ny>.7 ? .25 : .30);
                    double j=-(1+bounce)*vn/(b.invMass+arm*arm*invI);
                    b.applyImpulse(j*nx,j*ny,j*nz);
                    b.tiltOmega+=j*arm*invI;
                }
                b.translate(depth*nx,depth*ny,depth*nz);
                b.getWorldObb(blockFrame);
                hit=true;
            }
            if(!hit) return;
        }
    }

    private double projectedRadius(RigidBlock b,int axis) {
        return b.hx*Math.abs(blockFrame[3+axis])+b.hy*Math.abs(blockFrame[6+axis])
                +b.hz*Math.abs(blockFrame[9+axis]);
    }

    private void collidePointBasinWalls(double[] pxArr, double[] pyArr, double[] pzArr,
                                        double[] vxArr, double[] vyArr, double[] vzArr,
                                        int idx, double r, double e) {
        if (pyArr[idx] - r >= wallHeight) {
            return;
        }
        collidePointBox(pxArr, pyArr, pzArr, vxArr, vyArr, vzArr, idx, r, e,
            minX - WALL_THICK, minX + 0.02, 0.0, wallHeight, minZ - WALL_THICK, maxZ + WALL_THICK);
        collidePointBox(pxArr, pyArr, pzArr, vxArr, vyArr, vzArr, idx, r, e,
            maxX - 0.02, maxX + WALL_THICK, 0.0, wallHeight, minZ - WALL_THICK, maxZ + WALL_THICK);
        collidePointBox(pxArr, pyArr, pzArr, vxArr, vyArr, vzArr, idx, r, e,
            minX - WALL_THICK, maxX + WALL_THICK, 0.0, wallHeight, minZ - WALL_THICK, minZ + 0.02);
        collidePointBox(pxArr, pyArr, pzArr, vxArr, vyArr, vzArr, idx, r, e,
            minX - WALL_THICK, maxX + WALL_THICK, 0.0, wallHeight, maxZ - 0.02, maxZ + WALL_THICK);
    }

    private void collidePointBox(double[] pxArr, double[] pyArr, double[] pzArr,
                                 double[] vxArr, double[] vyArr, double[] vzArr,
                                 int idx, double r, double e,
                                 double bx0, double bx1, double by0, double by1, double bz0, double bz1) {
        double qx = clamp(pxArr[idx], bx0, bx1);
        double qy = clamp(pyArr[idx], by0, by1);
        double qz = clamp(pzArr[idx], bz0, bz1);
        double dx = pxArr[idx] - qx;
        double dy = pyArr[idx] - qy;
        double dz = pzArr[idx] - qz;
        double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r * r || d2 < 1e-12) {
            return;
        }
        double d = Math.sqrt(d2);
        double nx = dx / d, ny = dy / d, nz = dz / d;
        double pen = r - d;
        pxArr[idx] += nx * pen;
        pyArr[idx] += ny * pen;
        pzArr[idx] += nz * pen;
        double vn = vxArr[idx] * nx + vyArr[idx] * ny + vzArr[idx] * nz;
        if (vn < 0.0) {
            double j = -(1.0 + e) * vn;
            vxArr[idx] += j * nx;
            vyArr[idx] += j * ny;
            vzArr[idx] += j * nz;
        }
    }

    @Override
    public void drawShadow(Graphics2D g2, Camera3D cam) {
        Vec3[] pts = {
            new Vec3(minX, 0.02, minZ),
            new Vec3(maxX, 0.02, minZ),
            new Vec3(maxX, 0.02, maxZ),
            new Vec3(minX, 0.02, maxZ)
        };
        int[] xs = new int[8];
        int[] ys = new int[8];
        int n = cam.projectClippedQuad(pts, xs, ys);
        if (n < 3) {
            return;
        }
        g2.setColor(new Color(12, 46, 78, 210));
        g2.fillPolygon(xs, ys, n);
    }

    @Override
    public void collectFaces(List<Face3D> out, Camera3D cam) {
        // 1. 四根深灰石材角柱
        Color stone = new Color(103, 130, 167);
        double[] cx = {minX, maxX, maxX, minX};
        double[] cz = {minZ, minZ, maxZ, maxZ};
        for (int i = 0; i < 4; i++) {
            Face3D.addBeam(out, cam, new Vec3(cx[i], 0.0, cz[i]), new Vec3(cx[i], wallHeight, cz[i]), 0.08, stone);
        }

        // 2. 四面半透明玻璃池壁（顶部敞开）
        Color glass = new Color(103, 167, 238, 50);
        Color glassEdge = new Color(180, 225, 245, 165);
        Face3D.addQuad(out, cam,
            new Vec3(minX, 0.0, minZ), new Vec3(maxX, 0.0, minZ),
            new Vec3(maxX, wallHeight, minZ), new Vec3(minX, wallHeight, minZ),
            0, 0, -1, glass, glassEdge, false);
        Face3D.addQuad(out, cam,
            new Vec3(minX, 0.0, maxZ), new Vec3(maxX, 0.0, maxZ),
            new Vec3(maxX, wallHeight, maxZ), new Vec3(minX, wallHeight, maxZ),
            0, 0, 1, glass, glassEdge, false);
        Face3D.addQuad(out, cam,
            new Vec3(minX, 0.0, minZ), new Vec3(minX, 0.0, maxZ),
            new Vec3(minX, wallHeight, maxZ), new Vec3(minX, wallHeight, minZ),
            -1, 0, 0, glass, glassEdge, false);
        Face3D.addQuad(out, cam,
            new Vec3(maxX, 0.0, minZ), new Vec3(maxX, 0.0, maxZ),
            new Vec3(maxX, wallHeight, maxZ), new Vec3(maxX, wallHeight, minZ),
            1, 0, 0, glass, glassEdge, false);

        // 3. 10x8 加密动态波浪半透明水面网格（带波峰镜面高光）
        final int nx = 10, nz = 8;
        Color surfEdge = new Color(163, 226, 255, 25);
        for (int iz = 0; iz < nz; iz++) {
            double z0 = minZ + (maxZ - minZ) * iz / nz;
            double z1 = minZ + (maxZ - minZ) * (iz + 1) / nz;
            for (int ix = 0; ix < nx; ix++) {
                double x0 = minX + (maxX - minX) * ix / nx;
                double x1 = minX + (maxX - minX) * (ix + 1) / nx;
                double h0 = waveHeight(x0, z0);
                double h1 = waveHeight(x1, z0);
                double h2 = waveHeight(x1, z1);
                double h3 = waveHeight(x0, z1);
                double hAvg = 0.25 * (h0 + h1 + h2 + h3);
                int hi = Math.max(0, Math.min(75, (int) Math.round(hAvg * 520.0)));
                Color surfFill = new Color(34+hi, 161+hi/2, 234+hi/4, 105+hi/3);
                Vec3 p0 = new Vec3(x0, waterY + h0, z0);
                Vec3 p1 = new Vec3(x1, waterY + h1, z0);
                Vec3 p2 = new Vec3(x1, waterY + h2, z1);
                Vec3 p3 = new Vec3(x0, waterY + h3, z1);
                Face3D.addQuad(out, cam, p0, p1, p2, p3, 0, 1, 0, surfFill, surfEdge, false);
            }
        }

        // 4. 扩散白色水波纹冲击环
        Vec3 rp0 = new Vec3();
        Vec3 rp1 = new Vec3();
        for (int r = 0; r < MAX_RIPPLES; r++) {
            double age = ripAge[r];
            if (age <= 0.0 || age > 2.2) {
                continue;
            }
            double rad = age * 3.2;
            int alpha = Math.max(15, Math.min(180, (int) Math.round(180.0 * Math.exp(-age * 1.1))));
            Color rCol = new Color(235, 252, 255, alpha);
            final int segs = 16;
            for (int s = 0; s < segs; s++) {
                double a0 = (2.0 * Math.PI * s) / segs;
                double a1 = (2.0 * Math.PI * (s + 1)) / segs;
                double x0 = clamp(ripX[r] + rad * Math.cos(a0), minX + 0.05, maxX - 0.05);
                double z0 = clamp(ripZ[r] + rad * Math.sin(a0), minZ + 0.05, maxZ - 0.05);
                double x1 = clamp(ripX[r] + rad * Math.cos(a1), minX + 0.05, maxX - 0.05);
                double z1 = clamp(ripZ[r] + rad * Math.sin(a1), minZ + 0.05, maxZ - 0.05);
                rp0.set(x0, waterY + 0.03, z0);
                rp1.set(x1, waterY + 0.03, z1);
                Face3D.addLine(out, cam, rp0, rp1, rCol, 1.8f);
            }
        }

        // 5. SPH 主流体粒子（水下柔和融合光斑 + 空中飞沫白沫与速度拖尾）
        double[] proj = new double[3];
        Vec3 pt = new Vec3();
        Vec3 tail = new Vec3();
        double f = cam.focal();
        for (int i = 0; i < particleCount; i++) {
            pt.set(px[i], py[i], pz[i]);
            if (!cam.project(pt, proj)) {
                continue;
            }
            double spd = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
            boolean isAir = (py[i] > waterY + 0.12) || (px[i] < minX || px[i] > maxX || pz[i] < minZ || pz[i] > maxZ);
            double pxR = Math.max(2.0, Math.min(15.0, f * PARTICLE_RADIUS / proj[2]));
            if (!isAir) pxR = Math.max(1.3, pxR * 0.34);
            double depthFrac = clamp(py[i] / Math.max(0.2, waterY), 0.0, 1.0);
            double splashT = isAir ? Math.max(0.45, clamp(spd / 5.0, 0.45, 1.0))
                : clamp((spd - 1.2) / 5.5, 0.0, 1.0);

            int r, gCol, b, alpha;
            if (splashT > 0.25) {
                double u = clamp((splashT - 0.25) / 0.75, 0.0, 1.0);
                r = (int) Math.round(74 + u * 170);
                gCol = (int) Math.round(190 + u * 65);
                b = (int) Math.round(238 + u * (255 - 238));
                alpha = (int) Math.round(160 + u * 85);
            } else {
                r = (int) Math.round(27 + 27 * depthFrac);
                gCol = (int) Math.round(87 + 100 * depthFrac);
                b = (int) Math.round(139 * (1.0 - depthFrac) + 238 * depthFrac);
                alpha = (int) Math.round(105 + depthFrac * 45);
            }
            if (!isAir) alpha = (int)(alpha * 0.52);
            Color outer = new Color(clampColor(r), clampColor(gCol), clampColor(b), clampColor(alpha));
            Color core = isAir ? new Color(255, 255, 255, 235) : new Color(215, 248, 255, Math.min(112, alpha + 8));
            out.add(Face3D.fluidDot(proj[0], proj[1], pxR, proj[2], outer, core));

            if (isAir && spd > 2.2) {
                tail.set(px[i] - vx[i] * 0.028, py[i] - vy[i] * 0.028, pz[i] - vz[i] * 0.028);
                Face3D.addLine(out, cam, tail, pt, new Color(240, 252, 255, 165), 1.8f);
            }
        }

        // 6. 240 槽位微粒飞沫与速度拉丝
        for (int i = 0; i < MAX_SPRAY; i++) {
            if (spLife[i] <= 0.0) {
                continue;
            }
            pt.set(spX[i], spY[i], spZ[i]);
            if (!cam.project(pt, proj)) {
                continue;
            }
            double lifeFrac = clamp(spLife[i] / Math.max(0.05, spMaxLife[i]), 0.0, 1.0);
            int alpha = (int) Math.round(225 * lifeFrac);
            double pxR = Math.max(1.6, Math.min(9.0, f * spSize[i] / proj[2]));
            Color outer = new Color(210, 248, 255, alpha);
            Color core = new Color(255, 255, 255, Math.min(255, alpha + 25));
            out.add(Face3D.fluidDot(proj[0], proj[1], pxR, proj[2], outer, core));

            tail.set(spX[i] - spVx[i] * 0.024, spY[i] - spVy[i] * 0.024, spZ[i] - spVz[i] * 0.024);
            Face3D.addLine(out, cam, tail, pt, new Color(240, 254, 255, (int) (alpha * 0.85)), 1.5f);
        }
    }

    @Override
    public double kineticEnergy() {
        double ke = 0.0;
        for (int i = 0; i < particleCount; i++) {
            ke += 0.5 * PARTICLE_MASS * (vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
        }
        return ke;
    }

    @Override
    public double potentialEnergy(double g) {
        double pe = 0.0;
        double ag = Math.abs(g);
        for (int i = 0; i < particleCount; i++) {
            pe += PARTICLE_MASS * ag * Math.max(0.0, py[i]);
        }
        return pe;
    }

    @Override
    public double boundingRadius() {
        double hx = 0.5 * (maxX - minX);
        double hz = 0.5 * (maxZ - minZ);
        return Math.sqrt(hx * hx + wallHeight * wallHeight + hz * hz);
    }

    @Override
    public boolean isFinite() {
        for (int i = 0; i < particleCount; i++) {
            if (!Double.isFinite(px[i]) || !Double.isFinite(py[i]) || !Double.isFinite(pz[i])
                || !Double.isFinite(vx[i]) || !Double.isFinite(vy[i]) || !Double.isFinite(vz[i])) {
                return false;
            }
        }
        return true;
    }

    @Override
    public String typeName() {
        return "三维流体水池";
    }

    private static int clampColor(int v) {
        return Math.max(0, Math.min(255, v));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
