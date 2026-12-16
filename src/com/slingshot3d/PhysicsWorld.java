package com.slingshot3d;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;

/**
 * 物理世界管理器：统一持有 ArrayList<PhysicalEntity3D>，调度弹弓、刚体、弹性体与三维流体水池的双向耦合、
 * 六类碰撞求解、检查点回滚与 4 个三态预设关卡。
 */
public class PhysicsWorld {
    public static final double MIN_X = -10.0;
    public static final double MAX_X = 10.0;
    public static final double MIN_Y = 0.0;
    public static final double MAX_Y = 14.0;
    public static final double MIN_Z = -4.0;
    public static final double MAX_Z = 24.0;

    public static final double DT = 1.0 / 60.0;
    public static final int SUBSTEPS = 4;
    public static final int ITER = 3;
    public static final int MAX_ENTITIES = 80;

    public static final String[] LEVEL_NAMES = {
        "1 · 综合三态靶场",
        "2 · 巨型飞溅水池",
        "3 · 多米诺塔",
        "4 · 弹性软墙攻防"
    };

    public final ArrayList<PhysicalEntity3D> entities = new ArrayList<PhysicalEntity3D>();
    public final Slingshot slingshot = new Slingshot();
    public final WorldCheckpoint checkpoint = new WorldCheckpoint();
    private final DominoSolver dominoSolver = new DominoSolver();

    public double gravityY = -9.81;
    public double linearDrag = 0.02;
    final PlaybackClock playback = new PlaybackClock();
    public boolean paused = false;
    public SphereProjectile.Type currentType = SphereProjectile.Type.IRON;
    public int levelIndex = 0;

    public DropExperiment experiment;
    public long completedSteps;
    public double maxStrain;
    public int contactCount = 0;
    public double lastStepMs = 0.0;
    public double simTime = 0.0;
    public double kineticEnergy = 0.0;
    public double potentialEnergy = 0.0;
    public double elasticEnergy = 0.0;
    public double totalEnergy = 0.0;
    public int rigidCount = 0;
    public int softCount = 0;
    public int nodeCount = 0;
    public int springCount = 0;
    public int fluidParticleCount = 0;
    public String fluidStatus = "无水池";
    public int rollbackCount = 0;
    public int knockedCount = 0;
    public int totalTargets = 0;
    public String message = "";

    private final double[] impulseBuf = new double[3];
    private final double[] boundsBufA = new double[6];
    private final SoftContacts softContacts = new SoftContacts();
    private final double[] faceCentersA = new double[18];
    private final double[] faceNormalsA = new double[18];
    private final double[] obbA = new double[15];
    private final double[] obbB = new double[15];
    private final double[] satOut = new double[8];
    private final double[] tmpPtA = new double[3];
    private final double[] tmpPtB = new double[3];
    private final Vec3 tmpNodeVel = new Vec3();
    private final Vec3 tmpFaceVel = new Vec3();

    public PhysicsWorld() {
        loadLevel(0);
    }

    public FluidPool3D getFluidPool() {
        for (int i = 0; i < entities.size(); i++) {
            PhysicalEntity3D e = entities.get(i);
            if (e instanceof FluidPool3D) {
                return (FluidPool3D) e;
            }
        }
        return null;
    }

    public SphereProjectile getActiveFlyingProjectile() {
        for (int i = entities.size() - 1; i >= 0; i--) {
            PhysicalEntity3D e = entities.get(i);
            if (e instanceof SphereProjectile && ((SphereProjectile) e).launched) {
                return (SphereProjectile) e;
            }
        }
        return null;
    }

    public void loadLevel(int idx) {
        playback.newScene(false);
        if (experiment != null) paused = false;
        experiment = null;
        levelIndex = Math.max(0, Math.min(LEVEL_NAMES.length - 1, idx));
        entities.clear();
        slingshot.reset();
        simTime = 0.0;
        contactCount = rollbackCount = 0;
        lastStepMs = 0;
        message = "";

        if (levelIndex == 0) {
            // 1 · TRI_MATTER_SHOWCASE（默认）：石拱门 + 弹性软块 + 水池浮木箱与彩色浮标
            entities.add(new StaticWall(-1.6, 1.0, 9.0, 0.28, 1.0, 0.35));
            entities.add(new StaticWall(1.6, 1.0, 9.0, 0.28, 1.0, 0.35));
            entities.add(new StaticWall(0.0, 2.25, 9.0, 1.9, 0.25, 0.35));

            entities.add(new ElasticSoftBlock(0.0, 0.48, 9.0));
            entities.add(new ElasticSoftBlock(2.4, 0.48, 10.2,1));

            entities.add(new FluidPool3D(-4.0, 4.0, 14.0, 19.0, 1.40, 1.65, 360));

            // 4 个漂浮目标木箱
            addFloatingBox(-1.8, 1.41, 15.5, 0.35, 4.2, null);
            addFloatingBox(-0.6, 1.41, 16.5, 0.35, 4.2, null);
            addFloatingBox(0.6, 1.41, 16.5, 0.35, 4.2, null);
            addFloatingBox(1.8, 1.41, 15.5, 0.35, 4.2, null);

            // 3 个彩色浮标
            addFloatingBox(-2.7, 1.49, 17.5, 0.22, 0.65, SceneColors.CORAL);
            addFloatingBox(0.0, 1.49, 17.8, 0.22, 0.65, SceneColors.GOLD);
            addFloatingBox(2.7, 1.49, 17.5, 0.22, 0.65, SceneColors.BLUE);
        } else if (levelIndex == 1) {
            // 2 · WATER_SPLASH_BASIN：500 粒子巨型水池 + 浮水金字塔 + 彩色浮标 + 浮水软块
            entities.add(new FluidPool3D(-4.5, 4.5, 13.0, 20.0, 1.40, 1.65, 500));

            addFloatingRect(-0.78, 1.26, 16.5, 0.38, 0.35, 0.38, 3.5);
            addFloatingRect(0.0, 1.26, 16.5, 0.38, 0.35, 0.38, 3.5);
            addFloatingRect(0.78, 1.26, 16.5, 0.38, 0.35, 0.38, 3.5);
            addFloatingRect(-0.39, 1.96, 16.5, 0.38, 0.35, 0.38, 3.5);
            addFloatingRect(0.39, 1.96, 16.5, 0.38, 0.35, 0.38, 3.5);
            addFloatingRect(0.0, 2.66, 16.5, 0.38, 0.35, 0.38, 3.5);

            addFloatingBox(-2.8, 1.49, 15.2, 0.22, 0.65, SceneColors.CORAL);
            addFloatingBox(2.8, 1.49, 15.2, 0.22, 0.65, SceneColors.GOLD);
            entities.add(new ElasticSoftBlock(2.5, 1.72, 17.8));
        } else if (levelIndex == 2) {
            // 3 · DOMINO_TOWER：多米诺刚体链 + 高台叠箱 + 后方水沟
            // 末牌与台面前缘相隔 2.20 m，超过整块牌绕底棱倒下所需的 1.74 m。
            for (int i=0; i<5; i++) {
                entities.add(new DominoBlock(i, 0, 0.80, 10.0 + 0.90*i));
            }
            entities.add(new StaticWall(0.0, 0.5, 16.5, 2.2, 0.5, 0.7));
            entities.add(new RigidBlock(-0.42, 1.35, 16.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(0.42, 1.35, 16.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(0.0, 2.05, 16.5, 0.35, 0.35, 0.35));

            entities.add(new FluidPool3D(-4.5, 4.5, 17.3, 22.2, 1.35, 1.60, 340));
            addFloatingBox(-1.8, 1.44, 19.9, 0.22, 0.65, SceneColors.CORAL);
            addFloatingBox(1.8, 1.44, 19.9, 0.22, 0.65, SceneColors.GOLD);
        } else {
            // 4 · ELASTIC_WALL_SIEGE：双层弹性软块护盾 + 后方刚体靶阵
            entities.add(new ElasticSoftBlock(-0.52, 0.48, 10.5));
            entities.add(new ElasticSoftBlock(0.52, 0.48, 10.5,1));
            entities.add(new ElasticSoftBlock(0.0, 1.44, 10.5,2));

            entities.add(new StaticWall(-3.2, 1.1, 11.5, 0.3, 1.1, 1.2));
            entities.add(new StaticWall(3.2, 1.1, 11.5, 0.3, 1.1, 1.2));

            entities.add(new RigidBlock(-0.75, 0.35, 13.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(0.0, 0.35, 13.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(0.75, 0.35, 13.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(-0.375, 1.05, 13.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(0.375, 1.05, 13.5, 0.35, 0.35, 0.35));
            entities.add(new RigidBlock(0.0, 1.75, 13.5, 0.35, 0.35, 0.35));

            entities.add(new RigidBlock(-1.2, 0.8, 17.5, 0.3, 0.8, 0.3));
            entities.add(new RigidBlock(0.0, 0.8, 17.5, 0.3, 0.8, 0.3));
            entities.add(new RigidBlock(1.2, 0.8, 17.5, 0.3, 0.8, 0.3));
        }

        slingshot.reload(currentType, entities);
        updateStats();
        checkpoint.capture(this);
    }

    private void addFloatingBox(double x, double y, double z, double half, double mass, Color col) {
        RigidBlock rb = new RigidBlock(x, y, z, half, half, half, mass);
        rb.floatingTarget = true;
        if (col != null) {
            rb.setCustomColor(col);
        }
        entities.add(rb);
    }

    private void addFloatingRect(double x, double y, double z, double hx, double hy, double hz, double mass) {
        RigidBlock rb = new RigidBlock(x, y, z, hx, hy, hz, mass);
        rb.floatingTarget = true;
        entities.add(rb);
    }

    /** 对照实验和自由场景共享实体列表、步长、积分器及地面碰撞。 */
    public void startExperiment() {
        playback.newScene(true);
        entities.clear();
        slingshot.reset();
        experiment = new DropExperiment(gravityY);
        entities.add(experiment.iron.ball);
        entities.add(experiment.rubber.ball);
        paused = false;
        simTime = lastStepMs = 0;
        contactCount = rollbackCount = 0;
        message = "";
        updateStats();
        checkpoint.capture(this);
    }

    public void setGravity(double magnitude) {
        if (!Double.isFinite(magnitude)) return;
        double g = -clamp(magnitude, 1, 20);
        if (g == gravityY) return;
        gravityY = g;
        if (experiment != null) {
            startExperiment();
            paused = true;
        } else {
            refreshAim();
        }
    }

    private void refreshAim() {
        if (slingshot.getState() == Slingshot.State.AIMING) {
            slingshot.updatePrediction(gravityY, linearDrag);
        }
        updateStats();
    }

    public void setProjectileType(SphereProjectile.Type type) {
        if (experiment != null) return;
        this.currentType = type;
        slingshot.setLoadedType(type, entities);
        refreshAim();
    }

    public void reloadBall() {
        if (experiment != null) return;
        slingshot.reload(currentType, entities);
        updateStats();
    }

    public void reset() {
        if (experiment != null) startExperiment();
        else loadLevel(levelIndex);
    }

    public void stepOnce() {
        boolean prev = paused;
        paused = false;
        step();
        paused = prev;
    }

    public boolean spawnBlock(double x, double z) { return spawn(x,z,false); }

    public boolean spawnSoft(double x, double z) { return spawn(x,z,true); }

    /** 连点时先给同一列留出高度，列太高时再找邻近空位。暂停生成也不允许初始重叠。 */
    private boolean spawn(double x,double z,boolean soft) {
        if (experiment!=null || !Double.isFinite(x) || !Double.isFinite(z)) return false;
        if (entities.size()>=MAX_ENTITIES) {
            message="已达 80 个实体，请重置场景后再添加";
            return false;
        }
        double r=soft ? ElasticSoftBlock.SIDE/2+ElasticSoftBlock.RN : 0.35;
        double cx=clamp(x,MIN_X+0.6,MAX_X-0.6), cz=clamp(z,3.0,MAX_Z-0.6);
        for (int ring=0; ring<=10; ring++) {
            for(int i=-ring;i<=ring;i++) for(int j=-ring;j<=ring;j++) {
                if (Math.max(Math.abs(i),Math.abs(j))!=ring) continue;
                double sx=cx+i*1.05, sz=cz+j*1.05;
                if(sx<MIN_X+r || sx>MAX_X-r || sz<3 || sz>MAX_Z-r) continue;
                for(double y=3.0;y<=6.1;y+=1.0) {
                    if (!clearAt(sx,y,sz,r)) continue;
                    entities.add(soft ? new ElasticSoftBlock(sx,y,sz,softCount)
                                      : new RigidBlock(sx,y,sz,r,r,r));
                    message="";
                    updateStats();
                    return true;
                }
            }
        }
        message="此处空间不足，请换一个位置";
        return false;
    }

    private boolean clearAt(double x,double y,double z,double half) {
        double gap=half+0.02;
        for (PhysicalEntity3D e:entities) {
            if(e instanceof FluidPool3D) continue;
            if(e instanceof ElasticSoftBlock block) {
                block.bounds(boundsBufA);
                if (x+gap>boundsBufA[0] && x-gap<boundsBufA[3]
                        && y+gap>boundsBufA[1] && y-gap<boundsBufA[4]
                        && z+gap>boundsBufA[2] && z-gap<boundsBufA[5]) return false;
            } else if (e instanceof RigidBlock b) {
                b.getWorldObb(obbA);
                if (Math.abs(x-obbA[0])<gap+extent(b,0)
                        && Math.abs(y-obbA[1])<gap+extent(b,1)
                        && Math.abs(z-obbA[2])<gap+extent(b,2)) return false;
            } else {
                double range=gap+e.boundingRadius();
                if(Math.abs(x-e.pos.x)<range && Math.abs(y-e.pos.y)<range && Math.abs(z-e.pos.z)<range) return false;
            }
        }
        return true;
    }

    private double extent(RigidBlock b,int i) {
        return b.hx*Math.abs(obbA[3+i])+b.hy*Math.abs(obbA[6+i])+b.hz*Math.abs(obbA[9+i]);
    }

    public boolean spawnRandom(int kind) {
        double rx = -4.0 + Math.random() * 8.0;
        double rz = 8.0 + Math.random() * 9.0;
        if (kind == 1) {
            return spawnSoft(rx, rz);
        }
        return spawnBlock(rx, rz);
    }

    public void step() {
        if (paused || (experiment != null && experiment.finished())) {
            paused = true;
            return;
        }
        long t0 = System.nanoTime();
        if (checkpoint.needsRollback(this)) {
            checkpoint.restore(this);
            updateStats();
            return;
        }
        checkpoint.capture(this);

        double h = DT / SUBSTEPS;
        boolean hasBoards = false;
        contactCount = 0;

        for (int i = 0; i < entities.size(); i++) {
            entities.get(i).submergedRatio = 0.0;
            if (entities.get(i) instanceof DominoBlock) hasBoards=true;
        }

        FluidPool3D pool = getFluidPool();

        for (int s = 0; s < SUBSTEPS; s++) {
            slingshot.update(h, gravityY, currentType, entities);
            for (int i = 0; i < entities.size(); i++) {
                PhysicalEntity3D e = entities.get(i);
                if (e instanceof FluidPool3D) {
                    continue;
                }
                if (e instanceof SphereProjectile) {
                    ((SphereProjectile) e).linearDrag = experiment == null ? linearDrag : 0;
                } else if (e instanceof RigidBlock) {
                    ((RigidBlock) e).resetSupport();
                }
                e.update(h, gravityY);
            }

            if (pool != null) {
                for (int i = 0; i < entities.size(); i++) {
                    PhysicalEntity3D e = entities.get(i);
                    if (e instanceof SphereProjectile) {
                        pool.coupleSphere((SphereProjectile) e, h, gravityY);
                    } else if (e instanceof RigidBlock) {
                        pool.coupleBlock((RigidBlock) e, h, gravityY);
                    } else if (e instanceof ElasticSoftBlock) {
                        pool.coupleSoftBlock((ElasticSoftBlock) e, h, gravityY);
                    }
                }
                if (s % 2 == 1) {
                    pool.update(2.0 * h, gravityY);
                }
            }

            solveSubstepContacts(hasBoards, pool);

            for (int i = 0; i < entities.size(); i++) {
                PhysicalEntity3D e = entities.get(i);
                if (e instanceof RigidBlock) {
                    ((RigidBlock) e).applyOverhangTopple(h, gravityY);
                }
            }
            // 箱体倾覆与骨牌接触也会改变占用范围。每个子步结束前再检查池壁。
            if (pool!=null) pool.constrainSolids(entities);
        }

        simTime += DT;

        if (checkpoint.needsRollback(this)) {
            checkpoint.restore(this);
            updateStats();
            return;
        }
        completedSteps++;
        if (experiment != null) {
            experiment.recordStep();
            if (experiment.finished()) paused = true;
        }

        List<PhysicalEntity3D> toRemove = null;
        int launchedCount = 0;
        for (int i = entities.size() - 1; i >= 0; i--) {
            PhysicalEntity3D e = entities.get(i);
            if (e instanceof SphereProjectile && ((SphereProjectile) e).launched) {
                launchedCount++;
                if (launchedCount > 6) {
                    if (toRemove == null) {
                        toRemove = new ArrayList<PhysicalEntity3D>();
                    }
                    toRemove.add(e);
                }
            }
        }
        if (toRemove != null) {
            entities.removeAll(toRemove);
        }

        updateStats();
        lastStepMs = (System.nanoTime() - t0) / 1_000_000.0;
    }

    // 一次子步内的实体间接触。计时测试可单独统计这部分，正常运行不添加计时开销。
    void solveSubstepContacts(boolean hasBoards, FluidPool3D pool) {
        for (int it = 0; it < ITER; it++) {
            resolveRegularContacts();
            if (pool!=null) pool.constrainSolids(entities);
        }
        if (hasBoards) contactCount += dominoSolver.solve(entities, pool);
    }

    public void resolveCollisions() {
        resolveRegularContacts();
        FluidPool3D pool=getFluidPool();
        contactCount += dominoSolver.solve(entities, pool);
        if (pool!=null) pool.constrainSolids(entities);
    }

    private void resolveRegularContacts() {
        int n = entities.size();
        for (int i = 0; i < n; i++) {
            PhysicalEntity3D a = entities.get(i);
            if (a instanceof FluidPool3D || a instanceof DominoBlock) {
                continue;
            }
            for (int j = i + 1; j < n; j++) {
                PhysicalEntity3D b = entities.get(j);
                if (b instanceof FluidPool3D || b instanceof DominoBlock) {
                    continue;
                }
                double rSum = a.boundingRadius() + b.boundingRadius();
                double dx = b.pos.x - a.pos.x;
                double dy = b.pos.y - a.pos.y;
                double dz = b.pos.z - a.pos.z;
                if (dx * dx + dy * dy + dz * dz > rSum * rSum * 1.25) {
                    continue;
                }
                if (a instanceof SphereProjectile && b instanceof SphereProjectile) {
                    sphereSphere((SphereProjectile) a, (SphereProjectile) b);
                } else if (a instanceof SphereProjectile && b instanceof RigidBlock) {
                    sphereBox((SphereProjectile) a, (RigidBlock) b);
                } else if (a instanceof RigidBlock && b instanceof SphereProjectile) {
                    sphereBox((SphereProjectile) b, (RigidBlock) a);
                } else if (a instanceof RigidBlock && b instanceof RigidBlock) {
                    boxBox((RigidBlock) a, (RigidBlock) b);
                } else if (a instanceof ElasticSoftBlock && b instanceof SphereProjectile) {
                    softSphere((ElasticSoftBlock) a, (SphereProjectile) b);
                } else if (a instanceof SphereProjectile && b instanceof ElasticSoftBlock) {
                    softSphere((ElasticSoftBlock) b, (SphereProjectile) a);
                } else if (a instanceof ElasticSoftBlock && b instanceof RigidBlock) {
                    softBox((ElasticSoftBlock) a, (RigidBlock) b);
                } else if (a instanceof RigidBlock && b instanceof ElasticSoftBlock) {
                    softBox((ElasticSoftBlock) b, (RigidBlock) a);
                } else if (a instanceof ElasticSoftBlock && b instanceof ElasticSoftBlock) {
                    softSoft((ElasticSoftBlock) a, (ElasticSoftBlock) b);
                }
            }
        }
    }

    private void sphereSphere(SphereProjectile a, SphereProjectile b) {
        if (!a.launched || !b.launched) {
            return;
        }
        double dx = b.pos.x - a.pos.x;
        double dy = b.pos.y - a.pos.y;
        double dz = b.pos.z - a.pos.z;
        double distSq = dx * dx + dy * dy + dz * dz;
        double rSum = a.radius + b.radius;
        if (distSq >= rSum * rSum) {
            return;
        }
        double dist = Math.sqrt(distSq);
        double nx = (dist > 1e-8) ? dx / dist : 0.0;
        double ny = (dist > 1e-8) ? dy / dist : 1.0;
        double nz = (dist > 1e-8) ? dz / dist : 0.0;
        double pen = rSum - dist;
        double invSum = a.invMass + b.invMass;
        if (invSum <= 0.0) {
            return;
        }
        double corr = Math.max(pen - 0.002, 0.0) * 0.8 / invSum;
        a.translate(-nx * corr * a.invMass, -ny * corr * a.invMass, -nz * corr * a.invMass);
        b.translate(nx * corr * b.invMass, ny * corr * b.invMass, nz * corr * b.invMass);

        double e = Math.min(a.restitution, b.restitution);
        solveContact(a.vel, a.invMass, b.vel, b.invMass, nx, ny, nz, e, 0.35, impulseBuf);
        a.applyImpulse(-impulseBuf[0], -impulseBuf[1], -impulseBuf[2]);
        b.applyImpulse(impulseBuf[0], impulseBuf[1], impulseBuf[2]);
        contactCount++;
    }

    private void sphereBox(SphereProjectile s, RigidBlock b) {
        if (!s.launched) {
            return;
        }
        double nx, ny, nz, pen, qy;
        if (Math.abs(b.tiltAngle) > 1e-4) {
            b.getWorldObb(obbB);
            double dx0 = s.pos.x - obbB[0];
            double dy0 = s.pos.y - obbB[1];
            double dz0 = s.pos.z - obbB[2];
            double lx = dx0 * obbB[3] + dy0 * obbB[4] + dz0 * obbB[5];
            double ly = dx0 * obbB[6] + dy0 * obbB[7] + dz0 * obbB[8];
            double lz = dx0 * obbB[9] + dy0 * obbB[10] + dz0 * obbB[11];

            double cx = clamp(lx, -b.hx, b.hx);
            double cy = clamp(ly, -b.hy, b.hy);
            double cz = clamp(lz, -b.hz, b.hz);

            double qx = obbB[0] + cx * obbB[3] + cy * obbB[6] + cz * obbB[9];
            qy = obbB[1] + cx * obbB[4] + cy * obbB[7] + cz * obbB[10];
            double qz = obbB[2] + cx * obbB[5] + cy * obbB[8] + cz * obbB[11];

            double dx = qx - s.pos.x;
            double dy = qy - s.pos.y;
            double dz = qz - s.pos.z;
            double distSq = dx * dx + dy * dy + dz * dz;
            if (distSq >= s.radius * s.radius) {
                return;
            }
            if (distSq > 1e-10) {
                double dist = Math.sqrt(distSq);
                nx = dx / dist;
                ny = dy / dist;
                nz = dz / dist;
                pen = s.radius - dist;
            } else {
                double ox = b.hx - Math.abs(lx);
                double oy = b.hy - Math.abs(ly);
                double oz = b.hz - Math.abs(lz);
                int axisOffset;
                double sign;
                if (ox <= oy && ox <= oz) {
                    axisOffset = 3;
                    sign = (lx >= 0.0) ? -1.0 : 1.0;
                    pen = s.radius + ox;
                } else if (oy <= oz) {
                    axisOffset = 6;
                    sign = (ly >= 0.0) ? -1.0 : 1.0;
                    pen = s.radius + oy;
                } else {
                    axisOffset = 9;
                    sign = (lz >= 0.0) ? -1.0 : 1.0;
                    pen = s.radius + oz;
                }
                nx = sign * obbB[axisOffset];
                ny = sign * obbB[axisOffset + 1];
                nz = sign * obbB[axisOffset + 2];
            }
        } else {
            double minX = b.pos.x - b.hx, maxX = b.pos.x + b.hx;
            double minY = b.pos.y - b.hy, maxY = b.pos.y + b.hy;
            double minZ = b.pos.z - b.hz, maxZ = b.pos.z + b.hz;

            double qx = clamp(s.pos.x, minX, maxX);
            qy = clamp(s.pos.y, minY, maxY);
            double qz = clamp(s.pos.z, minZ, maxZ);

            double dx = qx - s.pos.x;
            double dy = qy - s.pos.y;
            double dz = qz - s.pos.z;
            double distSq = dx * dx + dy * dy + dz * dz;
            if (distSq >= s.radius * s.radius) {
                return;
            }

            if (distSq > 1e-10) {
                double dist = Math.sqrt(distSq);
                nx = dx / dist;
                ny = dy / dist;
                nz = dz / dist;
                pen = s.radius - dist;
            } else {
                double ox = b.hx - Math.abs(s.pos.x - b.pos.x);
                double oy = b.hy - Math.abs(s.pos.y - b.pos.y);
                double oz = b.hz - Math.abs(s.pos.z - b.pos.z);
                if (ox <= oy && ox <= oz) {
                    nx = (b.pos.x >= s.pos.x) ? 1.0 : -1.0;
                    ny = 0.0; nz = 0.0;
                    pen = s.radius + ox;
                } else if (oy <= oz) {
                    nx = 0.0;
                    ny = (b.pos.y >= s.pos.y) ? 1.0 : -1.0;
                    nz = 0.0;
                    pen = s.radius + oy;
                } else {
                    nx = 0.0; ny = 0.0;
                    nz = (b.pos.z >= s.pos.z) ? 1.0 : -1.0;
                    pen = s.radius + oz;
                }
            }
        }

        double invSum = s.invMass + b.invMass;
        if (invSum <= 0.0) {
            return;
        }
        double corr = Math.max(pen - 0.002, 0.0) * 0.8 / invSum;
        s.translate(-nx * corr * s.invMass, -ny * corr * s.invMass, -nz * corr * s.invMass);
        b.translate(nx * corr * b.invMass, ny * corr * b.invMass, nz * corr * b.invMass);
        if (!b.isStatic() && b.pos.y < b.hy) {
            b.pos.y = b.hy;
        }

        double e = Math.max(0.35, s.restitution * 0.8);
        solveContact(s.vel, s.invMass, b.vel, b.invMass, nx, ny, nz, e, 0.25, impulseBuf);
        s.applyImpulse(-impulseBuf[0], -impulseBuf[1], -impulseBuf[2]);
        b.applyImpulse(impulseBuf[0], impulseBuf[1], impulseBuf[2]);
        if (!b.isStatic()) {
            b.addTiltImpulse(impulseBuf[0], impulseBuf[2], qy);
        }
        contactCount++;
    }

    private void boxBox(RigidBlock a, RigidBlock b) {
        if (a.isStatic() && b.isStatic()) {
            return;
        }
        if (Math.abs(a.tiltAngle) <= 1e-4 && Math.abs(b.tiltAngle) <= 1e-4) {
            boxBoxUpright(a, b);
            return;
        }

        a.getWorldObb(obbA);
        b.getWorldObb(obbB);
        if (!testObbSat(a, obbA, b, obbB, satOut)) {
            return;
        }

        double nx = satOut[0], ny = satOut[1], nz = satOut[2];
        double pen = satOut[3];
        int bestAxis = (int) satOut[4];

        // 水平支撑区间传递（兼容水池叠放浮箱在倾倒过程中维持支撑判定）
        if (Math.abs(ny) > 0.55) {
            RigidBlock bot = (ny > 0.0) ? a : b;
            RigidBlock top = (ny > 0.0) ? b : a;
            double[] obbBot = (ny > 0.0) ? obbA : obbB;
            double[] obbTop = (ny > 0.0) ? obbB : obbA;
            if (Math.abs(bot.tiltAngle) < 0.75) {
                double botEx = obbExtent(bot, obbBot, 0);
                double botEz = obbExtent(bot, obbBot, 2);
                double topEx = obbExtent(top, obbTop, 0);
                double topEz = obbExtent(top, obbTop, 2);
                double sx0 = Math.max(obbBot[0] - botEx, obbTop[0] - topEx);
                double sx1 = Math.min(obbBot[0] + botEx, obbTop[0] + topEx);
                double sz0 = Math.max(obbBot[2] - botEz, obbTop[2] - topEz);
                double sz1 = Math.min(obbBot[2] + botEz, obbTop[2] + topEz);
                if (sx1 > sx0 && sz1 > sz0) {
                    top.recordSupport(sx0, sx1, sz0, sz1, bot);
                }
            }
        }

        // 计算精确接触点 P
        double px, py, pz;
        if (bestAxis < 3) {
            obbSupportPoint(b, obbB, obbA[0], obbA[1], obbA[2], -nx, -ny, -nz, tmpPtB);
            px = tmpPtB[0] - 0.5 * pen * nx;
            py = tmpPtB[1] - 0.5 * pen * ny;
            pz = tmpPtB[2] - 0.5 * pen * nz;
        } else if (bestAxis < 6) {
            obbSupportPoint(a, obbA, obbB[0], obbB[1], obbB[2], nx, ny, nz, tmpPtA);
            px = tmpPtA[0] + 0.5 * pen * nx;
            py = tmpPtA[1] + 0.5 * pen * ny;
            pz = tmpPtA[2] + 0.5 * pen * nz;
        } else {
            obbSupportPoint(a, obbA, obbB[0], obbB[1], obbB[2], nx, ny, nz, tmpPtA);
            obbSupportPoint(b, obbB, obbA[0], obbA[1], obbA[2], -nx, -ny, -nz, tmpPtB);
            px = 0.5 * (tmpPtA[0] + tmpPtB[0]);
            py = 0.5 * (tmpPtA[1] + tmpPtB[1]);
            pz = 0.5 * (tmpPtA[2] + tmpPtB[2]);
        }

        // 直立动态箱体受水平碰撞时对齐其倾倒转轴与受击前侧支点
        if (Math.abs(ny) < 0.75) {
            if (!a.isStatic() && Math.abs(a.tiltAngle) < 0.02 && Math.abs(a.tiltOmega) < 0.02) {
                a.tiltAboutX = Math.abs(nz) >= Math.abs(nx);
                double halfD = a.tiltAboutX ? a.hz : a.hx;
                a.tiltPivot = halfD;
                double hitDir = a.tiltAboutX ? -nz : -nx;
                double sA = (hitDir >= 0.0) ? 1.0 : -1.0;
                obbA[12] = a.pos.x + (a.tiltAboutX ? 0.0 : sA * halfD);
                obbA[13] = a.pos.y - a.hy;
                obbA[14] = a.pos.z + (a.tiltAboutX ? sA * halfD : 0.0);
            }
            if (!b.isStatic() && Math.abs(b.tiltAngle) < 0.02 && Math.abs(b.tiltOmega) < 0.02) {
                b.tiltAboutX = Math.abs(nz) >= Math.abs(nx);
                double halfD = b.tiltAboutX ? b.hz : b.hx;
                b.tiltPivot = halfD;
                double hitDir = b.tiltAboutX ? nz : nx;
                double sB = (hitDir >= 0.0) ? 1.0 : -1.0;
                obbB[12] = b.pos.x + (b.tiltAboutX ? 0.0 : sB * halfD);
                obbB[13] = b.pos.y - b.hy;
                obbB[14] = b.pos.z + (b.tiltAboutX ? sB * halfD : 0.0);
            }
        }

        double rax = px - obbA[12], ray = py - obbA[13], raz = pz - obbA[14];
        double rbx = px - obbB[12], rby = py - obbB[13], rbz = pz - obbB[14];

        double invIA = a.isStatic() ? 0.0 : 1.0 / Math.max(1e-6, a.effectiveInertia());
        double invIB = b.isStatic() ? 0.0 : 1.0 / Math.max(1e-6, b.effectiveInertia());

        double rCrossNA = a.isStatic() ? 0.0 : (a.tiltAboutX ? (ray * nz - raz * ny) : (ray * nx - rax * ny));
        double rCrossNB = b.isStatic() ? 0.0 : (b.tiltAboutX ? (rby * nz - rbz * ny) : (rby * nx - rbx * ny));

        double effK = a.invMass + b.invMass + invIA * rCrossNA * rCrossNA + invIB * rCrossNB * rCrossNB;
        if (effK <= 0.0) {
            return;
        }

        if (pen > 0.002) {
            double corr = (pen - 0.002) * 0.78 / effK;
            a.translate(-nx * corr * a.invMass, -ny * corr * a.invMass, -nz * corr * a.invMass);
            b.translate(nx * corr * b.invMass, ny * corr * b.invMass, nz * corr * b.invMass);
            if (!a.isStatic()) {
                if (a.pos.y < a.hy) a.pos.y = a.hy;
                a.tiltAngle = clamp(a.tiltAngle - corr * rCrossNA * invIA, -Math.PI * 0.495, Math.PI * 0.495);
            }
            if (!b.isStatic()) {
                if (b.pos.y < b.hy) b.pos.y = b.hy;
                b.tiltAngle = clamp(b.tiltAngle + corr * rCrossNB * invIB, -Math.PI * 0.495, Math.PI * 0.495);
            }
        }

        double vAx = a.vel.x + (a.isStatic() ? 0.0 : (a.tiltAboutX ? 0.0 : a.tiltOmega * ray));
        double vAy = a.vel.y + (a.isStatic() ? 0.0 : (a.tiltAboutX ? -a.tiltOmega * raz : -a.tiltOmega * rax));
        double vAz = a.vel.z + (a.isStatic() ? 0.0 : (a.tiltAboutX ? a.tiltOmega * ray : 0.0));

        double vBx = b.vel.x + (b.isStatic() ? 0.0 : (b.tiltAboutX ? 0.0 : b.tiltOmega * rby));
        double vBy = b.vel.y + (b.isStatic() ? 0.0 : (b.tiltAboutX ? -b.tiltOmega * rbz : -b.tiltOmega * rbx));
        double vBz = b.vel.z + (b.isStatic() ? 0.0 : (b.tiltAboutX ? b.tiltOmega * rby : 0.0));

        double rvx = vBx - vAx;
        double rvy = vBy - vAy;
        double rvz = vBz - vAz;
        double vn = rvx * nx + rvy * ny + rvz * nz;

        if (vn < 0.0) {
            double eEff = (Math.abs(vn) < 0.6) ? 0.0 : 0.28;
            double j = -(1.0 + eEff) * vn / effK;

            double vtx = rvx - vn * nx;
            double vty = rvy - vn * ny;
            double vtz = rvz - vn * nz;
            double vtLen = Math.sqrt(vtx * vtx + vty * vty + vtz * vtz);
            double fx = 0.0, fy = 0.0, fz = 0.0;
            double invLinSum = a.invMass + b.invMass;
            if (vtLen > 1e-8 && invLinSum > 0.0) {
                double jt = Math.min(vtLen / invLinSum, 0.22 * j);
                fx = -jt * (vtx / vtLen);
                fy = -jt * (vty / vtLen);
                fz = -jt * (vtz / vtLen);
            }

            double pxImp = j * nx + fx;
            double pyImp = j * ny + fy;
            double pzImp = j * nz + fz;
            a.applyImpulse(-pxImp, -pyImp, -pzImp);
            b.applyImpulse(pxImp, pyImp, pzImp);
            if (!a.isStatic()) {
                a.tiltOmega -= j * rCrossNA * invIA;
            }
            if (!b.isStatic()) {
                b.tiltOmega += j * rCrossNB * invIB;
            }
        }
        contactCount++;
    }

    private void boxBoxUpright(RigidBlock a, RigidBlock b) {
        double dx = b.pos.x - a.pos.x;
        double dy = b.pos.y - a.pos.y;
        double dz = b.pos.z - a.pos.z;
        double ox = (a.hx + b.hx) - Math.abs(dx);
        double oy = (a.hy + b.hy) - Math.abs(dy);
        double oz = (a.hz + b.hz) - Math.abs(dz);
        if (ox <= 0.0 || oy <= 0.0 || oz <= 0.0) {
            return;
        }

        double nx = 0.0, ny = 0.0, nz = 0.0, pen;
        if (oy <= ox && oy <= oz) {
            ny = (dy >= 0.0) ? 1.0 : -1.0;
            pen = oy;
        } else if (ox <= oz) {
            nx = (dx >= 0.0) ? 1.0 : -1.0;
            pen = ox;
        } else {
            nz = (dz >= 0.0) ? 1.0 : -1.0;
            pen = oz;
        }

        if (ny != 0.0) {
            RigidBlock bot = (ny > 0.0) ? a : b;
            RigidBlock top = (ny > 0.0) ? b : a;
            if (Math.abs(bot.tiltAngle) < 0.75) {
                double sx0 = Math.max(bot.pos.x - bot.hx, top.pos.x - top.hx);
                double sx1 = Math.min(bot.pos.x + bot.hx, top.pos.x + top.hx);
                double sz0 = Math.max(bot.pos.z - bot.hz, top.pos.z - top.hz);
                double sz1 = Math.min(bot.pos.z + bot.hz, top.pos.z + top.hz);
                if (sx1 > sx0 && sz1 > sz0) {
                    top.recordSupport(sx0, sx1, sz0, sz1, bot);
                }
            }
        }

        double invSum = a.invMass + b.invMass;
        if (invSum <= 0.0) {
            return;
        }
        double corr = Math.max(pen - 0.002, 0.0) * 0.8 / invSum;
        a.translate(-nx * corr * a.invMass, -ny * corr * a.invMass, -nz * corr * a.invMass);
        b.translate(nx * corr * b.invMass, ny * corr * b.invMass, nz * corr * b.invMass);

        solveContact(a.vel, a.invMass, b.vel, b.invMass, nx, ny, nz, 0.28, 0.22, impulseBuf);
        a.applyImpulse(-impulseBuf[0], -impulseBuf[1], -impulseBuf[2]);
        b.applyImpulse(impulseBuf[0], impulseBuf[1], impulseBuf[2]);

        if (ny == 0.0 && Math.hypot(impulseBuf[0], impulseBuf[2]) > 0.6) {
            double minY = Math.max(a.pos.y - a.hy, b.pos.y - b.hy);
            double maxY = Math.min(a.pos.y + a.hy, b.pos.y + b.hy);
            double contactY = 0.5 * (minY + maxY);
            if (!a.isStatic()) {
                a.addTiltImpulse(-impulseBuf[0], -impulseBuf[2], contactY);
            }
            if (!b.isStatic()) {
                b.addTiltImpulse(impulseBuf[0], impulseBuf[2], contactY);
            }
        }
        contactCount++;
    }

    private static double obbExtent(RigidBlock b, double[] obb, int worldCoordIdx) {
        return b.hx * Math.abs(obb[3 + worldCoordIdx])
            + b.hy * Math.abs(obb[6 + worldCoordIdx])
            + b.hz * Math.abs(obb[9 + worldCoordIdx]);
    }

    static void obbSupportPoint(RigidBlock b, double[] obb,
                                        double ox, double oy, double oz,
                                        double dx, double dy, double dz,
                                        double[] out3) {
        double relX = ox - obb[0];
        double relY = oy - obb[1];
        double relZ = oz - obb[2];

        double[] hs = {b.hx, b.hy, b.hz};
        double px = obb[0];
        double py = obb[1];
        double pz = obb[2];
        for (int k = 0; k < 3; k++) {
            int off = 3 + k * 3;
            double ax = obb[off], ay = obb[off + 1], az = obb[off + 2];
            double d = dx * ax + dy * ay + dz * az;
            double coord;
            if (Math.abs(d) > 0.05) {
                coord = (d >= 0.0) ? hs[k] : -hs[k];
            } else {
                double proj = relX * ax + relY * ay + relZ * az;
                coord = Math.max(-hs[k], Math.min(hs[k], 0.5 * proj));
            }
            px += coord * ax;
            py += coord * ay;
            pz += coord * az;
        }
        out3[0] = px;
        out3[1] = py;
        out3[2] = pz;
    }

    static boolean testObbSat(RigidBlock a, double[] oa, RigidBlock b, double[] ob, double[] out8) {
        return testObbSat(a,oa,b,ob,out8,0);
    }

    static boolean testObbSat(RigidBlock a, double[] oa, RigidBlock b, double[] ob, double[] out8,
                              double skin) {
        double dx = ob[0] - oa[0];
        double dy = ob[1] - oa[1];
        double dz = ob[2] - oa[2];

        double minScore = 1e9;
        double bestPen = 1e9;
        double bestNx = 0.0, bestNy = 1.0, bestNz = 0.0;
        int bestAxis = 0;

        for (int axis = 0; axis < 15; axis++) {
            double lx, ly, lz;
            if (axis < 3) {
                int off = 3 + axis * 3;
                lx = oa[off]; ly = oa[off + 1]; lz = oa[off + 2];
            } else if (axis < 6) {
                int off = 3 + (axis - 3) * 3;
                lx = ob[off]; ly = ob[off + 1]; lz = ob[off + 2];
            } else {
                int idx = axis - 6;
                int ia = 3 + (idx / 3) * 3;
                int ib = 3 + (idx % 3) * 3;
                double ax = oa[ia], ay = oa[ia + 1], az = oa[ia + 2];
                double bx = ob[ib], by = ob[ib + 1], bz = ob[ib + 2];
                lx = ay * bz - az * by;
                ly = az * bx - ax * bz;
                lz = ax * by - ay * bx;
                double lenSq = lx * lx + ly * ly + lz * lz;
                if (lenSq < 1e-8) {
                    continue;
                }
                double invLen = 1.0 / Math.sqrt(lenSq);
                lx *= invLen; ly *= invLen; lz *= invLen;
            }

            double dist = dx * lx + dy * ly + dz * lz;
            if (dist < 0.0) {
                lx = -lx; ly = -ly; lz = -lz;
                dist = -dist;
            }

            double rA = a.hx * Math.abs(oa[3] * lx + oa[4] * ly + oa[5] * lz)
                + a.hy * Math.abs(oa[6] * lx + oa[7] * ly + oa[8] * lz)
                + a.hz * Math.abs(oa[9] * lx + oa[10] * ly + oa[11] * lz);
            double rB = b.hx * Math.abs(ob[3] * lx + ob[4] * ly + ob[5] * lz)
                + b.hy * Math.abs(ob[6] * lx + ob[7] * ly + ob[8] * lz)
                + b.hz * Math.abs(ob[9] * lx + ob[10] * ly + ob[11] * lz);

            double overlap = (rA + rB) - dist;
            if (overlap <= -skin) {
                return false;
            }
            double score = (axis >= 6) ? overlap * 1.01 + skin * 0.2 : overlap;
            if (score < minScore) {
                minScore = score;
                bestPen = overlap;
                bestNx = lx; bestNy = ly; bestNz = lz;
                bestAxis = axis;
            }
        }

        out8[0] = bestNx;
        out8[1] = bestNy;
        out8[2] = bestNz;
        out8[3] = bestPen;
        out8[4] = bestAxis;
        return true;
    }

    static double computeObbOverlap(RigidBlock a, RigidBlock b, double[] out6) {
        double[] oa = new double[15];
        double[] ob = new double[15];
        double[] res = new double[8];
        a.getWorldObb(oa);
        b.getWorldObb(ob);
        if (!testObbSat(a, oa, b, ob, res)) {
            return 0.0;
        }
        if (out6 != null && out6.length >= 4) {
            out6[0] = res[0]; out6[1] = res[1]; out6[2] = res[2]; out6[3] = res[3];
        }
        return res[3];
    }

    private void softSphere(ElasticSoftBlock soft, SphereProjectile s) {
        if (!s.launched) {
            return;
        }
        soft.bounds(boundsBufA);
        double rSum = s.radius + ElasticSoftBlock.RN;
        if (s.pos.x + s.radius < boundsBufA[0] || s.pos.x - s.radius > boundsBufA[3]
            || s.pos.y + s.radius < boundsBufA[1] || s.pos.y - s.radius > boundsBufA[4]
            || s.pos.z + s.radius < boundsBufA[2] || s.pos.z - s.radius > boundsBufA[5]) {
            return;
        }

        // 1. 球心对软块 6 个实际变形/旋转面平面的碰撞
        soft.computeFacePlanes(faceCentersA, faceNormalsA);
        boolean insideAll = true;
        int bestF = 0;
        double bestSd = -1e9;
        for (int f = 0; f < 6; f++) {
            int off = f * 3;
            double sd = (s.pos.x - faceCentersA[off]) * faceNormalsA[off]
                + (s.pos.y - faceCentersA[off + 1]) * faceNormalsA[off + 1]
                + (s.pos.z - faceCentersA[off + 2]) * faceNormalsA[off + 2];
            if (sd >= rSum) {
                insideAll = false;
                break;
            }
            if (sd > bestSd) {
                bestSd = sd;
                bestF = f;
            }
        }
        if (insideAll) {
            int off = bestF * 3;
            double nx = faceNormalsA[off], ny = faceNormalsA[off + 1], nz = faceNormalsA[off + 2];
            double pen = rSum - bestSd;
            int[] fIdx = ElasticSoftBlock.FACES[bestF];
            double invFace = 1.0 / (4.0 * ElasticSoftBlock.NODE_MASS);
            double invSum = invFace + s.invMass;
            double corr = Math.max(pen - 0.001, 0.0) * 0.75 / invSum;
            soft.movePatch(fIdx, -nx * corr * invFace, -ny * corr * invFace, -nz * corr * invFace);
            s.translate(nx * corr * s.invMass, ny * corr * s.invMass, nz * corr * s.invMass);

            soft.patchVelocity(fIdx, tmpFaceVel);
            solveContact(tmpFaceVel, invFace, s.vel, s.invMass, nx, ny, nz, 0.45, 0.35, impulseBuf);
            soft.applyPatchImpulse(fIdx, -impulseBuf[0], -impulseBuf[1], -impulseBuf[2]);
            s.applyImpulse(impulseBuf[0], impulseBuf[1], impulseBuf[2]);
            contactCount++;
        }

        // 2. 软块 8 个质点与球体的精确点-球碰撞（捕捉棱角碰撞）
        double invNode = 1.0 / ElasticSoftBlock.NODE_MASS;
        double invSumNode = invNode + s.invMass;
        for (int i = 0; i < ElasticSoftBlock.NODE_COUNT; i++) {
            double dx = s.pos.x - soft.px[i];
            double dy = s.pos.y - soft.py[i];
            double dz = s.pos.z - soft.pz[i];
            double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 >= rSum * rSum) {
                continue;
            }
            double d = Math.sqrt(d2);
            double nx = (d > 1e-8) ? dx / d : 0.0;
            double ny = (d > 1e-8) ? dy / d : 1.0;
            double nz = (d > 1e-8) ? dz / d : 0.0;
            double pen = rSum - d;
            double corr = Math.max(pen - 0.001, 0.0) * 0.75 / invSumNode;
            soft.px[i] -= nx * corr * invNode;
            soft.py[i] -= ny * corr * invNode;
            soft.pz[i] -= nz * corr * invNode;
            s.translate(nx * corr * s.invMass, ny * corr * s.invMass, nz * corr * s.invMass);

            tmpNodeVel.set(soft.vx[i], soft.vy[i], soft.vz[i]);
            solveContact(tmpNodeVel, invNode, s.vel, s.invMass, nx, ny, nz, 0.45, 0.35, impulseBuf);
            soft.vx[i] -= impulseBuf[0] * invNode;
            soft.vy[i] -= impulseBuf[1] * invNode;
            soft.vz[i] -= impulseBuf[2] * invNode;
            s.applyImpulse(impulseBuf[0], impulseBuf[1], impulseBuf[2]);
            contactCount++;
        }
        soft.syncCenterPublic();
    }

    private void softBox(ElasticSoftBlock soft, RigidBlock b) {
        if (softContacts.solve(soft,b)) contactCount++;
    }

    private void softSoft(ElasticSoftBlock a, ElasticSoftBlock b) {
        if (softContacts.solve(a,b)) contactCount++;
    }

    public static double solveContact(Vec3 vA, double invA, Vec3 vB, double invB,
                                      double nx, double ny, double nz,
                                      double e, double mu, double[] outP) {
        double invSum = invA + invB;
        if (invSum <= 0.0) {
            outP[0] = outP[1] = outP[2] = 0.0;
            return 0.0;
        }
        double rvx = vB.x - vA.x;
        double rvy = vB.y - vA.y;
        double rvz = vB.z - vA.z;
        double vn = rvx * nx + rvy * ny + rvz * nz;
        if (vn >= 0.0) {
            outP[0] = outP[1] = outP[2] = 0.0;
            return 0.0;
        }
        double eEff = (Math.abs(vn) < 0.6) ? 0.0 : e;
        double j = -(1.0 + eEff) * vn / invSum;

        double vtx = rvx - vn * nx;
        double vty = rvy - vn * ny;
        double vtz = rvz - vn * nz;
        double vtLen = Math.sqrt(vtx * vtx + vty * vty + vtz * vtz);
        double fx = 0.0, fy = 0.0, fz = 0.0;
        if (vtLen > 1e-8) {
            double tx = vtx / vtLen;
            double ty = vty / vtLen;
            double tz = vtz / vtLen;
            double jt = Math.min(vtLen / invSum, mu * j);
            fx = -jt * tx;
            fy = -jt * ty;
            fz = -jt * tz;
        }
        outP[0] = j * nx + fx;
        outP[1] = j * ny + fy;
        outP[2] = j * nz + fz;
        return j;
    }

    public void updateStats() {
        double ke = 0.0;
        double pe = 0.0;
        double ee = slingshot.elasticPotential();
        int rigids = 0;
        int softs = 0;
        int nodes = 0;
        int springs = 0;
        int fluidPts = 0;
        String fStatus = "无水池";
        int knocked = 0;
        int targets = 0;
        maxStrain = 0;

        for (int i = 0; i < entities.size(); i++) {
            PhysicalEntity3D e = entities.get(i);
            ke += e.kineticEnergy();
            pe += e.potentialEnergy(gravityY);
            if (e instanceof FluidPool3D) {
                FluidPool3D fp = (FluidPool3D) e;
                fluidPts += fp.particleCount;
                fStatus = fp.statusText;
            } else if (e instanceof ElasticSoftBlock) {
                ElasticSoftBlock sb = (ElasticSoftBlock) e;
                softs++;
                nodes += ElasticSoftBlock.NODE_COUNT;
                springs += ElasticSoftBlock.SPRING_COUNT;
                ee += sb.elasticEnergy();
                maxStrain = Math.max(maxStrain, sb.maxStrain());
            } else if (!e.isStatic()) {
                rigids++;
                if (e instanceof RigidBlock) {
                    targets++;
                    if (((RigidBlock) e).knockedDown) {
                        knocked++;
                    }
                }
            }
        }
        kineticEnergy = ke;
        potentialEnergy = pe;
        elasticEnergy = ee;
        totalEnergy = ke + pe + ee;
        rigidCount = rigids;
        softCount = softs;
        nodeCount = nodes;
        springCount = springs;
        fluidParticleCount = fluidPts;
        fluidStatus = fStatus;
        knockedCount = knocked;
        totalTargets = targets;

        if (message.startsWith("全部击倒") && knockedCount != totalTargets) message = "";
        if (totalTargets > 0 && knockedCount == totalTargets) {
            message = "全部击倒！用了 " + slingshot.getShots() + " 发";
        }
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
