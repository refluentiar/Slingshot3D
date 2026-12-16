package com.slingshot3d;

import java.util.ArrayList;

/**
 * 物理世界检查点事务备份：在每个 tick 前预分配并保存刚体、软体节点、流体粒子与弹弓状态，
 * 若检测出 NaN/Infinity、极端超速或穿地越界，则自动回滚至上一个稳定状态。
 */
public class WorldCheckpoint {
    private double[][] rotations = new double[0][];
    private int capEntities = 0;
    private int savedEntityCount = 0;
    private PhysicalEntity3D[] refs = new PhysicalEntity3D[0];
    private double[] ex = new double[0];
    private double[] ey = new double[0];
    private double[] ez = new double[0];
    private double[] evx = new double[0];
    private double[] evy = new double[0];
    private double[] evz = new double[0];

    // 刚体额外状态
    private double[] bhx = new double[0];
    private double[] bhy = new double[0];
    private double[] bhz = new double[0];
    private double[] btilt = new double[0];
    private double[] bomega = new double[0];
    private boolean[] baboutX = new boolean[0];
    private double[] bpivot = new double[0];
    private boolean[] bknocked = new boolean[0];

    // 弹丸额外状态
    private boolean[] blaunched = new boolean[0];
    private double[] bskip = new double[0];

    // 软体 8 节点备份（按软体索引顺序）
    private int capSofts = 0;
    private double[] spx = new double[0], spy = new double[0], spz = new double[0];
    private double[] svx = new double[0], svy = new double[0], svz = new double[0];

    // 流体粒子备份（假设单关卡至多 1 个水池）
    private int capFluid = 0;
    private int savedFluidCount = 0;
    private double[] fOutside = new double[0];
    private double[] fpx = new double[0], fpy = new double[0], fpz = new double[0];
    private double[] fvx = new double[0], fvy = new double[0], fvz = new double[0];

    // 弹弓与时间状态
    private final double[] slingState = new double[10];
    private SphereProjectile savedLoadedProj = null;
    private double savedSimTime = 0.0;
    private boolean valid = false;

    private void ensureEntityCap(int n) {
        if (n <= capEntities) {
            return;
        }
        int newCap = Math.max(n, capEntities * 2 + 16);
        refs = new PhysicalEntity3D[newCap];
        rotations = new double[newCap][];
        ex = new double[newCap]; ey = new double[newCap]; ez = new double[newCap];
        evx = new double[newCap]; evy = new double[newCap]; evz = new double[newCap];
        bhx = new double[newCap]; bhy = new double[newCap]; bhz = new double[newCap];
        btilt = new double[newCap]; bomega = new double[newCap];
        baboutX = new boolean[newCap]; bpivot = new double[newCap]; bknocked = new boolean[newCap];
        blaunched = new boolean[newCap]; bskip = new double[newCap];
        capEntities = newCap;
    }

    private void ensureSoftCap(int softs) {
        if (softs <= capSofts) {
            return;
        }
        int newCap = Math.max(softs, capSofts * 2 + 4);
        int len = newCap * ElasticSoftBlock.NODE_COUNT;
        spx = new double[len]; spy = new double[len]; spz = new double[len];
        svx = new double[len]; svy = new double[len]; svz = new double[len];
        capSofts = newCap;
    }

    private void ensureFluidCap(int count) {
        if (count <= capFluid) {
            return;
        }
        int newCap = Math.max(count, capFluid * 2 + 64);
        fpx = new double[newCap]; fpy = new double[newCap]; fpz = new double[newCap];
        fvx = new double[newCap]; fvy = new double[newCap]; fvz = new double[newCap];
        fOutside = new double[newCap];
        capFluid = newCap;
    }

    public void capture(PhysicsWorld world) {
        ArrayList<PhysicalEntity3D> list = world.entities;
        int n = list.size();
        ensureEntityCap(n);
        // 扩容会替换数组，必须在复制第一个软块之前完成。
        int softCount = 0;
        for (PhysicalEntity3D entity : list) {
            if (entity instanceof ElasticSoftBlock) softCount++;
        }
        ensureSoftCap(softCount);
        java.util.Arrays.fill(refs, n, Math.max(n, savedEntityCount), null);
        savedEntityCount = n;

        int softIdx = 0;
        savedFluidCount = 0;
        for (int i = 0; i < n; i++) {
            PhysicalEntity3D e = list.get(i);
            refs[i] = e;
            ex[i] = e.pos.x; ey[i] = e.pos.y; ez[i] = e.pos.z;
            evx[i] = e.vel.x; evy[i] = e.vel.y; evz[i] = e.vel.z;

            if (e instanceof RigidBlock) {
                RigidBlock rb = (RigidBlock) e;
                bhx[i] = rb.hx; bhy[i] = rb.hy; bhz[i] = rb.hz;
                btilt[i] = rb.tiltAngle;
                bomega[i] = rb.tiltOmega;
                baboutX[i] = rb.tiltAboutX;
                bpivot[i] = rb.tiltPivot;
                bknocked[i] = rb.knockedDown;
                if (rb instanceof DominoBlock) {
                    if (rotations[i]==null) rotations[i]=new double[13];
                    ((DominoBlock)rb).captureRotation(rotations[i]);
                }
            } else if (e instanceof SphereProjectile) {
                SphereProjectile sp = (SphereProjectile) e;
                blaunched[i] = sp.launched;
                bskip[i] = sp.skipCooldown;
            } else if (e instanceof ElasticSoftBlock) {
                ElasticSoftBlock sb = (ElasticSoftBlock) e;
                int off = softIdx * ElasticSoftBlock.NODE_COUNT;
                System.arraycopy(sb.px, 0, spx, off, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(sb.py, 0, spy, off, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(sb.pz, 0, spz, off, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(sb.vx, 0, svx, off, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(sb.vy, 0, svy, off, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(sb.vz, 0, svz, off, ElasticSoftBlock.NODE_COUNT);
                softIdx++;
            } else if (e instanceof FluidPool3D) {
                FluidPool3D fp = (FluidPool3D) e;
                ensureFluidCap(fp.particleCount);
                savedFluidCount = fp.particleCount;
                System.arraycopy(fp.outsideTimer, 0, fOutside, 0, savedFluidCount);
                System.arraycopy(fp.px, 0, fpx, 0, savedFluidCount);
                System.arraycopy(fp.py, 0, fpy, 0, savedFluidCount);
                System.arraycopy(fp.pz, 0, fpz, 0, savedFluidCount);
                System.arraycopy(fp.vx, 0, fvx, 0, savedFluidCount);
                System.arraycopy(fp.vy, 0, fvy, 0, savedFluidCount);
                System.arraycopy(fp.vz, 0, fvz, 0, savedFluidCount);
            }
        }

        world.slingshot.captureState(slingState);
        savedLoadedProj = world.slingshot.getLoadedProjectile();
        savedSimTime = world.simTime;
        valid = true;
    }

    public boolean needsRollback(PhysicsWorld world) {
        ArrayList<PhysicalEntity3D> list = world.entities;
        for (int i = 0; i < list.size(); i++) {
            PhysicalEntity3D e = list.get(i);
            if (!e.isFinite()) {
                return true;
            }
            if (!(e instanceof FluidPool3D)) {
                if (e.vel.lengthSq() > 100.0 * 100.0 || e.pos.y < -0.5) {
                    return true;
                }
            } else {
                FluidPool3D fp = (FluidPool3D) e;
                for (int p = 0; p < fp.particleCount; p++) {
                    if (fp.py[p] < -0.5 || (fp.vx[p] * fp.vx[p] + fp.vy[p] * fp.vy[p] + fp.vz[p] * fp.vz[p]) > 100.0 * 100.0) {
                        return true;
                    }
                }
            }
        }
        return !world.slingshot.getPouch().isFinite() || !world.slingshot.getPouchVel().isFinite();
    }

    public void restore(PhysicsWorld world) {
        if (!valid) {
            return;
        }
        world.entities.clear();
        int softIdx = 0;
        for (int i = 0; i < savedEntityCount; i++) {
            PhysicalEntity3D e = refs[i];
            e.pos.set(ex[i], ey[i], ez[i]);
            e.vel.set(evx[i], evy[i], evz[i]);
            if (e instanceof RigidBlock) {
                RigidBlock rb = (RigidBlock) e;
                rb.hx = bhx[i]; rb.hy = bhy[i]; rb.hz = bhz[i];
                rb.tiltAngle = btilt[i];
                rb.tiltOmega = bomega[i];
                rb.tiltAboutX = baboutX[i];
                rb.tiltPivot = bpivot[i];
                rb.knockedDown = bknocked[i];
                if (rb instanceof DominoBlock) ((DominoBlock)rb).restoreRotation(rotations[i]);
            } else if (e instanceof SphereProjectile) {
                SphereProjectile sp = (SphereProjectile) e;
                sp.launched = blaunched[i];
                sp.skipCooldown = bskip[i];
                sp.clearTrail();
            } else if (e instanceof ElasticSoftBlock) {
                ElasticSoftBlock sb = (ElasticSoftBlock) e;
                int off = softIdx * ElasticSoftBlock.NODE_COUNT;
                System.arraycopy(spx, off, sb.px, 0, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(spy, off, sb.py, 0, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(spz, off, sb.pz, 0, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(svx, off, sb.vx, 0, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(svy, off, sb.vy, 0, ElasticSoftBlock.NODE_COUNT);
                System.arraycopy(svz, off, sb.vz, 0, ElasticSoftBlock.NODE_COUNT);
                softIdx++;
            } else if (e instanceof FluidPool3D) {
                FluidPool3D fp = (FluidPool3D) e;
                int cnt = Math.min(fp.particleCount, savedFluidCount);
                System.arraycopy(fpx, 0, fp.px, 0, cnt);
                System.arraycopy(fpy, 0, fp.py, 0, cnt);
                System.arraycopy(fpz, 0, fp.pz, 0, cnt);
                System.arraycopy(fvx, 0, fp.vx, 0, cnt);
                System.arraycopy(fvy, 0, fp.vy, 0, cnt);
                System.arraycopy(fvz, 0, fp.vz, 0, cnt);
                System.arraycopy(fOutside, 0, fp.outsideTimer, 0, cnt);
                fp.rebuildGrid();
            }
            world.entities.add(e);
        }
        world.slingshot.restoreState(slingState, savedLoadedProj);
        world.simTime = savedSimTime;
        world.rollbackCount++;
        world.message = "数值异常，已从检查点回滚";
    }
}
