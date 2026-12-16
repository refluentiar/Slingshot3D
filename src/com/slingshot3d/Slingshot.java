package com.slingshot3d;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;

/**
 * 弹弓基座与双皮筋胡克定律发射状态机：支持弹丸后表面皮兜贴合、发射后欠阻尼往复回弹、松弛垂坠贝塞尔渲染与 3D 预测抛物线。
 */
public class Slingshot {
    public enum State {
        READY("待拉弓"),
        AIMING("瞄准蓄力"),
        LAUNCHING("加速发射"),
        FLYING("飞行回弹");

        public final String label;

        State(String label) {
            this.label = label;
        }
    }

    public static final Vec3 FORK_LEFT = new Vec3(-0.55, 1.85, 0.0);
    public static final Vec3 FORK_RIGHT = new Vec3(0.55, 1.85, 0.0);
    public static final Vec3 POUCH_REST = new Vec3(0.0, 1.85, 0.0);

    public static final double L0 = 0.55;
    public static final double K_BAND = 130.0;
    public static final double C_BAND = 3.2;
    public static final double C_REBOUND = 0.55;
    public static final double AIR_DAMP = 2.0;
    public static final double POUCH_MASS = 0.1;
    public static final double MAX_PULL = 2.6;

    public static final int PRED_POINTS = 31;
    public final double[] predX = new double[PRED_POINTS];
    public final double[] predY = new double[PRED_POINTS];
    public final double[] predZ = new double[PRED_POINTS];
    public final Vec3 predictedV0 = new Vec3();

    private State state = State.READY;
    private final Vec3 pouch = POUCH_REST.copy();
    private final Vec3 pouchVel = new Vec3();
    private SphereProjectile loadedProjectile = null;

    private double launchTimer = 0.0;
    private double flyTimer = 0.0;
    private int shots = 0;

    private final Vec3 tmpForce = new Vec3();
    private final Vec3 tmpCamRight = new Vec3();
    private final Vec3 tmpCamUp = new Vec3();
    private final Vec3 tmpCamFwd = new Vec3();

    public void reset() {
        pouch.set(POUCH_REST);
        pouchVel.set(0.0, 0.0, 0.0);
        loadedProjectile = null;
        launchTimer = 0.0;
        flyTimer = 0.0;
        shots = 0;
        state = State.READY;
        predictedV0.set(0.0, 0.0, 0.0);
    }

    public void reload(SphereProjectile.Type type, ArrayList<PhysicalEntity3D> entities) {
        if (loadedProjectile != null && !loadedProjectile.launched) {
            entities.remove(loadedProjectile);
        }
        // 场景已满时只回收最早的已发射小球，为新球留出一个位置。
        if (entities.size() >= PhysicsWorld.MAX_ENTITIES) {
            for (int i = 0; i < entities.size(); i++) {
                PhysicalEntity3D old = entities.get(i);
                if (old instanceof SphereProjectile && ((SphereProjectile) old).launched) {
                    entities.remove(i);
                    break;
                }
            }
        }
        pouch.set(POUCH_REST);
        pouchVel.set(0.0, 0.0, 0.0);
        launchTimer = 0.0;
        flyTimer = 0.0;
        state = State.READY;

        SphereProjectile ball = new SphereProjectile(POUCH_REST.x, POUCH_REST.y, POUCH_REST.z, type);
        loadedProjectile = ball;
        entities.add(ball);
        predictedV0.set(0.0, 0.0, 0.0);
    }

    public void setLoadedType(SphereProjectile.Type type, ArrayList<PhysicalEntity3D> entities) {
        if (state == State.READY || state == State.AIMING) {
            Vec3 savedPouch = pouch.copy();
            State savedState = state;
            reload(type, entities);
            pouch.set(savedPouch);
            state = savedState;
            if (loadedProjectile != null) {
                loadedProjectile.setPosition(pouch.x, pouch.y, pouch.z);
            }
        }
    }

    public void beginAim() {
        if (state == State.READY && loadedProjectile != null) {
            state = State.AIMING;
        }
    }

    public void aimTo(double dxPix, double dyPix, double elevationDeg, double gravityY, double linearDrag) {
        if (state != State.AIMING && state != State.READY) {
            return;
        }
        if (loadedProjectile == null) {
            return;
        }
        state = State.AIMING;

        double pull = clamp(dyPix / 110.0, 0.0, MAX_PULL);
        double el = Math.toRadians(clamp(elevationDeg, 5.0, 60.0));
        double targetX = POUCH_REST.x + dxPix / 120.0;
        double targetY = POUCH_REST.y - pull * Math.sin(el);
        double targetZ = POUCH_REST.z - pull * Math.cos(el);

        targetX = clamp(targetX, -1.8, 1.8);
        targetY = clamp(targetY, 0.35, 3.2);
        targetZ = clamp(targetZ, -MAX_PULL, 0.0);

        double ox = targetX - POUCH_REST.x;
        double oy = targetY - POUCH_REST.y;
        double oz = targetZ - POUCH_REST.z;
        double len = Math.sqrt(ox * ox + oy * oy + oz * oz);
        if (len > MAX_PULL) {
            double s = MAX_PULL / len;
            targetX = POUCH_REST.x + ox * s;
            targetY = POUCH_REST.y + oy * s;
            targetZ = POUCH_REST.z + oz * s;
        }

        pouch.set(targetX, targetY, targetZ);
        pouchVel.set(0.0, 0.0, 0.0);
        loadedProjectile.setPosition(pouch.x, pouch.y, pouch.z);
        loadedProjectile.setVelocity(0.0, 0.0, 0.0);

        updatePrediction(gravityY, linearDrag);
    }

    public void aimWithCamera(double dxPix, double dyPix, Camera3D cam,
                              double elevationDeg, double gravityY, double linearDrag) {
        if (cam == null) {
            aimTo(dxPix, dyPix, elevationDeg, gravityY, linearDrag);
            return;
        }
        if (state != State.AIMING && state != State.READY) {
            return;
        }
        if (loadedProjectile == null) {
            return;
        }
        state = State.AIMING;

        cam.getBasis(tmpCamRight, tmpCamUp, tmpCamFwd);
        double targetX;
        double targetY;
        double targetZ;

        if (Math.abs(tmpCamRight.z) > 0.65) {
            // 侧视视角：屏幕左右直接对应世界前后 (±Z)，上下拉动控制抛射仰角
            targetX = POUCH_REST.x;
            targetZ = clamp(POUCH_REST.z + (tmpCamRight.z * dxPix) / 110.0, -MAX_PULL, 0.0);
            targetY = clamp(POUCH_REST.y - (dyPix / 110.0), 0.35, 3.2);
        } else {
            double hLen = Math.hypot(tmpCamFwd.x, tmpCamFwd.z);
            double fx = (hLen > 1e-6) ? (tmpCamFwd.x / hLen) : 0.0;
            double fz = (hLen > 1e-6) ? (tmpCamFwd.z / hLen) : 1.0;

            double pull = clamp(-(tmpCamRight.z * dxPix - fz * dyPix) / 110.0, 0.0, MAX_PULL);
            double offsetX = (tmpCamRight.x * dxPix - fx * dyPix) / 120.0;
            double el = Math.toRadians(clamp(elevationDeg, 5.0, 60.0));

            targetX = clamp(POUCH_REST.x + offsetX, -1.8, 1.8);
            targetY = clamp(POUCH_REST.y - pull * Math.sin(el), 0.35, 3.2);
            targetZ = clamp(POUCH_REST.z - pull * Math.cos(el), -MAX_PULL, 0.0);
        }

        double ox = targetX - POUCH_REST.x;
        double oy = targetY - POUCH_REST.y;
        double oz = targetZ - POUCH_REST.z;
        double len = Math.sqrt(ox * ox + oy * oy + oz * oz);
        if (len > MAX_PULL) {
            double s = MAX_PULL / len;
            targetX = POUCH_REST.x + ox * s;
            targetY = POUCH_REST.y + oy * s;
            targetZ = POUCH_REST.z + oz * s;
        }

        pouch.set(targetX, targetY, targetZ);
        pouchVel.set(0.0, 0.0, 0.0);
        loadedProjectile.setPosition(pouch.x, pouch.y, pouch.z);
        loadedProjectile.setVelocity(0.0, 0.0, 0.0);

        updatePrediction(gravityY, linearDrag);
    }

    public void release() {
        if (state != State.AIMING) {
            return;
        }
        double pull = pouch.distance(POUCH_REST);
        if (pull < 0.15 || loadedProjectile == null) {
            pouch.set(POUCH_REST);
            pouchVel.set(0.0, 0.0, 0.0);
            if (loadedProjectile != null) {
                loadedProjectile.setPosition(pouch.x, pouch.y, pouch.z);
            }
            state = State.READY;
            predictedV0.set(0.0, 0.0, 0.0);
            return;
        }
        pouchVel.set(0.0, 0.0, 0.0);
        launchTimer = 0.0;
        state = State.LAUNCHING;
    }

    public void bandForce(Vec3 p, Vec3 v, Vec3 out) {
        bandForceWithDamp(p, v, C_BAND, out);
    }

    public void bandForceWithDamp(Vec3 p, Vec3 v, double cDamp, Vec3 out) {
        out.set(0.0, 0.0, 0.0);
        addSingleBandForce(FORK_LEFT, p, v, cDamp, out);
        addSingleBandForce(FORK_RIGHT, p, v, cDamp, out);
    }

    private void addSingleBandForce(Vec3 anchor, Vec3 p, Vec3 v, double cDamp, Vec3 out) {
        double dx = p.x - anchor.x;
        double dy = p.y - anchor.y;
        double dz = p.z - anchor.z;
        double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-8) {
            return;
        }
        if (len > L0) {
            double nx = dx / len;
            double ny = dy / len;
            double nz = dz / len;
            double f = -K_BAND * (len - L0);
            out.x += f * nx;
            out.y += f * ny;
            out.z += f * nz;

            double vn = v.x * nx + v.y * ny + v.z * nz;
            out.x -= cDamp * vn * nx;
            out.y -= cDamp * vn * ny;
            out.z -= cDamp * vn * nz;
        }
    }

    public double elasticPotential() {
        double lenL = pouch.distance(FORK_LEFT);
        double lenR = pouch.distance(FORK_RIGHT);
        double extL = Math.max(0.0, lenL - L0);
        double extR = Math.max(0.0, lenR - L0);
        return 0.5 * K_BAND * (extL * extL + extR * extR);
    }

    public double pullRatio() {
        return clamp(pouch.distance(POUCH_REST) / MAX_PULL, 0.0, 1.0);
    }

    public void update(double h, double gravityY, SphereProjectile.Type nextType, ArrayList<PhysicalEntity3D> entities) {
        if (state == State.LAUNCHING) {
            double totalMass = POUCH_MASS + (loadedProjectile != null ? loadedProjectile.mass : 0.0);
            bandForce(pouch, pouchVel, tmpForce);
            pouchVel.addScaled(tmpForce, h / totalMass);
            pouch.addScaled(pouchVel, h);
            launchTimer += h;

            if (pouch.z >= 0.0 || launchTimer >= 0.4) {
                if (loadedProjectile != null) {
                    loadedProjectile.setPosition(pouch.x, pouch.y, pouch.z);
                    loadedProjectile.setVelocity(pouchVel.x, pouchVel.y, pouchVel.z);
                    loadedProjectile.markLaunched();

                    Vec3 launchDir = pouchVel.copy();
                    if (launchDir.lengthSq() > 1e-8) {
                        launchDir.normalize();
                    } else {
                        launchDir.set(0.0, 0.0, 1.0);
                    }
                    pouch.addScaled(launchDir, -loadedProjectile.radius);
                    loadedProjectile = null;
                }
                shots++;
                flyTimer = 0.0;
                state = State.FLYING;
            } else if (loadedProjectile != null) {
                loadedProjectile.setPosition(pouch.x, pouch.y, pouch.z);
            }
        } else if (state == State.FLYING) {
            bandForceWithDamp(pouch, pouchVel, C_REBOUND, tmpForce);
            tmpForce.y += POUCH_MASS * gravityY;
            pouchVel.addScaled(tmpForce, h / POUCH_MASS);
            double air = Math.max(0.0, 1.0 - AIR_DAMP * h);
            pouchVel.scale(air);
            pouch.addScaled(pouchVel, h);

            if (pouch.y < 0.1) {
                pouch.y = 0.1;
                if (pouchVel.y < 0.0) {
                    pouchVel.y = -pouchVel.y * 0.3;
                }
            }

            flyTimer += h;
            if (flyTimer >= 3.0) {
                reload(nextType, entities);
            }
        }
    }

    public void predictLaunchVelocity(Vec3 pullPos, double projMass, Vec3 outVel) {
        double h = PhysicsWorld.DT / PhysicsWorld.SUBSTEPS;
        double totalMass = POUCH_MASS + projMass;
        Vec3 p = pullPos.copy();
        Vec3 v = new Vec3();
        Vec3 f = new Vec3();
        double t = 0.0;
        while (p.z < 0.0 && t < 0.4) {
            bandForce(p, v, f);
            v.addScaled(f, h / totalMass);
            p.addScaled(v, h);
            t += h;
        }
        outVel.set(v);
    }

    public void updatePrediction(double gravityY, double linearDrag) {
        double projMass = (loadedProjectile != null) ? loadedProjectile.mass : SphereProjectile.Type.IRON.mass;

        double h = PhysicsWorld.DT / PhysicsWorld.SUBSTEPS;
        Vec3 tmpP = pouch.copy();
        Vec3 tmpV = new Vec3();
        Vec3 f = new Vec3();
        double tLaunch = 0.0;
        double totalMass = POUCH_MASS + projMass;
        while (tmpP.z < 0.0 && tLaunch < 0.4) {
            bandForce(tmpP, tmpV, f);
            tmpV.addScaled(f, h / totalMass);
            tmpP.addScaled(tmpV, h);
            tLaunch += h;
        }

        predictedV0.set(tmpV);
        Vec3 p = tmpP;
        Vec3 v = tmpV;
        predX[0] = p.x;
        predY[0] = p.y;
        predZ[0] = p.z;
        int pointIdx = 1;
        int stepsPerSample = (int) Math.round(0.06 / h);
        int stepCount = 0;
        while (pointIdx < PRED_POINTS) {
            v.y += gravityY * h;
            if (linearDrag > 0.0) {
                v.scale(Math.max(0.0, 1.0 - linearDrag * h));
            }
            p.addScaled(v, h);
            stepCount++;
            if (stepCount >= stepsPerSample) {
                stepCount = 0;
                predX[pointIdx] = p.x;
                predY[pointIdx] = p.y;
                predZ[pointIdx] = p.z;
                pointIdx++;
            }
        }
    }

    /**
     * 计算装填状态下皮兜紧贴弹丸后表面的三维中心位置：ballPos - launchDir * ballRadius。
     */
    public void computeRearPouchCenter(Vec3 out) {
        if (loadedProjectile == null) {
            out.set(pouch);
            return;
        }
        Vec3 launchDir = computeLaunchDir();
        out.set(loadedProjectile.getPos()).addScaled(launchDir, -loadedProjectile.radius);
    }

    private Vec3 computeLaunchDir() {
        Vec3 dir = new Vec3();
        if (state == State.LAUNCHING && pouchVel.lengthSq() > 0.01) {
            dir.set(pouchVel).normalize();
        } else if (pouch.distance(POUCH_REST) > 0.02) {
            dir.set(POUCH_REST).sub(pouch).normalize();
        } else {
            dir.set(0.0, 0.0, 1.0);
        }
        return dir;
    }

    public void collectFaces(List<Face3D> out, Camera3D cam) {
        Color wood = new Color(197, 120, 65);
        Vec3 base = new Vec3(0.0, 0.0, 0.0);
        Vec3 crotch = new Vec3(0.0, 1.1, 0.0);
        Face3D.addBeam(out, cam, base, crotch, 0.075, wood);
        Face3D.addBeam(out, cam, crotch, FORK_LEFT, 0.055, wood);
        Face3D.addBeam(out, cam, crotch, FORK_RIGHT, 0.055, wood);

        Color leatherFill = new Color(101, 51, 34);
        Color leatherEdge = new Color(40, 24, 14);

        if (loadedProjectile != null && state != State.FLYING) {
            Vec3 ballPos = loadedProjectile.getPos();
            double r = loadedProjectile.radius;
            Vec3 launchDir = computeLaunchDir();

            Vec3 worldUp = new Vec3(0.0, 1.0, 0.0);
            Vec3 side = new Vec3();
            worldUp.cross(launchDir, side);
            if (side.lengthSq() < 1e-6) {
                side.set(1.0, 0.0, 0.0);
            } else {
                side.normalize();
            }
            Vec3 perpUp = new Vec3();
            launchDir.cross(side, perpUp).normalize();

            Vec3 rearCenter = ballPos.copy().addScaled(launchDir, -(r + 0.015));
            Vec3 pouchLeft = ballPos.copy().addScaled(launchDir, -r * 0.85).addScaled(side, -r * 0.94);
            Vec3 pouchRight = ballPos.copy().addScaled(launchDir, -r * 0.85).addScaled(side, r * 0.94);

            double halfH = 0.085;
            Vec3 lTop = pouchLeft.copy().addScaled(perpUp, halfH);
            Vec3 lBot = pouchLeft.copy().addScaled(perpUp, -halfH);
            Vec3 cTop = rearCenter.copy().addScaled(perpUp, halfH);
            Vec3 cBot = rearCenter.copy().addScaled(perpUp, -halfH);
            Vec3 rTop = pouchRight.copy().addScaled(perpUp, halfH);
            Vec3 rBot = pouchRight.copy().addScaled(perpUp, -halfH);

            Face3D.addQuad(out, cam, lBot, cBot, cTop, lTop,
                -launchDir.x, -launchDir.y, -launchDir.z, leatherFill, leatherEdge, false);
            Face3D.addQuad(out, cam, cBot, rBot, rTop, cTop,
                -launchDir.x, -launchDir.y, -launchDir.z, leatherFill, leatherEdge, false);

            addBandCurve(out, cam, FORK_LEFT, pouchLeft, 4.0f);
            addBandCurve(out, cam, FORK_RIGHT, pouchRight, 4.0f);
        } else {
            Vec3 pouchLeft = new Vec3(pouch.x - 0.09, pouch.y, pouch.z);
            Vec3 pouchRight = new Vec3(pouch.x + 0.09, pouch.y, pouch.z);
            Vec3 p0 = new Vec3(pouchLeft.x, pouchLeft.y - 0.06, pouchLeft.z);
            Vec3 p1 = new Vec3(pouchRight.x, pouchRight.y - 0.06, pouchRight.z);
            Vec3 p2 = new Vec3(pouchRight.x, pouchRight.y + 0.06, pouchRight.z);
            Vec3 p3 = new Vec3(pouchLeft.x, pouchLeft.y + 0.06, pouchLeft.z);
            Face3D.addQuad(out, cam, p0, p1, p2, p3, 0.0, 0.0, -1.0, leatherFill, leatherEdge, false);

            addBandCurve(out, cam, FORK_LEFT, pouchLeft, 3.8f);
            addBandCurve(out, cam, FORK_RIGHT, pouchRight, 3.8f);
        }
    }

    private void addBandCurve(List<Face3D> out, Camera3D cam, Vec3 anchor, Vec3 attach, float width) {
        double len = anchor.distance(attach);
        double ext = Math.max(0.0, len - L0);
        double tension = clamp(ext / 2.2, 0.0, 1.0);

        Color bandColor = tension<0.5
                ? SceneColors.mix(SceneColors.GOLD, new Color(0xFF913C), tension*2)
                : SceneColors.mix(new Color(0xFF913C), new Color(0xFF4B45), tension*2-1);

        double taut = clamp(ext / 0.22, 0.0, 1.0);
        double slackFactor = (1.0 - taut) * (1.0 - taut);
        double geometricSlack = Math.sqrt(Math.max(0.0, L0 * L0 - len * len)) * 0.35;
        double sag = 0.22 * slackFactor + Math.min(0.18, geometricSlack);

        Vec3 ctrl = new Vec3(
            0.5 * (anchor.x + attach.x),
            0.5 * (anchor.y + attach.y) - 2.0 * sag,
            0.5 * (anchor.z + attach.z)
        );

        final int segments = 8;
        Vec3 prev = anchor.copy();
        Vec3 curr = new Vec3();
        for (int i = 1; i <= segments; i++) {
            double t = (double) i / segments;
            double omt = 1.0 - t;
            double bx = omt * omt * anchor.x + 2.0 * omt * t * ctrl.x + t * t * attach.x;
            double by = omt * omt * anchor.y + 2.0 * omt * t * ctrl.y + t * t * attach.y;
            double bz = omt * omt * anchor.z + 2.0 * omt * t * ctrl.z + t * t * attach.z;
            if (by < 0.03) {
                by = 0.03;
            }
            curr.set(bx, by, bz);
            Face3D.addLine(out, cam, prev, curr, bandColor, width);
            prev.set(curr);
        }
    }

    public void captureState(double[] out10) {
        out10[0] = state.ordinal();
        out10[1] = pouch.x;
        out10[2] = pouch.y;
        out10[3] = pouch.z;
        out10[4] = pouchVel.x;
        out10[5] = pouchVel.y;
        out10[6] = pouchVel.z;
        out10[7] = launchTimer;
        out10[8] = flyTimer;
        out10[9] = shots;
    }

    public void restoreState(double[] in10, SphereProjectile loaded) {
        int ord = Math.max(0, Math.min(State.values().length - 1, (int) Math.round(in10[0])));
        this.state = State.values()[ord];
        this.pouch.set(in10[1], in10[2], in10[3]);
        this.pouchVel.set(in10[4], in10[5], in10[6]);
        this.launchTimer = in10[7];
        this.flyTimer = in10[8];
        this.shots = (int) Math.round(in10[9]);
        this.loadedProjectile = loaded;
    }

    public State getState() {
        return state;
    }

    public Vec3 getPouch() {
        return pouch;
    }

    public Vec3 getPouchVel() {
        return pouchVel;
    }

    public SphereProjectile getLoadedProjectile() {
        return loadedProjectile;
    }

    public int getShots() {
        return shots;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
