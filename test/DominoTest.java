package com.slingshot3d;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Locale;
import java.util.function.BiConsumer;

/** 短测试由 RegressionTest 自动执行。单独运行 main 会输出较长的输入扫描表。 */
public final class DominoTest {
    private static DominoBlock freeImpact(double x, double y) {
        PhysicsWorld w = new PhysicsWorld();
        w.entities.clear();
        // 离开地面，隔离地面支撑力矩。只计算一次接触，不推进重力。
        DominoBlock d = new DominoBlock(0,0,3,10);
        w.entities.add(d);
        SphereProjectile b = new SphereProjectile(x,3+y,9.605,SphereProjectile.Type.IRON);
        b.setVelocity(0,0,8);
        b.markLaunched();
        w.entities.add(b);
        double energy = b.kineticEnergy();
        double p = b.mass*b.vel.z;
        w.resolveCollisions();
        if (b.kineticEnergy()+d.kineticEnergy()>energy+1e-8
                || Math.abs(d.mass*d.vel.z+b.mass*b.vel.z-p)>1e-8) {
            throw new AssertionError("Impact conservation");
        }
        return d;
    }

    private static DominoBlock board(PhysicsWorld w, int i) {
        return (DominoBlock)w.entities.get(i);
    }

    private static int fallen(PhysicsWorld w) {
        int count=0;
        for (int i=0;i<5;i++) if (board(w,i).knockedDown) count++;
        return count;
    }

    static void run(BiConsumer<String,Boolean> check) {
        DominoBlock center=freeImpact(0,0), high=freeImpact(0,0.58), low=freeImpact(0,-0.58);
        DominoBlock left=freeImpact(-0.24,0.3), right=freeImpact(0.24,0.3);
        check.accept("Board.centralImpact",center.vel.z>0 && center.spin.length()<1e-8);
        check.accept("Board.leverArm",high.spin.x>1 && low.spin.x< -1 && Math.abs(high.spin.x+low.spin.x)<1e-8);
        check.accept("Board.mirrorImpact",left.spin.y>0 && right.spin.y<0 && Math.abs(left.spin.y+right.spin.y)<1e-8);

        PhysicsWorld w=new PhysicsWorld();
        w.loadLevel(2);
        HashSet<java.awt.Color> colors=new HashSet<>();
        for (int k=0;k<360;k++) w.step();
        double drift=0;
        for (int i=0;i<5;i++) {
            DominoBlock d=board(w,i);
            colors.add(d.getBaseColor());
            drift=Math.max(drift,d.pos.distance(d.initPos)+Math.abs(d.tiltAngle));
        }
        check.accept("Board.stationary6s",drift<1e-6 && fallen(w)==0);
        check.accept("Board.distinctFaces",colors.size()==5);

        SphereProjectile light=new SphereProjectile(0,1.2,8.2,SphereProjectile.Type.IRON);
        light.setVelocity(0,0.5,1);
        light.markLaunched();
        w.entities.add(light);
        for(int i=0;i<240;i++) w.step();
        check.accept("Board.weakContact",fallen(w)==0 && w.rollbackCount==0);

        w.loadLevel(2);
        launch(w,200,30);
        int[] onset=new int[5];
        double minY=1, maxPen=0, maxSkew=0;
        double[] overlap=new double[8];
        for (int k=1;k<=360;k++) {
            w.step();
            for (int i=0;i<5;i++) {
                DominoBlock d=board(w,i);
                if (onset[i]==0 && d.tiltAngle>0.08) onset[i]=k;
                minY=Math.min(minY,d.bottom());
                maxPen=Math.max(maxPen,overlap(w,i,overlap));
                for (int a=0;a<3;a++) {
                    maxSkew=Math.max(maxSkew,Math.abs(d.axis[a].dot(d.axis[(a+1)%3])));
                    maxSkew=Math.max(maxSkew,Math.abs(d.axis[a].length()-1));
                }
            }
        }
        boolean ordered=onset[0]>0;
        for (int i=1;i<5;i++) ordered &= onset[i]>onset[i-1];
        System.out.printf(Locale.ROOT,"Board: onset=%s maxOverlap=%.6f m minY=%.8f m%n",Arrays.toString(onset),maxPen,minY);
        check.accept("Board.sequence",ordered && fallen(w)==5 && w.rollbackCount==0);
        check.accept("Board.contactBounds",minY>=-1e-8 && maxPen<0.01);
        check.accept("Board.orthonormal",maxSkew<1e-8);

        Vec3[] rest=new Vec3[5];
        for (int i=0;i<5;i++) rest[i]=board(w,i).pos.copy();
        for (int k=0;k<120;k++) w.step();
        double settled=0;
        for (int i=0;i<5;i++) settled=Math.max(settled,rest[i].distance(board(w,i).pos));
        check.accept("Board.restingStack",settled<0.002);
        // 重新撞击已停稳的牌，不能因为曾经进入休眠就固定不动。
        DominoBlock first=board(w,0);
        Vec3 hit=first.pos.copy().addScaled(first.axis[2],-0.395);
        SphereProjectile again=new SphereProjectile(hit.x,hit.y,hit.z,SphereProjectile.Type.IRON);
        again.vel.set(first.axis[2]).scale(6);
        again.markLaunched();
        w.entities.add(again);
        w.resolveCollisions();
        check.accept("Board.wakeAfterImpact",first.vel.length()+first.spin.length()>0.05);

        w.loadLevel(2);
        launch(w,200,30);
        for (int k=0;k<87;k++) w.step();
        WorldCheckpoint checkpoint=new WorldCheckpoint();
        DominoBlock d=board(w,0);
        checkpoint.capture(w);
        Vec3 before=d.spin.copy(), direction=d.axis[1].copy();
        d.spin.y=Double.NaN;
        d.axis[1].z=Double.NaN;
        boolean rejected=checkpoint.needsRollback(w);
        checkpoint.restore(w);
        check.accept("Board.checkpoint",rejected && d.isFinite() && before.length()>0.05
            && before.distance(d.spin)<1e-10 && direction.distance(d.axis[1])<1e-10);
    }

    private static void launch(PhysicsWorld w,int pull,int angle) {
        w.slingshot.beginAim();
        w.slingshot.aimTo(0,pull,angle,w.gravityY,w.linearDrag);
        w.slingshot.release();
    }

    // 前五个实体为五张牌，第六个为高台。检查牌与牌、牌与高台的重叠深度。
    private static double overlap(PhysicsWorld w,int i,double[] tmp) {
        double max=0;
        for (int j=i+1;j<=5;j++) max=Math.max(max,
            PhysicsWorld.computeObbOverlap(board(w,i),(RigidBlock)w.entities.get(j),tmp));
        return max;
    }

    public static void main(String[] args) {
        System.out.println("material,angle_deg,pull_px,fallen_boards_at_6s,max_overlap_m,min_bottom_m,rollbacks");
        for (SphereProjectile.Type type:SphereProjectile.Type.values()) {
            for (int angle:new int[]{15,30,45}) for(int pull:new int[]{130,155,170,185,200,210,220,235,250,270,286}) {
                PhysicsWorld w=new PhysicsWorld();
                w.loadLevel(2);
                w.setProjectileType(type);
                launch(w,pull,angle);
                double[] tmp=new double[8];
                double minY=1,maxPen=0;
                for(int k=0;k<360;k++) {
                    w.step();
                    for(int i=0;i<5;i++) {
                        minY=Math.min(minY,board(w,i).bottom());
                        maxPen=Math.max(maxPen,overlap(w,i,tmp));
                    }
                }
                System.out.printf(Locale.ROOT,"%s,%d,%d,%d,%.7f,%.7f,%d%n",
                    type,angle,pull,fallen(w),maxPen,minY,w.rollbackCount);
                if (!(minY>=-1e-8 && maxPen<0.01 && w.rollbackCount==0)) throw new AssertionError("Board stability");
            }
        }
    }
}
