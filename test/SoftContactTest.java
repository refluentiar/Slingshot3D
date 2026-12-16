package com.slingshot3d;

import java.util.Locale;
import java.util.function.BiConsumer;

/** 旋转叠放、初始重叠、分离冲量、连续添加与播放计时的可复现实验。 */
final class SoftContactTest {
    private static void rotateY(ElasticSoftBlock s,double degrees) {
        double angle=Math.toRadians(degrees), c=Math.cos(angle), t=Math.sin(angle);
        for(int i=0;i<8;i++) {
            double x=s.px[i]-s.pos.x, z=s.pz[i]-s.pos.z;
            s.px[i]=s.pos.x+c*x-t*z;
            s.pz[i]=s.pos.z+t*x+c*z;
        }
        s.syncCenterPublic();
    }

    private static double minDistance(PhysicsWorld w) {
        double d=Double.MAX_VALUE;
        for(int i=0;i<w.entities.size();i++) if(w.entities.get(i) instanceof ElasticSoftBlock a) {
            for(int j=i+1;j<w.entities.size();j++) if(w.entities.get(j) instanceof ElasticSoftBlock b)
                d=Math.min(d,a.pos.distance(b.pos));
        }
        return d;
    }

    private static void stacking(BiConsumer<String,Boolean> check) {
        for(double angle:new double[]{0,22.5,45}) {
            PhysicsWorld w=new PhysicsWorld();
            w.entities.clear();
            ElasticSoftBlock base=new ElasticSoftBlock(0,.48,10);
            ElasticSoftBlock top=new ElasticSoftBlock(0,2.2,10);
            rotateY(top, angle);
            w.entities.add(base);
            w.entities.add(top);
            double minGap=Double.MAX_VALUE;
            for(int k=0;k<360;k++) {
                w.step();
                minGap=Math.min(minGap,top.pos.y-base.pos.y);
            }
            System.out.printf(Locale.ROOT,"Stack %.1f deg: min vertical separation %.4f m, final %.4f m%n",
                angle,minGap,top.pos.y-base.pos.y);
            check.accept("Soft.stack."+angle,minGap>0.70 && top.pos.y>1.25 &&
                    top.pos.y<1.36 && top.vel.length()<0.05 && w.rollbackCount==0);
        }
    }

    private static void contacts(BiConsumer<String,Boolean> check) {
        SoftContacts contacts=new SoftContacts();
        ElasticSoftBlock a=new ElasticSoftBlock(0,1,10);
        ElasticSoftBlock b=new ElasticSoftBlock(0,1,10);
        rotateY(b,45);
        for(int i=0;i<4;i++) contacts.solve(a,b);
        check.accept("Soft.recoverCoincident",a.pos.distance(b.pos)>0.79 &&
            contacts.measure(a,b)<0.001 && a.kineticEnergy()+b.kineticEnergy()<1e-12);
        a=new ElasticSoftBlock(-0.4,1,10);
        b=new ElasticSoftBlock(0.4,1,10);
        a.applyImpulse(-4,0,0);
        b.applyImpulse(4,0,0);
        contacts.solve(a,b);
        check.accept("Soft.noAttraction",a.vel.x==-1 && b.vel.x==1);
        a=new ElasticSoftBlock(-0.4,1,10);
        b=new ElasticSoftBlock(0.4,1,10);
        a.applyImpulse(8,0,1);
        b.applyImpulse(-4,0,0);
        double ke=a.kineticEnergy()+b.kineticEnergy();
        contacts.solve(a,b);
        check.accept("Soft.momentumAndDissipation",Math.abs(a.vel.x+b.vel.x-1)<1e-8
                && Math.abs(a.vel.z+b.vel.z-0.25)<1e-8 && a.kineticEnergy()+b.kineticEnergy()<=ke+1e-9);
        ElasticSoftBlock c=new ElasticSoftBlock(0,1,10);
        rotateY(c,45);
        RigidBlock small=new RigidBlock(0,1,10,0.32,0.32,0.32);
        for (int i=0;i<4;i++) contacts.solve(c,small);
        check.accept("Soft.boxSeparation",contacts.measure(c,small)<0.001 && c.pos.distance(small.pos)>.69);
    }

    private static void additions(BiConsumer<String,Boolean> check) {
        for(int level:new int[]{1,3}) {
            PhysicsWorld w=new PhysicsWorld();
            w.loadLevel(level);
            w.paused=true;
            int original=w.softCount;
            for(int i=0;i<7;i++) w.spawnSoft(0,level==1 ? 15.4 : 10.5);
            check.accept("Soft.spawnWhilePaused.L"+(level+1),w.softCount==original+7 && minDistance(w)>.91);
            w.paused=false;
            double low=Double.MAX_VALUE;
            for(int k=0;k<360;k++) {
                w.step();
                low=Math.min(low,minDistance(w));
            }
            System.out.printf(Locale.ROOT,"L%d repeated spawn: minimum center distance %.4f m, final %.4f m%n",
                level+1,low,minDistance(w));
            check.accept("Soft.repeatedDrop.L"+(level+1),low>0.60 && minDistance(w)>.72 && w.rollbackCount==0);
        }
    }

    private static SphereProjectile isolated(PhysicsWorld w,SphereProjectile.Type type,PlaybackClock.Rate rate) {
        w.playback.select(rate);
        w.setProjectileType(type);
        SphereProjectile ball=w.slingshot.getLoadedProjectile();
        w.entities.removeIf(e->e!=ball);
        w.slingshot.aimTo(0,200,30,w.gravityY,w.linearDrag);
        w.slingshot.release();
        return ball;
    }

    private static void timing(BiConsumer<String,Boolean> check) {
        for (SphereProjectile.Type type:SphereProjectile.Type.values()) {
            PhysicsWorld real=new PhysicsWorld(), fast=new PhysicsWorld();
            SphereProjectile a=isolated(real,type,PlaybackClock.Rate.REAL);
            SphereProjectile b=isolated(fast,type,PlaybackClock.Rate.BRISK);
            double error=0;
            for(int k=0;k<140;k++) {
                real.playback.advance(real,PhysicsWorld.DT);
                fast.playback.advance(fast,PhysicsWorld.DT/1.25);
                error=Math.max(error,a.pos.distance(b.pos)+a.vel.distance(b.vel));
            }
            check.accept("Pace.sameTrajectory."+type,error<1e-10 && real.completedSteps==140 &&
                    fast.completedSteps==140 && real.slingshot.getShots()==1);
        }
        PhysicsWorld w=new PhysicsWorld();
        check.accept("Pace.100ms",w.playback.advance(w,0.1)==7 && w.playback.advance(w,0.1)==8);
        w.paused=true;
        check.accept("Pace.noPauseBacklog",w.playback.advance(w,4)==0);
        w.startExperiment();
        check.accept("Pace.experimentRealTime",w.playback.rate()==PlaybackClock.Rate.REAL &&
            w.playback.advance(w,0.1)==6 && w.experiment.ticks()==6);
    }

    static void run(BiConsumer<String,Boolean> check) {
        stacking(check);
        contacts(check);
        additions(check);
        timing(check);
    }
}
