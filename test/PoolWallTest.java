package com.slingshot3d;

import java.util.*;
import static java.lang.Math.*;

/** 池壁回归。记录物体几何与有限高度墙体的实际相交深度，不把接触留量当成穿入。 */
public final class PoolWallTest {
    private static final SoftContacts sat = new SoftContacts();
    private static int failures, trials;
    private static final double TOLERANCE = 1e-5;
    private static double gap(double x,double c,double h) {return max(0,abs(x-c)-h);}
    private static double overlap(PhysicalEntity3D body, StaticWall wall) {
        if (body instanceof ElasticSoftBlock s) return max(0,sat.measure(s,wall)-SoftContacts.SKIN);
        if (body instanceof RigidBlock b) return PhysicsWorld.computeObbOverlap(b,wall,null);
        SphereProjectile s=(SphereProjectile)body;
        double x=gap(s.pos.x,wall.pos.x,wall.hx), y=gap(s.pos.y,wall.pos.y,wall.hy);
        double z=gap(s.pos.z,wall.pos.z,wall.hz);
        return max(0,s.radius-sqrt(x*x+y*y+z*z));
    }

    private static void run(String label,PhysicsWorld w,PhysicalEntity3D body,int steps,
                            int sideX,int sideZ,boolean over) {
        FluidPool3D p=w.getFluidPool();
        double peak=0;
        boolean crossed=false, cleared=false;
        boolean outside=body.pos.z>p.maxZ+.5;
        for (int i=0;i<steps;i++) {
            w.step();
            if (!body.isFinite() || !Double.isFinite(w.totalEnergy)) throw new AssertionError(label);
            for (StaticWall wall:p.boardWalls()) peak=max(peak,overlap(body,wall));
            // 越顶对照必须能到达池外。低位撞墙则不允许从墙体中间穿出。
            if (body.pos.z>p.maxZ+.65 && body.pos.y>p.wallHeight+.5) cleared=true;
            if (outside && body.pos.z<p.maxZ && body.pos.y<p.wallHeight) crossed=true;
            if (body.pos.y<p.wallHeight && (sideX>0 && body.pos.x>p.maxX ||
                    sideX<0 && body.pos.x<p.minX || sideZ>0 && body.pos.z>p.maxZ ||
                    sideZ<0 && body.pos.z<p.minZ)) crossed=true;
        }
        boolean ok=peak<TOLERANCE && w.rollbackCount==0 && !crossed && (!over || cleared);
        trials++;
        if (!ok) failures++;
        System.out.printf(Locale.ROOT,"%s,%d,%.8f,%s,%s,%d,%s%n",
            label,steps,peak,crossed,cleared,w.rollbackCount,ok?"PASS":"FAIL");
    }
    private static PhysicsWorld basin() {
        PhysicsWorld w=new PhysicsWorld();
        w.entities.clear();
        w.entities.add(new FluidPool3D(-4.5,4.5,13,20,1.4,1.65,40));
        return w;
    }
    private static PhysicalEntity3D make(int kind,double x,double y,double z,double vx,double vz) {
        if (kind==0) {
            ElasticSoftBlock s=new ElasticSoftBlock(x,y,z);
            Arrays.fill(s.vx,vx); Arrays.fill(s.vz,vz); s.syncCenterPublic();
            return s;
        }
        if (kind==1) {
            RigidBlock b=new RigidBlock(x,y,z,.35,.35,.35);
            b.vel.set(vx,0,vz); return b;
        }
        SphereProjectile ball=new SphereProjectile(x,y,z,SphereProjectile.Type.IRON);
        ball.markLaunched(); ball.setVelocity(vx,0,vz);return ball;
    }
    public static void main(String[] args) {
        System.out.println("case,steps,max_overlap_m,low_crossing,over_rim,rollbacks,result");
        String[] kinds={"soft","wood","sphere"};
        for(int k=0;k<3;k++){
            String name=kinds[k];
            // 四个面和四个内角，沿法线或斜向接近，最高初速 40 m/s。
            for(int dx=-1;dx<=1;dx++) for(int dz=-1;dz<=1;dz++) if(dx!=0||dz!=0) {
                for(int speed:new int[]{6,40}){
                    PhysicsWorld w=basin();
                    double v=speed/hypot(dx,dz);
                    var obj=make(k,3.94*dx,0.94,16.5+2.94*dz,v*dx,v*dz);
                    w.entities.add(obj);
                    run(name+"_"+dx+"_"+dz+"_"+speed,w,obj,24,dx,dz,false);
                }
            }
            PhysicsWorld w=basin();
            var obj=make(k,0,3.3,19.05,0,16);w.entities.add(obj);
            run(name+"_above",w,obj,10,0,0,true);
            w=basin();obj=make(k,0,0.84,20.77,0,-18);w.entities.add(obj);
            run(name+"_outside",w,obj,45,0,0,false);
        }
        // 从正上方落在池沿，八个角点都能落在薄墙之外，棱和面仍会撞墙。
        for(double z:new double[]{19.8,20.0,20.15}) {
            PhysicsWorld w=new PhysicsWorld();w.loadLevel(1);
            if(!w.spawnSoft(2,z))throw new AssertionError("spawn");
            run("drop_"+z,w,w.entities.get(w.entities.size()-1),180,0,0,false);
        }
        for(int k=0;k<2;k++) {
            PhysicsWorld w=basin();
            var obj=make(k,0,1,19.45,0,0);w.entities.add(obj);
            for(int i=0;i<3;i++)w.entities.add(make(1,0,1,18.65-i*.75,0,11));
            run(kinds[k]+"_packed",w,obj,70,0,1,false);
        }
        for(double a:new double[]{.2,.65,1.15}){
            PhysicsWorld w=basin();
            RigidBlock r=new RigidBlock(0,.87,18.72,.35,.55,.3);
            r.tiltAngle=a;r.tiltAboutX=true;r.vel.z=9;
            w.entities.add(r);run("tilt_"+a,w,r,65,0,0,false);
        }
        // 模拟其他碰撞将球心推入池壁，两侧均需能退出，不能停在零距离处。
        for(double z:new double[]{20.01,20.11}) {
            PhysicsWorld w=basin();
            var ball=make(2,0,1.16,z,0,0);
            w.entities.add(ball);
            run("embedded_"+z,w,ball,3,0,0,false);
            if((ball.pos.z<20.06)!=(z<20.06)) throw new AssertionError("wrong side");
        }
        if(failures>0)throw new AssertionError(failures+"/"+trials+" pool wall cases failed");
    }
}
