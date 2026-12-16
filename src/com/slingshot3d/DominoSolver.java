package com.slingshot3d;

import java.util.ArrayList;
import java.util.List;

/**
 * 只接管含长牌的接触。先收集本子步的全部接触点，再迭代求速度与位置。
 * 法向从 B 指向 A，A 总是长牌。普通物体仍由原来的物理世界积分。
 */
final class DominoSolver {
    private static final double SKIN = 0.0007;
    private static final int VELOCITY_PASSES = 40;
    private static final int POSITION_PASSES = 10;
    private final ArrayList<Body> bodies = new ArrayList<>();
    private final ArrayList<Contact> contacts = new ArrayList<>();
    private final Body fixed = new Body();
    private final Vec3 point = new Vec3(), offset = new Vec3(), normal = new Vec3();
    private final double[] sat = new double[8];
    private final Vec3[] polygon = vertices(12), clipped = vertices(12);
    private int count, bodyCount;

    private static Vec3[] vertices(int size) {
        Vec3[] v=new Vec3[size];
        for (int i=0; i<size; i++) v[i]=new Vec3();
        return v;
    }

    /** 子步内共用的位置修正量不回写为动能。 */
    private static final class Body {
        PhysicalEntity3D source;
        DominoBlock board;
        final Vec3 center = new Vec3(), velocity = new Vec3(), omega = new Vec3();
        final Vec3 shift = new Vec3(), rotation = new Vec3();
        final double[] box = new double[15];
        final Vec3[] axes = vertices(3);
        final double[] half = new double[3];
        double inv;
        int node;
        boolean supported;

        void reset(PhysicalEntity3D e, int node) {
            this.node=node;
            supported=false;
            source=e;
            board=e instanceof DominoBlock ? (DominoBlock)e : null;
            inv=e.invMass;
            center.set(e.pos);
            velocity.set(e.vel);
            shift.set(0,0,0);
            rotation.set(0,0,0);
            omega.set(0,0,0);
            if (e instanceof RigidBlock) {
                RigidBlock b=(RigidBlock)e;
                b.getWorldObb(box);
                center.set(box[0],box[1],box[2]);
                half[0]=b.hx; half[1]=b.hy; half[2]=b.hz;
                for (int i=0; i<3; i++) axes[i].set(box[3+3*i],box[4+3*i],box[5+3*i]);
                if (board!=null) omega.set(board.spin);
            } else if (node >= 0) {
                ElasticSoftBlock s = (ElasticSoftBlock)e;
                inv=1.0/ElasticSoftBlock.NODE_MASS;
                center.set(s.px[node],s.py[node],s.pz[node]);
                velocity.set(s.vx[node],s.vy[node],s.vz[node]);
            }
        }

        void finish() {
            if (inv==0) return;
            if (node>=0) {
                ElasticSoftBlock s=(ElasticSoftBlock)source;
                s.px[node]+=shift.x; s.py[node]+=shift.y; s.pz[node]+=shift.z;
                s.vx[node]=velocity.x; s.vy[node]=velocity.y; s.vz[node]=velocity.z;
                if (node==ElasticSoftBlock.NODE_COUNT-1) s.syncCenterPublic();
                return;
            }
            if (board!=null && board.keepAtRest(supported,velocity,omega,shift,rotation)) return;
            source.pos.add(shift);
            source.vel.set(velocity);
            if (board!=null) {
                board.spin.set(omega);
                board.rotate(rotation,1);
                if (board.bottom()<0) board.pos.y=board.extentY();
                // 接触解收敛后的微小残差归零，保持静置的木牌稳定。
                if (board.bottom()<0.001 && velocity.lengthSq()<1e-6 && omega.lengthSq()<4e-6) {
                    board.vel.set(0,0,0);
                    board.spin.set(0,0,0);
                }
            } else if (source instanceof SphereProjectile) {
                source.pos.y=Math.max(source.pos.y,((SphereProjectile)source).radius);
            } else if (source instanceof RigidBlock) {
                source.pos.y=Math.max(source.pos.y,((RigidBlock)source).hy);
            }
        }
    }

    /** 沿某一方向的约束，使用接触点速度 v + ω × r 和质心转动惯量。 */
    private static final class Direction {
        final Vec3 d=new Vec3(), ra=new Vec3(), rb=new Vec3();
        final Vec3 wa=new Vec3(), wb=new Vec3();
        double mass, impulse;

        void prepare(Body a, Body b, Vec3 p) {
            ra.set(p).sub(a.center).cross(d,ra);
            a.board.inverseInertia(ra,wa);
            if (b.board!=null) {
                rb.set(p).sub(b.center).cross(d,rb);
                b.board.inverseInertia(rb,wb);
            } else {
                rb.set(0,0,0);
                wb.set(0,0,0);
            }
            mass=1.0/(a.inv+b.inv+ra.dot(wa)+rb.dot(wb));
            impulse=0;
        }

        double speed(Body a, Body b) {
            return d.dot(a.velocity)-d.dot(b.velocity)+ra.dot(a.omega)-rb.dot(b.omega);
        }

        void apply(Body a, Body b, double next) {
            double delta=next-impulse;
            impulse=next;
            a.velocity.addScaled(d,delta*a.inv);
            a.omega.addScaled(wa,delta);
            b.velocity.addScaled(d,-delta*b.inv);
            b.omega.addScaled(wb,-delta);
        }
    }

    private static final class Contact {
        Body a,b;
        final Direction n=new Direction(), u=new Direction(), v=new Direction();
        double target, depth, friction, correction;

        void set(Body a, Body b, Vec3 p, Vec3 dir, double depth, double mu, double e) {
            this.a=a; this.b=b; friction=mu;
            this.depth=Math.max(0,depth-0.00005)*0.92;
            correction=0;
            n.d.set(dir);
            if (Math.abs(dir.y)>0.75) u.d.set(dir.y,-dir.x,0).normalize();
            else u.d.set(-dir.z,0,dir.x).normalize();
            dir.cross(u.d,v.d);
            n.prepare(a,b,p); u.prepare(a,b,p); v.prepare(a,b,p);
            double impact=n.speed(a,b);
            // 只根据接触前的接近速度计算一次回弹目标，静态支撑不反弹。
            target=impact < -0.65 ? -impact*e : 0;
        }

        void solveSpeed() {
            n.apply(a,b,Math.max(0,n.impulse+(target-n.speed(a,b))*n.mass));
            // 库仑摩擦圆盘，两个切向分量共用同一个上限。
            double x=u.impulse-u.mass*u.speed(a,b);
            double y=v.impulse-v.mass*v.speed(a,b);
            double limit=friction*n.impulse;
            double s2=x*x+y*y;
            if (s2>limit*limit) {
                double k=limit/Math.sqrt(s2);
                x*=k; y*=k;
            }
            u.apply(a,b,x); v.apply(a,b,y);
        }

        void solveDepth() {
            double change=n.d.dot(a.shift)-n.d.dot(b.shift)
                + n.ra.dot(a.rotation)-n.rb.dot(b.rotation);
            double delta=Math.max(-correction,(depth-change)*n.mass);
            correction+=delta;
            a.shift.addScaled(n.d,delta*a.inv);
            a.rotation.addScaled(n.wa,delta);
            b.shift.addScaled(n.d,-delta*b.inv);
            b.rotation.addScaled(n.wb,-delta);
        }
    }

    private Body body(PhysicalEntity3D source, int node) {
        if (bodyCount==bodies.size()) bodies.add(new Body());
        Body b=bodies.get(bodyCount++);
        b.reset(source,node);
        return b;
    }

    private void contact(Body a, Body b, Vec3 p, Vec3 dir, double depth, double mu, double e) {
        if (count==contacts.size()) contacts.add(new Contact());
        contacts.get(count++).set(a,b,p,dir,depth,mu,e);
    }

    int solve(List<PhysicalEntity3D> entities, FluidPool3D pool) {
        count=0;
        bodyCount=0;
        for (PhysicalEntity3D e : entities) if (e instanceof DominoBlock) body(e,-1);
        int n=bodyCount;
        if (n==0) return 0;
        // 只把距离木牌足够近的对象加入局部求解器。
        for (PhysicalEntity3D e: entities) {
            if (e instanceof DominoBlock || e instanceof FluidPool3D) continue;
            if (e instanceof SphereProjectile && !((SphereProjectile)e).launched) continue;
            boolean near=false;
            for (int i=0;i<n;i++) {
                if (bodies.get(i).center.distance(e.pos)<1.1+e.boundingRadius()) { near=true; break; }
            }
            if (!near) continue;
            if (e instanceof ElasticSoftBlock) {
                for (int j=0;j<ElasticSoftBlock.NODE_COUNT;j++) body(e,j);
            } else body(e,-1);
        }
        if (pool!=null) {
            for (int i=0;i<n;i++) {
                Vec3 c=bodies.get(i).center;
                if (c.z>=pool.minZ-1.1 && c.z<=pool.maxZ+1.1 && c.y<pool.wallHeight+1.1) {
                    for (StaticWall wall:pool.boardWalls()) body(wall,-1);
                    break;
                }
            }
        }
        for (int i=0; i<n; i++) {
            Body a=bodies.get(i);
            arena(a);
            for (int j=i+1;j<bodyCount;j++) {
                Body b=bodies.get(j);
                double radius=a.board.boundingRadius() + b.source.boundingRadius() + SKIN;
                if (a.center.distance(b.center)>radius) continue;
                if (b.source instanceof RigidBlock) boxes(a,b);
                else sphere(a,b,b.node>=0 ? ElasticSoftBlock.RN : ((SphereProjectile)b.source).radius);
            }
        }
        // 速度修正和几何修正分别迭代。
        for (int k=0; k<VELOCITY_PASSES; k++) {
            for (int i=0;i<count;i++) {
                Contact c=contacts.get(i);
                c.solveSpeed();
                if (k<POSITION_PASSES) c.solveDepth();
            }
        }
        for (int i=0;i<count;i++) {
            Contact c=contacts.get(i);
            if (c.n.impulse<=1e-9) continue;
            if (c.n.d.y>0.05) c.a.supported=true;
            if (c.n.d.y< -0.05) c.b.supported=true;
        }
        for (int i=0;i<bodyCount;i++) bodies.get(i).finish();
        return count;
    }

    private void arena(Body a) {
        int start=count;
        for (int i=0;i<8;i++) {
            Vec3 p=a.board.corner(i,point);
            if (p.y<SKIN) contact(a,fixed,p,normal.set(0,1,0),-p.y,0.64,0.08);
            if (p.y>PhysicsWorld.MAX_Y-SKIN) contact(a,fixed,p,normal.set(0,-1,0),p.y-PhysicsWorld.MAX_Y,0.4,0.12);
            if (p.x<PhysicsWorld.MIN_X+SKIN) contact(a,fixed,p,normal.set(1,0,0),PhysicsWorld.MIN_X-p.x,0.4,0.12);
            if (p.x>PhysicsWorld.MAX_X-SKIN) contact(a,fixed,p,normal.set(-1,0,0),p.x-PhysicsWorld.MAX_X,0.4,0.12);
            if (p.z<PhysicsWorld.MIN_Z+SKIN) contact(a,fixed,p,normal.set(0,0,1),PhysicsWorld.MIN_Z-p.z,0.4,0.12);
            if (p.z>PhysicsWorld.MAX_Z-SKIN) contact(a,fixed,p,normal.set(0,0,-1),p.z-PhysicsWorld.MAX_Z,0.4,0.12);
        }
        // 水平放置时由四角均摊支撑冲量，避免有限次迭代在静止牌上制造偏转。
        if (count-start==4 && a.velocity.y<0 && a.omega.lengthSq()<1e-12 && a.board.bottom()<SKIN) {
            double share=-a.velocity.y/(4*a.inv);
            for(int i=start;i<count;i++) {
                Contact c=contacts.get(i);
                if (c.n.d.y==1) c.n.apply(a,fixed,share);
            }
        }
    }

    private void sphere(Body a, Body b, double radius) {
        offset.set(b.center).sub(a.center);
        point.set(a.center);
        double side=1, minGap=Double.POSITIVE_INFINITY;
        int closest=0;
        for (int i=0; i<3; i++) {
            double q=a.axes[i].dot(offset);
            double gap=a.half[i]-Math.abs(q);
            if (gap<minGap) {
                minGap=gap;
                closest=i;
                side=q<0 ? -1 : 1;
            }
            point.addScaled(a.axes[i],clamp(q,a.half[i]));
        }
        normal.set(point).sub(b.center);
        double distance=normal.length();
        if (distance>radius+SKIN) return;
        double depth=radius-distance;
        if (distance>1e-9) normal.scale(1.0/distance);
        else {
            normal.set(a.axes[closest]).scale(-side);
            point.addScaled(normal,-minGap);
            depth=radius+minGap;
        }
        contact(a,b,point,normal,depth,0.32,b.node>=0 ? 0.16 : 0.8*b.source.restitution);
    }

    private static double clamp(double v, double h) { return Math.max(-h,Math.min(h,v)); }

    private void boxes(Body a, Body b) {
        if (!PhysicsWorld.testObbSat(a.board,a.box,(RigidBlock)b.source,b.box,sat,SKIN)) return;
        normal.set(-sat[0],-sat[1],-sat[2]);
        int best=(int)sat[4];
        if (best>=6) {
            edgePair(a,b,(best-6)/3,(best-6)%3);
            return;
        }
        // 将入射四边形裁到参考面的四条边内。同一面可得到多个有不同力臂的接触点。
        Body ref=best<3 ? a : b, inc=best<3 ? b : a;
        int face=best%3;
        Vec3 outward=offset.set(normal).scale(ref==a ? -1 : 1);
        int id=0;
        for (int i=1;i<3;i++)
            if (Math.abs(inc.axes[i].dot(outward))>Math.abs(inc.axes[id].dot(outward))) id=i;
        double sign=inc.axes[id].dot(outward)>0 ? -1 : 1;
        int u=(id+1)%3, v=(id+2)%3;
        for (int k=0; k<4; k++) {
            polygon[k].set(inc.center).addScaled(inc.axes[id],sign*inc.half[id])
                .addScaled(inc.axes[u],(k==0 || k==3) ? -inc.half[u] : inc.half[u])
                .addScaled(inc.axes[v],k<2 ? -inc.half[v] : inc.half[v]);
        }
        int n=4;
        for (int i=0; i<3; i++) if (i!=face) {
            double mid=ref.center.dot(ref.axes[i]);
            n=clip(polygon,clipped,n,ref.axes[i],1,mid+ref.half[i]);
            n=clip(clipped,polygon,n,ref.axes[i],-1,-mid+ref.half[i]);
        }
        double plane=outward.dot(ref.center)+ref.half[face];
        for (int i=0; i<n; i++) {
            double depth=plane-outward.dot(polygon[i]);
            if (depth < -SKIN) continue;
            point.set(polygon[i]).addScaled(outward,0.5*depth);
            contact(a,b,point,normal,depth,0.43,0.10);
        }
    }

    private static int clip(Vec3[] input, Vec3[] output, int n, Vec3 axis, int sign, double plane) {
        if (n==0) return 0;
        int size=0;
        Vec3 prev=input[n-1];
        double d0=prev.dot(axis)*sign-plane;
        for (int k=0;k<n;k++) {
            Vec3 cur=input[k];
            double d1=cur.dot(axis)*sign-plane;
            if ((d0>0)!=(d1>0)) output[size++].set(cur).sub(prev).scale(d0/(d0-d1)).add(prev);
            if (d1<=0) output[size++].set(cur);
            d0=d1;
            prev=cur;
        }
        return size;
    }

    private final Vec3 edgeA = new Vec3(), edgeB = new Vec3();

    private void edgePair(Body a,Body b,int i,int j) {
        // 分离轴由两条棱的叉积给出，接触位于两条有限线段的最近点之间。
        edgeA.set(a.center);
        edgeB.set(b.center);
        for (int k=0;k<3;k++) {
            if (k!=i) edgeA.addScaled(a.axes[k],a.axes[k].dot(normal)>0 ? -a.half[k] : a.half[k]);
            if (k!=j) edgeB.addScaled(b.axes[k],b.axes[k].dot(normal)>0 ? b.half[k] : -b.half[k]);
        }
        Vec3 u=a.axes[i],v=b.axes[j];
        offset.set(edgeA).sub(edgeB);
        double uv=u.dot(v), x=u.dot(offset), y=v.dot(offset);
        double s=clamp((uv*y-x)/Math.max(1e-9,1-uv*uv),a.half[i]);
        double t=clamp(y+uv*s,b.half[j]);
        s=clamp(uv*t-x,a.half[i]);
        point.set(edgeA).addScaled(u,s).add(edgeB).addScaled(v,t).scale(0.5);
        contact(a,b,point,normal,sat[3],0.43,0.10);
    }
}

