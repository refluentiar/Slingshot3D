package com.slingshot3d;

/**
 * 软块之间、软块和普通箱体之间的接触。取变形后的八角点和结构棱做分离轴检测。
 * 每对物体共用一个分离方向，避免双向顶点检测漏掉交叉的棱，或在深穿入时把面推向内部。
 */
final class SoftContacts {
    static final double SKIN = 0.024;
    private static final int[][] EDGES = {
        {0,1},{2,3},{4,5},{6,7}, {0,2},{1,3},{4,6},{5,7}, {0,4},{1,5},{2,6},{3,7}
    };
    private final Hull a = new Hull(), b = new Hull();
    private final Vec3 axis = new Vec3(), n = new Vec3(), u = new Vec3(), v = new Vec3();
    private final double[] impulse = new double[3];
    private double depth;

    private static Vec3[] vectors(int count) {
        Vec3[] array = new Vec3[count];
        for (int i=0;i<count;i++) array[i]=new Vec3();
        return array;
    }

    private static final class Hull {
        final Vec3[] p=vectors(8), edges=vectors(12);
        final Vec3 min=new Vec3(), max=new Vec3(), speed=new Vec3();
        final double[] shape=new double[15], weights=new double[8];
        PhysicalEntity3D body;
        ElasticSoftBlock soft;

        void load(PhysicalEntity3D e) {
            body=e;
            soft=e instanceof ElasticSoftBlock s ? s : null;
            if (soft!=null) {
                for(int i=0;i<8;i++) p[i].set(soft.px[i],soft.py[i],soft.pz[i]);
            } else {
                RigidBlock box=(RigidBlock)e;
                box.getWorldObb(shape);
                for(int i=0;i<8;i++) {
                    double x=(i&1)==0 ? -box.hx : box.hx;
                    double y=(i&2)==0 ? -box.hy : box.hy;
                    double z=(i&4)==0 ? -box.hz : box.hz;
                    p[i].set(shape[0]+x*shape[3]+y*shape[6]+z*shape[9],
                             shape[1]+x*shape[4]+y*shape[7]+z*shape[10],
                             shape[2]+x*shape[5]+y*shape[8]+z*shape[11]);
                }
            }
            min.set(p[0]); max.set(p[0]);
            for(int i=1;i<8;i++) {
                Vec3 q=p[i];
                min.x=Math.min(min.x,q.x); min.y=Math.min(min.y,q.y); min.z=Math.min(min.z,q.z);
                max.x=Math.max(max.x,q.x); max.y=Math.max(max.y,q.y); max.z=Math.max(max.z,q.z);
            }
        }

        void setEdges() {
            for(int i=0;i<12;i++) edges[i].set(p[EDGES[i][1]]).sub(p[EDGES[i][0]]);
        }

        private static double outside(double x,double lo,double hi) {
            return x<lo ? lo-x : Math.max(0,x-hi);
        }

        /** 按离接触面的距离和对面支撑范围分配权重。点速度与冲量使用同一组权重。 */
        double patch(Hull other, Vec3 n, double sign) {
            if(soft==null) {
                speed.set(body.vel);
                return body.invMass;
            }
            double far=-Double.MAX_VALUE;
            for(Vec3 q:p) far=Math.max(far,sign*q.dot(n));
            double sum=0;
            for(int i=0;i<8;i++) {
                Vec3 q=p[i];
                double distance=far-sign*q.dot(n);
                double dx=outside(q.x,other.min.x,other.max.x);
                double dy=outside(q.y,other.min.y,other.max.y);
                double dz=outside(q.z,other.min.z,other.max.z);
                weights[i]=Math.max(0,1-distance/0.10)/(1+18*(dx*dx+dy*dy+dz*dz));
                sum+=weights[i];
            }
            speed.set(0,0,0);
            double inv=0;
            for(int i=0;i<8;i++) {
                double weight=weights[i]/=sum;
                speed.x+=weight*soft.vx[i];
                speed.y+=weight*soft.vy[i];
                speed.z+=weight*soft.vz[i];
                inv+=weight*weight/ElasticSoftBlock.NODE_MASS;
            }
            return inv;
        }

        void push(double[] j,double sign) {
            if(soft==null) {
                body.applyImpulse(sign*j[0],sign*j[1],sign*j[2]);
                return;
            }
            for(int i=0;i<8;i++) {
                double s=sign*weights[i]/ElasticSoftBlock.NODE_MASS;
                soft.vx[i]+=s*j[0];
                soft.vy[i]+=s*j[1];
                soft.vz[i]+=s*j[2];
            }
            soft.syncCenterPublic();
        }

        /** 浅接触局部压缩支撑面，深穿入的多余位移整体平移，避免把结点拉散。 */
        void separate(Vec3 n,double sign,double amount,double invPatch,boolean local) {
            if (amount<=0) return;
            if (soft!=null && local) {
                for(int i=0;i<8;i++) {
                    double d=sign*amount*weights[i]/(ElasticSoftBlock.NODE_MASS*invPatch);
                    soft.px[i]+=n.x*d;
                    soft.py[i]+=n.y*d;
                    soft.pz[i]+=n.z*d;
                }
                soft.syncCenterPublic();
            } else {
                body.translate(sign*n.x*amount,sign*n.y*amount,sign*n.z*amount);
            }
        }

        /** 检查当次校正是否会把接触面推到场地之外。 */
        double room(Vec3 n,double sign,double invPatch,boolean local) {
            if(body.invMass==0) return 0;
            if(local && soft!=null) {
                double free=Double.POSITIVE_INFINITY;
                double r=ElasticSoftBlock.RN;
                for (int i=0;i<8;i++) if (weights[i]>0) {
                    double d=sign*weights[i]/(ElasticSoftBlock.NODE_MASS*invPatch);
                    free=Math.min(free,limit(d*n.x,p[i].x-PhysicsWorld.MIN_X-r,PhysicsWorld.MAX_X-p[i].x-r));
                    free=Math.min(free,limit(d*n.y,p[i].y-r,PhysicsWorld.MAX_Y-p[i].y-r));
                    free=Math.min(free,limit(d*n.z,p[i].z-PhysicsWorld.MIN_Z-r,PhysicsWorld.MAX_Z-p[i].z-r));
                }
                return Math.max(0,free);
            }
            double pad=soft==null ? 0 : ElasticSoftBlock.RN;
            return Math.max(0,Math.min(limit(sign*n.x,min.x-PhysicsWorld.MIN_X-pad,PhysicsWorld.MAX_X-max.x-pad),
                    Math.min(limit(sign*n.y,min.y-pad,PhysicsWorld.MAX_Y-max.y-pad),
                             limit(sign*n.z,min.z-PhysicsWorld.MIN_Z-pad,PhysicsWorld.MAX_Z-max.z-pad))));
        }
        private static double limit(double d,double lo,double hi) {
            return Math.abs(d)<1e-8 ? Double.POSITIVE_INFINITY : d>0 ? hi/d : -lo/d;
        }
    }

    // normal 从 a 指向 b。对包含关系也计算两个方向各自移出所需的距离。
    private boolean test(Vec3 dir) {
        double size=dir.lengthSq();
        if (size<1e-12) return true;
        dir.scale(1/Math.sqrt(size));
        double lowA=a.p[0].dot(dir),highA=lowA, lowB=b.p[0].dot(dir),highB=lowB;
        for(int i=1;i<8;i++) {
            double pa=a.p[i].dot(dir), pb=b.p[i].dot(dir);
            lowA=Math.min(lowA,pa); highA=Math.max(highA,pa);
            lowB=Math.min(lowB,pb); highB=Math.max(highB,pb);
        }
        double forward=highA-lowB, backward=highB-lowA;
        double penetration=SKIN+Math.min(forward,backward);
        if (penetration<=0) return false;
        if (penetration<depth-1e-8) {
            depth=penetration;
            n.set(dir).scale(forward<=backward ? 1 : -1);
        }
        return true;
    }

    private boolean faces(Hull h) {
        // 一个变形四边形的四个顶点可能不共面，检查两种三角剖分。
        for(int[] f:ElasticSoftBlock.FACES) {
            for(int i=0;i<(h.soft==null ? 1 : 4);i++) {
                Vec3 q=h.p[f[i]];
                u.set(h.p[f[(i+1)%4]]).sub(q);
                v.set(h.p[f[(i+3)%4]]).sub(q);
                if(!test(u.cross(v,axis))) return false;
            }
        }
        return true;
    }

    /** 返回两块分离所需的位移，已分开时为零。 */
    double measure(ElasticSoftBlock first,PhysicalEntity3D second) {
        a.load(first); b.load(second);
        if (a.min.x>=b.max.x+SKIN || b.min.x>=a.max.x+SKIN
                || a.min.y>=b.max.y+SKIN || b.min.y>=a.max.y+SKIN
                || a.min.z>=b.max.z+SKIN || b.min.z>=a.max.z+SKIN) return 0;
        depth=Double.POSITIVE_INFINITY;
        if (!test(axis.set(1,0,0)) || !test(axis.set(0,1,0)) || !test(axis.set(0,0,1))
                || !faces(a) || !faces(b)) return 0;
        a.setEdges(); b.setEdges();
        for(Vec3 ea:a.edges) {
            for(int j=0;j<12;j+=b.soft==null ? 4 : 1) {
                if(!test(ea.cross(b.edges[j],axis))) return 0;
            }
        }
        return depth;
    }

    /** 薄壁可能切过棱或面而不包含任何节点。按整个变形体求分离轴，
     *  冲量仅分给接触处的节点，沿同一法向平移以免把相邻节点推向墙的两侧。 */
    boolean solveWall(ElasticSoftBlock block, StaticWall wall) {
        double overlap=measure(block,wall);
        if (overlap<=1e-8) return false;
        double inv=a.patch(b,n,1);
        if (PhysicsWorld.solveContact(a.speed,inv,wall.vel,0,n.x,n.y,n.z,0.32,0.17,impulse)>0)
            a.push(impulse,-1);
        block.translate(-n.x*overlap,-n.y*overlap,-n.z*overlap);
        return true;
    }

    boolean solve(ElasticSoftBlock first,PhysicalEntity3D second) {
        double overlap=measure(first,second);
        if(overlap<=0) return false;
        double invA=a.patch(b,n,1), invB=b.patch(a,n,-1);
        // 分离时 solveContact 返回零，摩擦仅由压向对方的法向冲量产生。
        if(PhysicsWorld.solveContact(a.speed,invA,b.speed,invB,n.x,n.y,n.z,0.32,0.17,impulse)>0) {
            a.push(impulse,-1);
            b.push(impulse,1);
        }
        double distance=Math.max(0,overlap-0.0003)*0.94;
        boolean local=overlap<0.015;
        double ma=local ? invA : first.invMass, mb=local ? invB : second.invMass;
        double roomA=a.room(n,-1,ma,local);
        double da=Math.min(roomA,distance*ma/(ma+mb));
        double db=Math.min(b.room(n,1,mb,local),distance-da);
        da=Math.min(roomA,distance-db);
        a.separate(n,-1,da,ma,local);
        b.separate(n,1,db,mb,local);
        return true;
    }
}
