package com.slingshot3d;

import java.awt.Color;
import java.awt.Graphics2D;
import java.util.Arrays;
import java.util.List;

/**
 * 独立的长牌刚体。pos 始终是质心，hx、hy、hz 始终是局部半尺寸。
 * 三根正交轴同时描述碰撞盒、绘制顶点和惯性张量，不在倒平时交换宽高。
 */
public final class DominoBlock extends RigidBlock {
    final Vec3[] axis = {new Vec3(1,0,0), new Vec3(0,1,0), new Vec3(0,0,1)};
    final Vec3 spin = new Vec3();                         // 世界坐标角速度，rad/s
    private final double[] inertia;
    private final Vec3 momentum = new Vec3(), midSpin = new Vec3();
    private final Vec3[] oldAxes = {new Vec3(), new Vec3(), new Vec3()};
    private final int index;
    private static final int REST_LIMIT = PhysicsWorld.SUBSTEPS * 24;
    private int quietSteps;

    public DominoBlock(int index, double x, double y, double z) {
        super(x, y, z, 0.32, 0.80, 0.14, 3.2);
        this.index = index;
        if (y==hy) quietSteps = REST_LIMIT;
        inertia = new double[]{mass * (hy*hy + hz*hz)/3, mass * (hx*hx + hz*hz)/3,
                               mass * (hx*hx + hy*hy)/3};
    }

    /** 按局部主轴投影，结果再转回世界坐标。 */
    void inverseInertia(Vec3 input, Vec3 out) {
        out.set(0,0,0);
        for (int i = 0; i < 3; i++) out.addScaled(axis[i], axis[i].dot(input)/inertia[i]);
    }

    /** Rodrigues 旋转公式，支持任意方向的偏心碰撞。 */
    void rotate(Vec3 w, double h) {
        double speed = w.length();
        if (speed < 1e-12) return;
        double c = Math.cos(speed*h), s = Math.sin(speed*h) / speed;
        double t = (1.0-c)/(speed*speed);
        for (Vec3 u : axis) {
            double p = t*w.dot(u);
            u.set(c*u.x + s*(w.y*u.z - w.z*u.y) + p*w.x,
                  c*u.y + s*(w.z*u.x - w.x*u.z) + p*w.y,
                  c*u.z + s*(w.x*u.y - w.y*u.x) + p*w.z);
        }
        axis[0].normalize();
        axis[0].cross(axis[1], axis[2]).normalize();
        axis[2].cross(axis[0], axis[1]);
    }

    @Override public void update(double h, double g) {
        if (quietSteps == REST_LIMIT && (vel.lengthSq()>1e-12 || spin.lengthSq()>1e-12)) quietSteps=0;
        vel.y += g*h;
        vel.scale(1 - 0.015*h);
        // 休眠时仍让重力和新碰撞参与接触计算，支撑消失或再次受撞即可唤醒。
        if (quietSteps == REST_LIMIT) return;
        pos.addScaled(vel, h);
        if (spin.lengthSq() < 1e-20) return;
        // 自由飞行时以角动量为基准在半步处估计角速度，避免长牌翻滚时能量发散。
        spin.scale(1 - 0.085*h);
        momentum.set(0,0,0);
        for (int i=0; i<3; i++) {
            oldAxes[i].set(axis[i]);
            momentum.addScaled(axis[i], inertia[i] * spin.dot(axis[i]));
        }
        rotate(spin, h/2);
        inverseInertia(momentum, midSpin);
        for (int i=0; i<3; i++) axis[i].set(oldAxes[i]);
        rotate(midSpin, h);
        inverseInertia(momentum, spin);
    }

    boolean keepAtRest(boolean supported, Vec3 velocity, Vec3 omega, Vec3 shift, Vec3 rotation) {
        if (!supported || velocity.lengthSq()>0.022*0.022 || omega.lengthSq()>0.035*0.035
                || shift.lengthSq()>0.0008*0.0008 || rotation.lengthSq()>0.001*0.001) {
            quietSteps=0;
            return false;
        }
        if (quietSteps < REST_LIMIT) quietSteps++;
        if (quietSteps < REST_LIMIT) return false;
        if (bottom()<0) pos.y=extentY();
        vel.set(0,0,0);
        spin.set(0,0,0);
        return true;
    }

    /** 地面支撑由接触求解器处理；此处只统计倒伏，不施加额外转矩。 */
    @Override public void applyOverhangTopple(double h, double g) {
        tiltAngle = Math.acos(Math.max(-1, Math.min(1, axis[1].y)));
        tiltOmega = spin.length();
        if (tiltAngle >= Math.toRadians(45)) knockedDown = true;
    }

    @Override public void getWorldObb(double[] out) {
        out[0]=pos.x; out[1]=pos.y; out[2]=pos.z;
        for (int i=0; i<3; i++) {
            out[3+3*i]=axis[i].x; out[4+3*i]=axis[i].y; out[5+3*i]=axis[i].z;
        }
        out[12]=pos.x; out[13]=pos.y; out[14]=pos.z;
    }

    Vec3 corner(int i, Vec3 out) {
        return out.set(pos).addScaled(axis[0], (i&1)==0 ? -hx : hx)
                           .addScaled(axis[1], (i&2)==0 ? -hy : hy)
                           .addScaled(axis[2], (i&4)==0 ? -hz : hz);
    }

    double half(int i) { return i==0 ? hx : i==1 ? hy : hz; }
    double extentY() {
        return hx*Math.abs(axis[0].y) + hy*Math.abs(axis[1].y) + hz*Math.abs(axis[2].y);
    }
    double bottom() { return pos.y - extentY(); }

    @Override public boolean isFinite() {
        return super.isFinite() && spin.isFinite() && axis[0].isFinite() && axis[1].isFinite() && axis[2].isFinite();
    }

    @Override public double kineticEnergy() {
        double e = super.kineticEnergy();
        for (int i=0; i<3; i++) {
            double v = spin.dot(axis[i]);
            e += 0.5 * inertia[i]*v*v;
        }
        return e;
    }

    void captureRotation(double[] data) {
        data[12]=quietSteps;
        for (int i=0; i<4; i++) {
            Vec3 v = i < 3 ? axis[i] : spin;
            data[i*3] = v.x; data[i*3+1] = v.y; data[i*3+2] = v.z;
        }
    }

    void restoreRotation(double[] data) {
        quietSteps=(int)data[12];
        for (int i=0; i<4; i++) {
            Vec3 v = i < 3 ? axis[i] : spin;
            v.set(data[i*3], data[i*3+1], data[i*3+2]);
        }
    }

    @Override protected Color getBaseColor() {
        return tintUnderwater(SceneColors.domino(index), submergedRatio);
    }

    @Override public void collectFaces(List<Face3D> out, Camera3D cam) {
        Vec3[] p = new Vec3[8];
        for (int i=0; i<8; i++) p[i]=corner(i, new Vec3());
        Color face=getBaseColor();
        Color edge=SceneColors.mix(face, new Color(0x172840), 0.58);
        Color cap=SceneColors.mix(face, SceneColors.IVORY, 0.27);
        Vec3 u=axis[0], v=axis[1], w=axis[2];
        Face3D.addQuad(out,cam,p[0],p[4],p[6],p[2], -u.x,-u.y,-u.z,face,edge,true);
        Face3D.addQuad(out,cam,p[1],p[5],p[7],p[3],  u.x, u.y, u.z,face,edge,true);
        Face3D.addQuad(out,cam,p[0],p[1],p[5],p[4], -v.x,-v.y,-v.z,cap,edge,true);
        Face3D.addQuad(out,cam,p[2],p[3],p[7],p[6],  v.x, v.y, v.z,cap,edge,true);
        for (int sign=-1; sign<=1; sign+=2) {
            int i=sign<0 ? 0 : 4;
            Face3D broad=Face3D.addQuad(out,cam,p[i],p[i+1],p[i+3],p[i+2],
                        sign*w.x,sign*w.y,sign*w.z,face,edge,true);
            if (broad!=null) decorate(broad, cam, sign*hz);
        }
    }

    /** 用局部坐标定义白色点数和分隔条，投影后斜视时自然变成椭圆。 */
    private void decorate(Face3D face, Camera3D cam, double z) {
        Vec3 origin=new Vec3().set(pos).addScaled(axis[2],z);
        Vec3 p=new Vec3();
        double[] xy=new double[3];
        double[] xy2=new double[3];
        if (!cam.project(p.set(origin).addScaled(axis[0],-0.26),xy)
                || !cam.project(p.set(origin).addScaled(axis[0],0.26),xy2)) return;
        if (Math.hypot(xy2[0]-xy[0],xy2[1]-xy[1])<3) return;
        Color ink=tintUnderwater(SceneColors.IVORY,submergedRatio);
        float thickness=(float)Math.max(1.0,cam.focal()*0.015/face.depth);
        face.decorate(Face3D.line(xy[0],xy[1],xy2[0],xy2[1],face.depth,ink,thickness));
        for (int half=0;half<2;half++) {
            int number=half==0 ? index+1 : 5-index;
            for (int j=0; j<5; j++) {
                if (j==0 && number%2==0 || j>0 && (number<2 || j>2 && number<4)) continue;
                double x = j==0 ? 0 : (j==1 || j==3 ? -0.145 : 0.145);
                double y = half==0 ? 0.40 : -0.40;
                y += j==0 ? 0 : (j==1 || j==4 ? -0.17 : 0.17);
                int[] xs=new int[16], ys=new int[16];
                for (int k=0;k<xs.length;k++) {
                    double a=k*2*Math.PI/xs.length;
                    p.set(origin).addScaled(axis[0],x+0.064*Math.cos(a)).addScaled(axis[1],y+0.064*Math.sin(a));
                    if (!cam.project(p,xy)) return;
                    xs[k]=(int)Math.round(xy[0]);
                    ys[k]=(int)Math.round(xy[1]);
                }
                face.decorate(Face3D.polygon(xs,ys,xs.length,face.depth,ink,null,0));
            }
        }
    }

    @Override public void drawShadow(Graphics2D g, Camera3D cam) {
        // 用斜向平行光将八个角点投到地面，再求凸包。底棱接触处没有偏移。
        Vec3[] p = new Vec3[8];
        for (int i=0;i<8;i++) {
            Vec3 v=p[i]=corner(i,new Vec3());
            v.x+=0.28*v.y;
            v.z+=0.21*v.y;
        }
        Arrays.sort(p,(a,b) -> a.x==b.x ? Double.compare(a.z,b.z) : Double.compare(a.x,b.x));
        Vec3[] hull = new Vec3[16];
        int n=0;
        for (int j=0; j<2; j++) {
            int start = n;
            for (int k=0;k<8;k++) {
                Vec3 v = p[j==0 ? k : 7-k];
                while (n>=start+2 && turn(hull[n-2],hull[n-1],v)<=1e-10) n--;
                hull[n++]=v;
            }
            n--;
        }
        int[] px = new int[n], py = new int[n];
        double[] proj = new double[3];
        for (int i=0; i<n; i++) {
            hull[i].y=0.005;
            if (!cam.project(hull[i],proj)) return;
            px[i]=(int)Math.round(proj[0]); py[i]=(int)Math.round(proj[1]);
        }
        g.setColor(new Color(9,17,29,(int)(84/(1+Math.max(0,bottom())))));
        g.fillPolygon(px,py,n);
    }

    private static double turn(Vec3 a, Vec3 b, Vec3 c) {
        return (b.x-a.x)*(c.z-a.z) - (b.z-a.z)*(c.x-a.x);
    }

    @Override public String typeName() { return "多米诺骨牌"; }
}

