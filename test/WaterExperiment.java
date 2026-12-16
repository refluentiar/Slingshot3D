package com.slingshot3d;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.Locale;

/** 复现实验文档中的静水双球对照。坐标原点位于池底，高度单位为米。 */
public final class WaterExperiment {
    public static void main(String[] args) throws Exception {
        PhysicsWorld w=new PhysicsWorld();
        w.entities.clear();
        FluidPool3D pool=new FluidPool3D(-4.5,4.5,13,20,1.40,1.65,300);
        SphereProjectile iron=new SphereProjectile(-1.5,1.5,16,SphereProjectile.Type.IRON);
        SphereProjectile rubber=new SphereProjectile(1.5,1.5,16,SphereProjectile.Type.RUBBER);
        iron.markLaunched();
        rubber.markLaunched();
        w.entities.add(pool);
        w.entities.add(iron);
        w.entities.add(rubber);
        Path file=Path.of(args.length==0 ? "water-local.csv" : args[0]);
        try (PrintWriter out=new PrintWriter(Files.newBufferedWriter(file,StandardCharsets.UTF_8))) {
            out.println("step,time_s,iron_center_m,rubber_center_m,water_surface_m");
            for (int t=0;t<=600;t++) {
                if(t>0) w.step();
                out.printf(Locale.ROOT,"%d,%.6f,%.9f,%.9f,%.2f%n",t,t*PhysicsWorld.DT,
                           iron.getPos().y,rubber.getPos().y,pool.waterY);
            }
            if(out.checkError()) throw new IOException(file.toString());
        }
        if(w.rollbackCount!=0 || Math.abs(iron.getPos().y-iron.radius)>0.001 ||
           rubber.getPos().y+rubber.radius<=pool.waterY || rubber.getPos().y>=pool.waterY)
            throw new AssertionError("Unexpected settling state");
    }
}
