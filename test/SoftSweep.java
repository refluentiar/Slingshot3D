package com.slingshot3d;
import java.util.*;
/** 使用固定随机种子，复测水池和软墙附近的密集添加。按物理步记录最近的一对软块。 */
public final class SoftSweep {
  public static void main(String[] args) {
     Locale.setDefault(Locale.ROOT);
     System.out.println("trial,level,spawned,min_center_distance_m,final_min_distance_m,frames_close_below_0.5m,max_strain,rollbacks");
     for(int trial=0;trial<24;trial++){
       PhysicsWorld w=new PhysicsWorld();int level=trial%2==0?1:3;w.loadLevel(level);
       // 同时覆盖暂停时连续添加、分批添加，以及软块与木箱混合生成。
       Random r=new Random(5200+trial);double peak=100,minD=0,strain=0;int close=0;
       int spawn=trial%3==0?5:8;
       for(int i=0;i<spawn;i++) {
         double x=(r.nextDouble()-.5)*2,z=(level==1?16.4:10.6)+(r.nextDouble()-.5)*1.6;
         if(i==4 && trial%4>=2) w.spawnBlock(x,z);
         w.spawnSoft(x,z);
         if(trial%4<2)for(int t=0;t<5;t++)w.step();
       }
       for(int k=1;k<=360;k++){
         w.step();minD=100;
         for(int i=0;i<w.entities.size();i++) if(w.entities.get(i) instanceof ElasticSoftBlock a)
           for(int j=0;j<i;j++)if(w.entities.get(j) instanceof ElasticSoftBlock b)
             minD=Math.min(minD,a.pos.distance(b.pos));
         if(minD<0.5)close++;
         peak=Math.min(peak,minD);strain=Math.max(strain,w.maxStrain);
       }
       System.out.printf("%d,%d,%d,%.6f,%.6f,%d,%.6f,%d%n",trial,level+1,spawn,peak,minD,close,strain,w.rollbackCount);
       if (!(peak>0.50 && minD>0.70 && w.rollbackCount==0)) throw new AssertionError("Soft trial "+trial);
     }
  }
}
