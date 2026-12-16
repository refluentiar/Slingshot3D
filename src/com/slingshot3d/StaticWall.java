package com.slingshot3d;

import java.awt.Color;

/**
 * 静态障碍墙：继承 RigidBlock，体现两层继承与多态覆写（invMass = 0、静止、不计击倒）。
 */
public class StaticWall extends RigidBlock {
    public StaticWall(double x, double y, double z, double hx, double hy, double hz) {
        super(x, y, z, hx, hy, hz, 0.0);
    }

    @Override
    public void update(double h, double g) {
        // 静态障碍物不积分
    }

    @Override
    public void addTiltImpulse(double jx, double jz, double contactY) {
        // 静态障碍物不发生翻倒
    }

    @Override
    public boolean isStatic() {
        return true;
    }

    @Override
    protected Color getBaseColor() {
        return SceneColors.WALL;
    }

    @Override
    protected Color getEdgeColor() {
        return new Color(67, 86, 117);
    }

    @Override
    public String typeName() {
        return "静态墙";
    }
}
