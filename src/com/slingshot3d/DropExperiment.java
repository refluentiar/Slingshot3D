package com.slingshot3d;

import java.util.Locale;

/**
 * 只读采样器。两个球复用 SphereProjectile 的积分与触地逻辑，
 * 每个成功的世界步记录一次，解析值仅作为对照，不参与积分。
 */
public final class DropExperiment {
    public static final double HEIGHT = 3.0;
    public final double gravity;
    public final int durationSeconds;
    public final Track iron, rubber;
    private int tick;

    DropExperiment(double g) {
        gravity = Math.abs(g);
        // 即使 g = 1，也有足够时间观察两个首跳峰值。
        durationSeconds = Math.max(4, (int) Math.ceil(3.2 * Math.sqrt(2 * HEIGHT / gravity)));
        int capacity = (int) Math.round(durationSeconds / PhysicsWorld.DT) + 1;
        iron = new Track(SphereProjectile.Type.IRON, -1.55, capacity);
        rubber = new Track(SphereProjectile.Type.RUBBER, 1.55, capacity);
    }

    public static final class Track {
        public final SphereProjectile ball;
        public final double expected;
        private final double[] heights;
        private final double[] velocities;
        private int impact = -1;
        private int peak = -1;

        private Track(SphereProjectile.Type type, double x, int capacity) {
            ball = new SphereProjectile(x, HEIGHT + type.radius, 9.0, type);
            ball.linearDrag = 0;
            ball.markLaunched();
            heights = new double[capacity];
            velocities = new double[capacity];
            expected = HEIGHT * type.restitution * type.restitution;
            record(0);
        }

        private void record(int i) {
            heights[i] = Math.max(0, ball.pos.y - ball.radius);
            velocities[i] = ball.vel.y;
            if (i == 0) return;
            if (impact < 0 && velocities[i - 1] < 0 && velocities[i] > 0) {
                impact = i;
            } else if (impact >= 0 && peak < 0 && velocities[i] <= 0) {
                peak = heights[i] > heights[i - 1] ? i : i - 1;
            }
        }

        public double at(int i) { return heights[i]; }
        public int peakIndex() { return peak; }
        public int impactIndex() { return impact; }
        public double measured() { return peak < 0 ? Double.NaN : heights[peak]; }
    }

    void recordStep() {
        if (!finished()) {
            tick++;
            iron.record(tick);
            rubber.record(tick);
        }
    }

    public int ticks() { return tick; }
    public boolean finished() { return tick + 1 == iron.heights.length; }

    /** 时间单位 s，高度指球底到地面的距离，速度取竖直分量。 */
    public String csv() {
        StringBuilder data = new StringBuilder("time_s,g_m_s2,iron_height_m,rubber_height_m,"
            + "iron_vy_m_s,rubber_vy_m_s,iron_e,rubber_e\r\n");
        for (int i = 0; i <= tick; i++) {
            data.append(String.format(Locale.ROOT, "%.6f,%.2f,%.8f,%.8f,%.8f,%.8f,%.2f,%.2f\r\n",
                i * PhysicsWorld.DT, gravity, iron.at(i), rubber.at(i),
                iron.velocities[i], rubber.velocities[i], iron.ball.restitution, rubber.ball.restitution));
        }
        return data.toString();
    }
}

