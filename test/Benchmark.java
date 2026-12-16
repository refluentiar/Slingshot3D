package com.slingshot3d;

import java.util.Arrays;
import java.util.Locale;

/** 只测物理步，不启动 GUI。用相同的类分别编译旧版和新版。 */
public final class Benchmark {
    public static void main(String[] args) {
        final int frames = 1200;
        double[] samples = new double[9];
        for (int k = -3; k < samples.length; k++) {
            PhysicsWorld w = new PhysicsWorld();
            w.loadLevel(1);
            long start = System.nanoTime();
            for (int i = 0; i < frames; i++) w.step();
            double ms = (System.nanoTime() - start) / 1e6 / frames;
            if (w.rollbackCount != 0 || w.fluidParticleCount != 500 ||
                    Math.abs(w.simTime - frames * PhysicsWorld.DT) > 1e-7) throw new AssertionError();
            if (k >= 0) samples[k] = ms;
        }
        System.out.println(Arrays.toString(samples));
        Arrays.sort(samples);
        System.out.printf(Locale.ROOT, "median %.6f ms/step%n", samples[4]);
    }
}

