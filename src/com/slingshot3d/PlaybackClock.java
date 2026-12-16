package com.slingshot3d;

/** 把真实时间换算成固定物理步。播放倍率不进入重力、碰撞、轨迹预测或实验采样。 */
final class PlaybackClock {
    enum Rate {
        SLOW(0.25,"慢放 0.25×"), REAL(1,"实时 1×"),
        BRISK(1.25,"播放 1.25×"), FAST(1.5,"播放 1.5×");
        final double factor;
        final String label;
        Rate(double factor,String label) {this.factor=factor; this.label=label;}
        @Override public String toString() {return label;}
    }

    private Rate normal=Rate.BRISK;
    private boolean slow, lab;
    private double pending;

    void newScene(boolean experiment) {
        lab=experiment;
        slow=false;
        pending=0;
    }

    Rate rate() { return slow ? Rate.SLOW : lab ? Rate.REAL : normal; }
    void toggleSlow() { slow=!slow; }
    void select(Rate rate) {
        if (rate==null || lab) return;
        slow=(rate==Rate.SLOW);
        if (!slow) normal=rate;
    }

    int advance(PhysicsWorld w,double elapsed) {
        if (w.paused) {pending=0;return 0;}
        if (!Double.isFinite(elapsed) || elapsed<=0) return 0;
        // 短卡顿可补算，长时间挂起或拖动窗口后只追赶最近 0.2 秒。
        pending+=Math.min(elapsed,0.2)*rate().factor;
        int steps=0;
        while (!w.paused && pending+1e-12>=PhysicsWorld.DT && steps<18) {
            w.step();
            pending-=PhysicsWorld.DT;
            steps++;
        }
        if (w.paused) pending=0;
        return steps;
    }
}
