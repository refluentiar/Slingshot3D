package com.slingshot3d;

import javax.swing.*;
import java.awt.*;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Locale;

/** UI 的状态由世界和画布提供，快捷键与按钮共用操作。 */
public final class ControlPanel extends JPanel {
    static final Color BG = UIManager.getColor("Panel.background");
    private static final Color SELECTED = new Color(185, 220, 250);
    private final PhysicsWorld world;
    private final SimulationPanel sim;
    private final JButton[] levels = new JButton[4], views = new JButton[4];
    private final JButton sandbox, lab, pause, demo;
    private final JToggleButton slow = new JToggleButton("慢动作 0.25× (X)");
    private final JComboBox<PlaybackClock.Rate> speed = new JComboBox<>(PlaybackClock.Rate.values());
    private final JCheckBox follow = new JCheckBox("追踪弹丸 (F)");
    private final JRadioButton iron = new JRadioButton("铁球 (m=3.5kg, 沉水破甲)");
    private final JRadioButton rubber = new JRadioButton("高弹橡胶球 (m=1.6kg, 可打水漂)");
    private final JComboBox<String> sky = new JComboBox<>(SimulationPanel.SKY_NAMES);
    private final JComboBox<String> spawn = new JComboBox<>(new String[]{"木箱 (刚体)", "弹性软块 (质点弹簧)"});
    private final JLabel grav = label(""), elevation = label("");
    private final JLabel[] stats = new JLabel[5], results = new JLabel[5];
    private final JPanel free = column(), experiment = group("首跳高度对照");
    private final JSlider angle, gravity;
    private final Timer timer;
    private boolean syncing;

    static Font font(int size, boolean bold) {
        Font f = new Font("Microsoft YaHei", bold ? Font.BOLD : Font.PLAIN, size);
        return f.canDisplay('球') ? f : new Font(Font.DIALOG, f.getStyle(), size);
    }

    public ControlPanel(PhysicsWorld world, SimulationPanel sim) {
        this.world = world;
        this.sim = sim;
        setBorder(BorderFactory.createEmptyBorder(8, 8, 8, 8));
        setLayout(new BoxLayout(this, BoxLayout.Y_AXIS));
        sandbox = button("自由场景", () -> { if (world.experiment != null) sim.switchScene(world.levelIndex); });
        lab = button("双球实验 (L)", () -> { if (world.experiment == null) sim.switchScene(-1); });
        row(this, 26, sandbox, lab);

        String[] names = {"1 三态靶场", "2 飞溅水池", "3 多米诺塔", "4 软墙攻防"};
        String[] cameras = {"1 射手视角", "2 侧视弹道", "3 全景高空", "4 "+Camera3D.detailFor(world.levelIndex)};
        for (int i=0; i<4; i++) {
            final int k=i;
            levels[i] = button(names[i], () -> sim.switchScene(k));
            views[i] = button(cameras[i], () -> sim.selectView(k));
        }
        JPanel scenes = group("三态预设关卡");
        row(scenes, 25, levels[0], levels[1]);
        row(scenes, 25, levels[2], levels[3]);
        demo = button("重置并演示", sim::demonstrateDominoes);
        demo.setToolTipText("重置本关并以默认重力、铁球、30° 仰角演示骨牌连锁。按 X 可慢放。");
        JPanel resetRow = new JPanel();
        resetRow.setLayout(new BoxLayout(resetRow, BoxLayout.X_AXIS));
        JButton reset = button("重置当前关卡", () -> sim.switchScene(world.levelIndex));
        reset.setMaximumSize(new Dimension(Integer.MAX_VALUE,25));
        demo.setMaximumSize(new Dimension(Integer.MAX_VALUE,25));
        resetRow.add(reset);
        resetRow.add(Box.createHorizontalStrut(4));
        resetRow.add(demo);
        row(scenes, 25, resetRow);
        free.add(scenes);

        JPanel ammo = group("弹丸类型");
        ButtonGroup types = new ButtonGroup();
        types.add(iron);
        types.add(rubber);
        wire(iron, () -> world.setProjectileType(SphereProjectile.Type.IRON));
        wire(rubber, () -> world.setProjectileType(SphereProjectile.Type.RUBBER));
        row(ammo, 21, iron);
        row(ammo, 21, rubber);
        row(ammo, 25, button("下一发 (R)", sim::reload));
        free.add(ammo);

        JPanel pitch = group("发射仰角 (5°–60°)");
        angle = new JSlider(5, 60, (int)sim.getElevationDeg());
        angle.setFocusable(false);
        angle.setMajorTickSpacing(15);
        angle.setPaintTicks(true);
        angle.setPaintLabels(true);
        angle.setToolTipText("射手视角的拉伸仰角，侧视时由拖动方向决定");
        angle.addChangeListener(e -> { if (!syncing) sim.setElevationDeg(angle.getValue()); });
        row(pitch, 45, angle);
        elevation.setHorizontalAlignment(SwingConstants.CENTER);
        row(pitch, 17, elevation);
        free.add(pitch);

        JPanel camera = group("相机视角 (1–4)");
        row(camera, 25, views[0], views[1]);
        row(camera, 25, views[2], views[3]);
        free.add(camera);

        JPanel visuals = group("天空、播放速度与追踪");
        sky.setFocusable(false);
        sky.addActionListener(e -> { if (!syncing) sim.setSkyTheme(sky.getSelectedIndex()); });
        wire(follow, () -> sim.setFollowProjectile(follow.isSelected()));
        wire(slow, world.playback::toggleSlow);
        speed.setFocusable(false);
        speed.setToolTipText("调整播放快慢。实时 1× 用于按秒观察，X 在慢动作与当前速度间切换。");
        speed.addActionListener(e -> {
            if (syncing) return;
            world.playback.select((PlaybackClock.Rate)speed.getSelectedItem());
            sync();
            sim.repaint();
        });
        row(visuals, 25, sky, speed);
        row(visuals, 25, follow, slow);
        free.add(visuals);

        JPanel creation = group("点击地面/随机生成");
        spawn.setFocusable(false);
        spawn.addActionListener(e -> { if (!syncing) sim.setSpawnKind(spawn.getSelectedIndex()); });
        row(creation, 25, spawn);
        row(creation, 25, button("随机木箱", () -> world.spawnRandom(0)), button("随机软块", () -> world.spawnRandom(1)));
        free.add(creation);
        add(free);

        row(experiment, 24, label("球底离地 3.00 m，同步从静止释放"));
        row(experiment, 20, label("恢复系数 e 决定反弹后的竖直速度"));
        row(experiment, 20, label("理论首跳高度  h = e² × 3.00 m"));
        for (int i=0; i<results.length; i++) {
            results[i] = label("");
            if (i==0) results[i].setForeground(new Color(25, 85, 153));
            if (i==2) results[i].setForeground(new Color(165, 59, 27));
            row(experiment, 22, results[i]);
        }
        row(experiment, 26, button("重新释放 (R)", sim::reload), button("导出 CSV", this::export));
        row(experiment, 22, label("调重力会清空当前曲线，按空格重新开始"));
        row(experiment, 24, button("切换慢动作 (X)", world.playback::toggleSlow));
        add(experiment);

        JPanel clock = group("仿真控制与重力 g");
        pause = button("", sim::togglePause);
        row(clock, 25, pause, button("单步 (N)", sim::singleStep));
        gravity = new JSlider(100, 2000, (int)Math.round(-world.gravityY * 100));
        gravity.setFocusable(false);
        gravity.addChangeListener(e -> {
            if (syncing) return;
            if (world.experiment == null || !gravity.getValueIsAdjusting()) {
                world.setGravity(gravity.getValue() / 100.0);
                sync();
            }
            grav.setText(fmt("重力  %.2f m/s²", gravity.getValue() / 100.0));
        });
        row(clock, 23, grav, button("恢复 9.81", () -> gravity.setValue(981)));
        row(clock, 21, gravity);
        add(clock);

        JPanel telemetry = group("三态实时遥测");
        for (int i=0; i<stats.length; i++) {
            stats[i] = label("");
            row(telemetry, 19, stats[i]);
        }
        add(telemetry);
        add(Box.createVerticalGlue());
        sim.setElevationListener(this::sync);
        sim.setViewOptionListener(this::sync);
        timer = new Timer(200, e -> sync());
        timer.start();
        sync();
    }

    private void export() {
        DropExperiment source = world.experiment;
        if (source == null) return;
        boolean paused = world.paused;
        world.paused = true;
        try {
            JFileChooser chooser = new JFileChooser();
            chooser.setSelectedFile(new File("drop-experiment.csv"));
            if (chooser.showSaveDialog(this) != JFileChooser.APPROVE_OPTION) return;
            File f = chooser.getSelectedFile();
            if (!f.getName().toLowerCase(Locale.ROOT).endsWith(".csv")) f = new File(f.getPath() + ".csv");
            if (f.exists() && JOptionPane.showConfirmDialog(this, "是否覆盖已有文件？",
                    "保存数据", JOptionPane.YES_NO_OPTION) != JOptionPane.YES_OPTION) return;
            Files.write(f.toPath(), source.csv().getBytes(StandardCharsets.UTF_8));
        } catch (IOException | SecurityException ex) {
            JOptionPane.showMessageDialog(this, ex.getMessage(), "导出失败", JOptionPane.ERROR_MESSAGE);
        } finally {
            world.paused = paused;
        }
    }

    private static String fmt(String format, Object... args) {
        return String.format(Locale.ROOT, format, args);
    }

    private static String result(DropExperiment.Track t) {
        if (t.peakIndex() < 0) return "等待首次反弹峰值";
        return fmt("实测 %.4f m      相对误差 %.2f%%", t.measured(),
            Math.abs(t.measured() / t.expected - 1) * 100);
    }

    void sync() {
        if (syncing) return;
        syncing = true;
        try {
            DropExperiment exp = world.experiment;
            boolean labMode = exp != null;
            experiment.setVisible(labMode);
            free.setVisible(!labMode);
            demo.setVisible(!labMode && world.levelIndex==2);
            if (!gravity.getValueIsAdjusting()) gravity.setValue((int)Math.round(-world.gravityY*100));
            highlight(lab, labMode);
            highlight(sandbox, !labMode);
            pause.setText(labMode && exp.finished() ? "再来一次" : world.paused ? "继续 (空格)" : "暂停 (空格)");
            slow.setSelected(world.playback.rate()==PlaybackClock.Rate.SLOW);
            if (speed.getSelectedItem()!=world.playback.rate()) speed.setSelectedItem(world.playback.rate());
            grav.setText(fmt("重力  %.2f m/s²", gravity.getValue() / 100.0));
            for (int i = 0; i < 4; i++) {
                highlight(levels[i], world.levelIndex == i);
                highlight(views[i], !sim.isFollowProjectile() && sim.camera.getPresetIndex() == i);
            }
            follow.setSelected(sim.isFollowProjectile());
            iron.setSelected(world.currentType == SphereProjectile.Type.IRON);
            rubber.setSelected(!iron.isSelected());
            views[3].setText("4 "+Camera3D.detailFor(world.levelIndex));
            if (sky.getSelectedIndex()!=sim.getSkyTheme()) sky.setSelectedIndex(sim.getSkyTheme());
            if (spawn.getSelectedIndex()!=sim.getSpawnKind()) spawn.setSelectedIndex(sim.getSpawnKind());
            angle.setValue((int)Math.round(sim.getElevationDeg()));
            elevation.setText("仰角  " + angle.getValue() + "°   ↑ ↓");
            if (labMode) {
                results[0].setText(fmt("铁球      e = %.2f      理论 %.4f m", exp.iron.ball.getRestitution(), exp.iron.expected));
                results[1].setText(result(exp.iron));
                results[2].setText(fmt("橡胶球   e = %.2f      理论 %.4f m", exp.rubber.ball.getRestitution(), exp.rubber.expected));
                results[3].setText(result(exp.rubber));
                results[4].setText(fmt("采样 %d 帧     %.2f / %d s", exp.ticks() + 1, world.simTime, exp.durationSeconds));
            }
            String fps = sim.getFps() < 0 ? "—" : String.valueOf(sim.getFps());
            stats[0].setText(sim.getFps() < 0 ? "固定步长 1/60 s      每步 4 个子步" :
                fmt("%s FPS      %.1f 步/s      %.3f ms/步", fps, sim.getTps(), world.lastStepMs));
            stats[1].setText(fmt("实体 %d      动态刚体 %d      软块 %d      水粒子 %d", world.entities.size(),
                world.rigidCount, world.softCount, world.fluidParticleCount));
            stats[2].setText(fmt("动能 %.1f     势能 %.1f     弹性 %.1f J", world.kineticEnergy,
                world.potentialEnergy, world.elasticEnergy));
            stats[3].setText(labMode ? fmt("总机械能 %.2f J       回滚 %d 次", world.totalEnergy, world.rollbackCount) :
                fmt("接触求解 %d 次     回滚 %d 次     %s", world.contactCount, world.rollbackCount, world.fluidStatus));
            stats[4].setText(labMode ? "采样频率 60 Hz     积分频率 240 Hz" :
                fmt("节点 %d     弹簧 %d     最大应变 %.1f%%", world.nodeCount, world.springCount, 100 * world.maxStrain));
        } finally {
            syncing = false;
        }
    }

    @Override protected void paintChildren(Graphics g) {
        Graphics2D context = (Graphics2D) g.create();
        context.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        super.paintChildren(context);
        context.dispose();
    }

    public void stopTimers() { timer.stop(); }

    private static JPanel column() {
        JPanel p = new JPanel();
        p.setLayout(new BoxLayout(p, BoxLayout.Y_AXIS));
        p.setAlignmentX(LEFT_ALIGNMENT);
        return p;
    }

    private static JPanel group(String title) {
        JPanel p = column();
        p.setBorder(BorderFactory.createTitledBorder(title));
        return p;
    }

    private static JLabel label(String text) {
        JLabel l = new JLabel(text);
        l.setFont(font(12, false));
        return l;
    }

    private static void row(JPanel p, int height, JComponent... items) {
        if (p.getComponentCount()>0) p.add(Box.createVerticalStrut(4));
        JPanel r = new JPanel(new GridLayout(1, items.length, 4, 0));
        r.setAlignmentX(LEFT_ALIGNMENT);
        r.setMinimumSize(new Dimension(260, height));
        r.setPreferredSize(new Dimension(278, height));
        r.setMaximumSize(new Dimension(Integer.MAX_VALUE, height));
        for (JComponent item : items) r.add(item);
        p.add(r);
    }

    private static void highlight(JButton b, boolean active) {
        if (active != SELECTED.equals(b.getBackground())) b.setBackground(active ? SELECTED : null);
    }

    private void wire(AbstractButton b, Runnable action) {
        b.setFocusable(false);
        b.addActionListener(e -> {
            action.run();
            sync();
            sim.requestFocusInWindow();
            sim.repaint();
        });
    }

    private JButton button(String title, Runnable action) {
        JButton b = new JButton(title);
        wire(b, action);
        return b;
    }
}
