package com.slingshot3d;

import javax.imageio.ImageIO;
import javax.swing.AbstractAction;
import javax.swing.JComponent;
import javax.swing.JPanel;
import javax.swing.KeyStroke;
import javax.swing.SwingUtilities;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.GradientPaint;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.event.ActionEvent;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.awt.event.MouseWheelEvent;
import java.awt.geom.Arc2D;
import java.awt.image.BufferedImage;
import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;

/**
 * 自定义双缓冲 3D 渲染画布：
 * 集成 360° CC0 实景全景天空盒视差渲染、深石板地面网格、动态阴影、画家算法排序、HUD 与全鼠标/微距键盘交互。
 */
public class SimulationPanel extends JPanel {
    public static final String[] SKY_NAMES = {"黄昏霞光", "晴空流云", "星夜月辉"};
    private static final String[] SKY_FILES = {
        "assets/sky_sunset.jpg",
        "assets/sky_day.jpg",
        "assets/sky_alpine.jpg"
    };
    private static final BufferedImage[] SKY_IMAGES = new BufferedImage[SKY_FILES.length];

    static {
        for (int i = 0; i < SKY_FILES.length; i++) {
            SKY_IMAGES[i] = loadSkyAsset(SKY_FILES[i]);
        }
    }

    private static final Font HUD_FONT = ControlPanel.font(12, false);
    private static final Font HUD_TITLE_FONT = ControlPanel.font(14, true);
    private static final Comparator<Face3D> DEPTH_DESC = new Comparator<Face3D>() {
        @Override
        public int compare(Face3D a, Face3D b) {
            return Double.compare(b.depth, a.depth);
        }
    };

    public final PhysicsWorld world;
    public final Camera3D camera;
    private final ArrayList<Face3D> faces = new ArrayList<Face3D>(1024);

    private int fps = -1;
    private double tps;
    private long lastSteps;
    private boolean followActive;
    private boolean ignoreRelease;
    public double getTps() { return tps; }
    private int frameCounter = 0;
    private long lastFpsNanos = System.nanoTime();

    private double elevationDeg = 30.0;
    private int spawnKind = 0;
    private int skyTheme = 0;
    private boolean followProjectile = false;

    private int pressX, pressY;
    private int lastMouseX, lastMouseY;
    private boolean aimingDrag = false;
    private boolean rightDragging = false;
    private boolean panDragging = false;

    private Runnable elevationListener;
    private Runnable viewOptionListener;

    public SimulationPanel(PhysicsWorld world, Camera3D camera) {
        this.world = world;
        this.camera = camera;
        setDoubleBuffered(true);
        setBackground(new Color(14, 22, 34));
        setFocusable(true);
        initMouseListeners();
        initKeyBindings();
    }

    private static BufferedImage loadSkyAsset(String relPath) {
        try {
            java.net.URL resource = SimulationPanel.class.getResource("/" + relPath);
            if (resource != null) return ImageIO.read(resource);
            File f = new File(relPath);
            if (!f.exists()) {
                f = new File("..", relPath);
            }
            if (f.exists()) {
                return ImageIO.read(f);
            }
        } catch (Exception ignored) {
        }
        return null;
    }

    public static BufferedImage getSkyImage(int idx) {
        if (idx < 0 || idx >= SKY_IMAGES.length) {
            return null;
        }
        return SKY_IMAGES[idx];
    }

    public int getFps() {
        return fps;
    }

    public double getElevationDeg() {
        return elevationDeg;
    }

    public void setElevationDeg(double deg) {
        this.elevationDeg = Math.max(5.0, Math.min(60.0, deg));
        if (world.slingshot.getState() == Slingshot.State.AIMING) {
            if (aimingDrag) adjustAim();
        }
        if (elevationListener != null) {
            elevationListener.run();
        }
        repaint();
    }

    public void setElevationListener(Runnable r) {
        this.elevationListener = r;
    }

    public void setViewOptionListener(Runnable r) {
        this.viewOptionListener = r;
    }

    public void setSpawnKind(int kind) {
        this.spawnKind = kind;
    }

    public int getSpawnKind() {
        return spawnKind;
    }

    public void setSkyTheme(int idx) {
        this.skyTheme = Math.max(0, Math.min(SKY_NAMES.length - 1, idx));
        repaint();
    }

    public int getSkyTheme() {
        return skyTheme;
    }

    public void setFollowProjectile(boolean follow) {
        this.followProjectile = follow && world.experiment == null;
        followActive = false;
        if (viewOptionListener != null) {
            viewOptionListener.run();
        }
    }

    public boolean isFollowProjectile() {
        return followProjectile;
    }

    public void updateFollow() {
        if (!followProjectile) return;
        SphereProjectile ball = world.getActiveFlyingProjectile();
        if (world.slingshot.getState() == Slingshot.State.FLYING && ball != null) {
            camera.followPoint(ball.getPos(), 0.12);
            followActive = true;
        } else if (followActive) {
            camera.setPreset(0);
            followActive = false;
        }
    }

    public void selectView(int index) {
        if (world.experiment != null) {
            camera.frameExperiment();
        } else {
            setFollowProjectile(false);
            camera.setSceneView(world.levelIndex,index);
            refreshControls();
        }
        repaint();
    }

    public void switchScene(int index) {
        cancelDrag();
        if (index < 0) world.startExperiment();
        else world.loadLevel(index);
        selectView(0);
        setFollowProjectile(false);
        refreshControls();
    }

    /** 只设置本次输入。连锁的先后、轨迹和停止时刻均由场景本身计算。 */
    void demonstrateDominoes() {
        switchScene(2);
        world.setGravity(9.81);
        world.setProjectileType(SphereProjectile.Type.IRON);
        setElevationDeg(30);
        world.paused=false;
        world.slingshot.beginAim();
        world.slingshot.aimTo(0,200,elevationDeg,world.gravityY,world.linearDrag);
        world.slingshot.release();
        selectView(3);
    }

    private void cancelDrag() {
        ignoreRelease |= aimingDrag;
        aimingDrag = panDragging = rightDragging = false;
    }

    public void reload() {
        cancelDrag();
        if (world.experiment != null) world.startExperiment();
        else world.reloadBall();
        updateFollow();
        refreshControls();
    }

    public void togglePause() {
        if (world.experiment != null && world.experiment.finished()) world.startExperiment();
        else world.paused = !world.paused;
        refreshControls();
    }

    public void singleStep() {
        if (world.experiment != null && world.experiment.finished()) world.startExperiment();
        world.paused = true;
        world.stepOnce();
        updateFollow();
        refreshControls();
    }

    private void refreshControls() {
        if (viewOptionListener != null) viewOptionListener.run();
        repaint();
    }

    private void adjustAim() {
        // 较小的窗口也能在画布内拉满；保持侧视的两个分量同比缩放。
        double scale = Math.max(1, 300.0 / Math.max(120, getHeight() - pressY - 16));
        world.slingshot.aimWithCamera((lastMouseX - pressX) * scale, (lastMouseY - pressY) * scale,
            camera, elevationDeg, world.gravityY, world.linearDrag);
        world.updateStats();
    }

    private void initMouseListeners() {
        MouseAdapter adapter = new MouseAdapter() {
            @Override
            public void mousePressed(MouseEvent e) {
                if (world.experiment != null || aimingDrag) return;
                requestFocusInWindow();
                ignoreRelease = false;
                pressX = e.getX();
                pressY = e.getY();
                lastMouseX = e.getX();
                lastMouseY = e.getY();

                if (SwingUtilities.isMiddleMouseButton(e)
                    || (SwingUtilities.isRightMouseButton(e) && e.isShiftDown())) {
                    panDragging = true;
                } else if (SwingUtilities.isRightMouseButton(e)) {
                    rightDragging = true;
                } else if (SwingUtilities.isLeftMouseButton(e)) {
                    double[] pouchProj = new double[3];
                    if (world.slingshot.getState() == Slingshot.State.READY
                        && camera.project(world.slingshot.getPouch(), pouchProj)) {
                        double dx = e.getX() - pouchProj[0];
                        double dy = e.getY() - pouchProj[1];
                        if (dx * dx + dy * dy < 60.0 * 60.0) {
                            aimingDrag = true;
                            world.slingshot.beginAim();
                            world.slingshot.aimWithCamera(0, 0, camera, elevationDeg, world.gravityY, world.linearDrag);
                            repaint();
                        }
                    }
                }
            }

            @Override
            public void mouseDragged(MouseEvent e) {
                if (world.experiment != null) return;
                int dx = e.getX() - lastMouseX;
                int dy = e.getY() - lastMouseY;
                lastMouseX = e.getX();
                lastMouseY = e.getY();
                if (aimingDrag) {
                    adjustAim();
                    repaint();
                } else if (panDragging) {
                    camera.pan(dx, dy);
                    repaint();
                } else if (rightDragging || SwingUtilities.isRightMouseButton(e)) {
                    camera.orbit(dx, dy);
                    repaint();
                }
            }

            @Override
            public void mouseReleased(MouseEvent e) {
                if (world.experiment != null || ignoreRelease) return;
                if (aimingDrag) {
                    if (!SwingUtilities.isLeftMouseButton(e)) return;
                    aimingDrag = false;
                    world.slingshot.release();
                    repaint();
                } else if (SwingUtilities.isLeftMouseButton(e)) {
                    int dx = e.getX() - pressX;
                    int dy = e.getY() - pressY;
                    if (dx * dx + dy * dy < 25) {
                        Vec3 hit = camera.screenToGround(e.getX(), e.getY());
                        if (hit != null && hit.z >= 3 && hit.z <= PhysicsWorld.MAX_Z
                            && hit.x >= PhysicsWorld.MIN_X && hit.x <= PhysicsWorld.MAX_X) {
                            if (spawnKind == 1) {
                                world.spawnSoft(hit.x, hit.z);
                            } else {
                                world.spawnBlock(hit.x, hit.z);
                            }
                            repaint();
                        }
                    }
                }
                rightDragging = false;
                panDragging = false;
            }

            @Override
            public void mouseWheelMoved(MouseWheelEvent e) {
                if (world.experiment != null) return;
                if (world.slingshot.getState() == Slingshot.State.AIMING) {
                    setElevationDeg(elevationDeg - e.getWheelRotation() * 2.0);
                } else {
                    camera.zoom(e.getWheelRotation());
                    repaint();
                }
            }
        };
        addMouseListener(adapter);
        addMouseMotionListener(adapter);
        addMouseWheelListener(adapter);
    }

    private void initKeyBindings() {
        bind("R", "reload", this::reload);
        bind("SPACE", "togglePause", this::togglePause);
        bind("N", "singleStep", this::singleStep);
        bind("ESCAPE", "cancel", () -> { if (aimingDrag) reload(); });
        bind("L", "experiment", () -> switchScene(world.experiment == null ? -1 : world.levelIndex));
        for (int i = 0; i < 4; i++) {
            final int view = i;
            bindView(Integer.toString(i + 1), "view" + i, () -> selectView(view));
        }
        bindView("W", "panFwd", () -> camera.panWorld(0.65, 0));
        bindView("S", "panBack", () -> camera.panWorld(-0.65, 0));
        bindView("A", "panLeft", () -> camera.panWorld(0, -0.65));
        bindView("D", "panRight", () -> camera.panWorld(0, 0.65));
        bindView("F", "toggleFollow", () -> setFollowProjectile(!followProjectile));
        bind("X", "toggleSlowMo", world.playback::toggleSlow);
        bindView("T", "toggleType", () -> world.setProjectileType(
            world.currentType == SphereProjectile.Type.IRON ? SphereProjectile.Type.RUBBER : SphereProjectile.Type.IRON));
        bindView("UP", "elevUp", () -> setElevationDeg(elevationDeg + 2));
        bindView("DOWN", "elevDown", () -> setElevationDeg(elevationDeg - 2));
    }

    private void bindView(String key, String name, Runnable action) {
        bind(key, name, () -> { if (world.experiment == null) action.run(); });
    }

    private void bind(String key, String name, Runnable action) {
        getInputMap(JComponent.WHEN_IN_FOCUSED_WINDOW).put(KeyStroke.getKeyStroke(key), name);
        getActionMap().put(name, new AbstractAction() {
            @Override public void actionPerformed(ActionEvent e) {
                action.run();
                refreshControls();
            }
        });
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g2.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);

        int w = getWidth();
        int h = getHeight();
        int sceneH = world.experiment == null ? h : h - ExperimentView.chartHeight(h);
        camera.setViewport(w, sceneH);
        camera.updateBasis();

        // 1. 360° 全景实景天空盒背景
        drawSkyBackground(g2, w, sceneH);

        // 2. 深石板地面多边形与透视网格
        drawGroundAndGrid(g2);

        // 3. 先绘制水池凹陷底色，再绘制其余实体投影阴影
        for (int i = 0; i < world.entities.size(); i++) {
            PhysicalEntity3D e = world.entities.get(i);
            if (e instanceof FluidPool3D) {
                e.drawShadow(g2, camera);
            }
        }
        for (int i = 0; i < world.entities.size(); i++) {
            PhysicalEntity3D e = world.entities.get(i);
            if (!(e instanceof FluidPool3D)) {
                e.drawShadow(g2, camera);
            }
        }

        // 4. 收集面片并按深度降序排序（画家算法）
        faces.clear();
        if (world.experiment == null) world.slingshot.collectFaces(faces, camera);
        for (int i = 0; i < world.entities.size(); i++) {
            world.entities.get(i).collectFaces(faces, camera);
        }
        Collections.sort(faces, DEPTH_DESC);
        for (int i = 0; i < faces.size(); i++) {
            faces.get(i).draw(g2);
        }

        if (world.slingshot.getState() == Slingshot.State.AIMING) {
            drawAimOverlay(g2);
        }

        // 离线截图没有实时帧率，不能用批量推演耗时冒充桌面性能。
        if (isShowing() && !isPaintingForPrint()) updateFps();
        g2.setStroke(new BasicStroke(1));
        drawHud(g2);
        if (world.experiment != null) ExperimentView.paint(g2, world.experiment, camera, w, h);
    }

    private void drawSkyBackground(Graphics2D g2, int w, int h) {
        BufferedImage img = SKY_IMAGES[skyTheme];
        if (img != null) {
            Object oldInterp = g2.getRenderingHint(RenderingHints.KEY_INTERPOLATION);
            g2.setRenderingHint(RenderingHints.KEY_INTERPOLATION, RenderingHints.VALUE_INTERPOLATION_BILINEAR);

            int iw = img.getWidth();
            int ih = img.getHeight();
            double uCenter = (((camera.getYaw() / (2.0 * Math.PI)) + 0.56) % 1.0 + 1.0) % 1.0;
            double uSpan = 0.28;
            int cropW = Math.max(1, (int) Math.round(iw * uSpan));
            int sx1 = ((int) Math.round((uCenter - uSpan * 0.5) * iw) % iw + iw) % iw;

            double pitchNorm = Math.max(0.0, Math.min(1.0, (camera.getPitch() - 0.05) / 1.40));
            int sy1 = (int) Math.round(ih * 0.14 * (1.0 - pitchNorm));
            int sy2 = (int) Math.round(ih * (0.58 + pitchNorm * 0.20));
            sy1 = Math.max(0, Math.min(ih - 2, sy1));
            sy2 = Math.max(sy1 + 1, Math.min(ih, sy2));

            if (sx1 + cropW <= iw) {
                g2.drawImage(img, 0, 0, w, h, sx1, sy1, sx1 + cropW, sy2, null);
            } else {
                int firstW = iw - sx1;
                int secondW = cropW - firstW;
                int splitX = (int) Math.round((double) w * firstW / cropW);
                g2.drawImage(img, 0, 0, splitX + 1, h, sx1, sy1, iw, sy2, null);
                g2.drawImage(img, splitX, 0, w, h, 0, sy1, secondW, sy2, null);
            }
            if (oldInterp != null) {
                g2.setRenderingHint(RenderingHints.KEY_INTERPOLATION, oldInterp);
            }

            // 底部柔和大气薄雾过渡，使地面平台融入实景天空
            GradientPaint mist = new GradientPaint(
                0, (int) (h * 0.52), new Color(14, 22, 34, 0),
                0, h, new Color(12, 20, 32, 160)
            );
            g2.setPaint(mist);
            g2.fillRect(0, (int) (h * 0.52), w, h - (int) (h * 0.52));
        } else {
            GradientPaint sky = new GradientPaint(0, 0, new Color(24, 34, 58), 0, h, new Color(62, 54, 72));
            g2.setPaint(sky);
            g2.fillRect(0, 0, w, h);
        }
    }

    private void drawAimOverlay(Graphics2D g2) {
        double[] proj = new double[3];
        Vec3 pt = new Vec3();
        for (int i = 0; i < Slingshot.PRED_POINTS; i++) {
            if (world.slingshot.predY[i] < 0.0) {
                break;
            }
            pt.set(world.slingshot.predX[i], world.slingshot.predY[i], world.slingshot.predZ[i]);
            if (camera.project(pt, proj)) {
                int alpha = Math.max(50, 235 - i * 6);
                g2.setColor(new Color(255, 225, 110, alpha));
                int r = (i == 0) ? 4 : 3;
                g2.fillOval((int) proj[0] - r, (int) proj[1] - r, r * 2, r * 2);
            }
        }

        if (camera.project(world.slingshot.getPouch(), proj)) {
            double ratio = world.slingshot.pullRatio();
            int pct = (int) Math.round(ratio * 100.0);
            int cx = (int) proj[0];
            int cy = (int) proj[1];
            int arcR = 26;
            g2.setStroke(new BasicStroke(3.0f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
            g2.setColor(new Color(255, 255, 255, 70));
            g2.drawOval(cx - arcR, cy - arcR, arcR * 2, arcR * 2);
            Color arcCol = new Color((int) (255 * ratio), (int) (220 * (1.0 - ratio * 0.6)), 60);
            g2.setColor(arcCol);
            g2.draw(new Arc2D.Double(cx - arcR, cy - arcR, arcR * 2, arcR * 2, 90, -360.0 * ratio, Arc2D.OPEN));
            g2.setFont(HUD_FONT);
            g2.drawString(pct + "%", cx + arcR + 6, cy + 5);
        }
    }

    private void drawGroundAndGrid(Graphics2D g2) {
        Vec3[] groundQuad = {
            new Vec3(PhysicsWorld.MIN_X, 0.0, PhysicsWorld.MIN_Z),
            new Vec3(PhysicsWorld.MAX_X, 0.0, PhysicsWorld.MIN_Z),
            new Vec3(PhysicsWorld.MAX_X, 0.0, PhysicsWorld.MAX_Z),
            new Vec3(PhysicsWorld.MIN_X, 0.0, PhysicsWorld.MAX_Z)
        };
        int[] gxs = new int[8];
        int[] gys = new int[8];
        int gn = camera.projectClippedQuad(groundQuad, gxs, gys);
        if (gn >= 3) {
            g2.setColor(new Color(36, 53, 78, 230));
            g2.fillPolygon(gxs, gys, gn);
            g2.setColor(new Color(145, 200, 230, 115));
            g2.setStroke(new BasicStroke(1.6f));
            g2.drawPolygon(gxs, gys, gn);
        }

        Vec3 a = new Vec3();
        Vec3 b = new Vec3();
        double[] seg = new double[6];

        for (int x = (int) PhysicsWorld.MIN_X; x <= (int) PhysicsWorld.MAX_X; x++) {
            boolean major = (x % 5 == 0);
            a.set(x, 0.0, PhysicsWorld.MIN_Z);
            b.set(x, 0.0, PhysicsWorld.MAX_Z);
            if (camera.clipLine(a, b, seg)) {
                g2.setColor(major ? new Color(115, 160, 190, 125) : new Color(122, 157, 193, 54));
                g2.setStroke(new BasicStroke(major ? 1.4f : 1.0f));
                g2.drawLine((int) seg[0], (int) seg[1], (int) seg[3], (int) seg[4]);
            }
        }
        for (int z = (int) PhysicsWorld.MIN_Z; z <= (int) PhysicsWorld.MAX_Z; z++) {
            boolean major = (z % 5 == 0);
            a.set(PhysicsWorld.MIN_X, 0.0, z);
            b.set(PhysicsWorld.MAX_X, 0.0, z);
            if (camera.clipLine(a, b, seg)) {
                g2.setColor(major ? new Color(115, 160, 190, 125) : new Color(122, 157, 193, 54));
                g2.setStroke(new BasicStroke(major ? 1.4f : 1.0f));
                g2.drawLine((int) seg[0], (int) seg[1], (int) seg[3], (int) seg[4]);
            }
            if (major && z >= 0) {
                double[] lbl = new double[3];
                if (camera.project(new Vec3(PhysicsWorld.MIN_X + 0.4, 0.05, z), lbl)) {
                    g2.setFont(HUD_FONT);
                    g2.setColor(new Color(190, 225, 245, 200));
                    g2.drawString(z + "m", (int) lbl[0], (int) lbl[1]);
                }
            }
        }
    }

    private void updateFps() {
        frameCounter++;
        long now = System.nanoTime();
        if (now - lastFpsNanos >= 500_000_000L) {
            tps = (world.completedSteps - lastSteps) * 1_000_000_000.0 / (now - lastFpsNanos);
            lastSteps = world.completedSteps;
            fps = (int) Math.round(frameCounter * 1_000_000_000.0 / (now - lastFpsNanos));
            frameCounter = 0;
            lastFpsNanos = now;
        }
    }

    private void drawHud(Graphics2D g) {
        int w = getWidth();
        boolean lab = world.experiment != null;
        String name = lab ? "双球落体实验" : PhysicsWorld.LEVEL_NAMES[world.levelIndex].substring(4);
        String status = lab && world.experiment.finished() ? "采样完成" : world.paused ? "已暂停"
            : world.playback.rate().label;
        g.setColor(new Color(12, 26, 42, 224));
        g.fillRoundRect(16, 16, 234, 62, 16, 16);
        g.setColor(new Color(124, 190, 255));
        g.fillOval(31, 32, 8, 8);
        g.setFont(HUD_TITLE_FONT);
        g.setColor(Color.WHITE);
        g.drawString(name, 48, 41);
        g.setFont(HUD_FONT);
        g.setColor(new Color(194, 216, 233));
        boolean close = !lab && world.levelIndex==2 && camera.getPresetIndex()==3 && !followProjectile;
        String line;
        if (lab) line="同步释放     无空气阻力";
        else if (close) {
            int fallen=0;
            for (PhysicalEntity3D e:world.entities) {
                if (e instanceof DominoBlock && ((DominoBlock)e).knockedDown) fallen++;
            }
            line="倒牌  " + fallen + " / 5       骨牌特写";
        } else line="击倒  " + world.knockedCount + " / " + world.totalTargets
            + "       " + (followProjectile ? "追踪中" : camera.getPresetName());
        g.drawString(line, 31, 63);
        g.setColor(world.paused ? new Color(255, 205, 126) : new Color(148, 210, 255));
        g.drawString(status, 234 - g.getFontMetrics().stringWidth(status), 41);
        String rates = (fps < 0 ? "" : fps + " FPS     ") + world.entities.size() + " 实体     "
            + String.format(java.util.Locale.ROOT, "仿真 %.2f s", world.simTime);
        int width = g.getFontMetrics().stringWidth(rates) + 30;
        g.setColor(new Color(12, 26, 42, 222));
        g.fillRoundRect(w - width - 16, 16, width, 34, 14, 14);
        g.setColor(Color.WHITE);
        g.drawString(rates, w - width - 1, 38);
        if (lab) return;
        String hint;
        if (!world.message.isEmpty()) hint = world.message;
        else if (world.slingshot.getState() == Slingshot.State.AIMING) {
            hint = String.format(java.util.Locale.ROOT, "蓄力 %d%%    预计初速 %.2f m/s    Esc 取消",
                Math.round(world.slingshot.pullRatio() * 100), world.slingshot.predictedV0.length());
        } else if (world.slingshot.getState() == Slingshot.State.READY) {
            hint = camera.getPresetIndex() == 1 ? "拖球向左下拉   松手释放" :
                camera.getPresetIndex() == 3 ? "按 1 回到射手视角" : world.levelIndex==2 ?
                "向下拖球释放   4 骨牌特写   X 慢放" : world.levelIndex==3 ?
                "向下拖球释放   4 软墙特写   X 慢放" : "向下拖球释放   右键旋转   滚轮缩放";
        } else hint = world.slingshot.getState().label + "     F 追踪     X 慢放     R 装填";
        if (world.paused && world.message.isEmpty()) hint = "空格继续     N 单步观察";
        int len = g.getFontMetrics().stringWidth(hint) + 26;
        g.setColor(new Color(12, 26, 42, 222));
        g.fillRoundRect(16, getHeight() - 52, len, 34, 14, 14);
        g.setColor(new Color(234, 243, 249));
        g.drawString(hint, 29, getHeight() - 30);
    }
}
