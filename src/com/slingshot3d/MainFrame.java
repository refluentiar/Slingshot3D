package com.slingshot3d;

import javax.swing.JFrame;
import javax.swing.JScrollPane;
import javax.swing.Timer;
import java.awt.BorderLayout;
import java.awt.Dimension;
import java.awt.event.ActionEvent;
import java.awt.event.ActionListener;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;

/**
 * Swing 主窗口，以 16 ms 周期定时器驱动固定步长物理循环与画面重绘。
 */
public class MainFrame extends JFrame {
    private final PhysicsWorld world;
    private final Camera3D camera;
    private final SimulationPanel simPanel;
    private final ControlPanel controlPanel;
    private final Timer loopTimer;

    private long lastTickNanos = System.nanoTime();

    public MainFrame() {
        super("Slingshot3D 物理仿真引擎 (Java Swing)");
        this.world = new PhysicsWorld();
        this.camera = new Camera3D();
        this.simPanel = new SimulationPanel(world, camera);
        this.controlPanel = new ControlPanel(world, simPanel);

        setLayout(new BorderLayout());
        add(simPanel, BorderLayout.CENTER);
        JScrollPane scrollPane = new JScrollPane(controlPanel);
        scrollPane.setPreferredSize(new Dimension(328, 760));
        scrollPane.setHorizontalScrollBarPolicy(JScrollPane.HORIZONTAL_SCROLLBAR_NEVER);
        scrollPane.getVerticalScrollBar().setUnitIncrement(24);
        scrollPane.getViewport().setBackground(ControlPanel.BG);
        scrollPane.setBorder(null);
        add(scrollPane, BorderLayout.EAST);

        java.awt.Rectangle area = java.awt.GraphicsEnvironment.getLocalGraphicsEnvironment()
            .getMaximumWindowBounds();
        setMinimumSize(new Dimension(Math.min(950, area.width), Math.min(600, area.height)));
        setSize(Math.min(1280, area.width), Math.min(804, area.height));
        setLocationRelativeTo(null);
        setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);

        loopTimer = new Timer(16, new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                long now = System.nanoTime();
                double frameDt = (now - lastTickNanos) / 1_000_000_000.0;
                lastTickNanos = now;
                if (world.playback.advance(world,frameDt)>0) simPanel.updateFollow();
                simPanel.repaint();
            }
        });

        addWindowListener(new WindowAdapter() {
            @Override
            public void windowClosed(WindowEvent e) {
                loopTimer.stop();
                controlPanel.stopTimers();
            }
        });

        lastTickNanos = System.nanoTime();
        loopTimer.start();
    }
}
