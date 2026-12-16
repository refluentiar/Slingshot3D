package com.slingshot3d;

import java.awt.Color;

/** 场景材质色。光照、浸水和应变分别在这些基色之上处理。 */
final class SceneColors {
    private SceneColors() {}

    static final Color CORAL = new Color(0xFF6954);
    static final Color GOLD = new Color(0xFFBC38);
    static final Color TEAL = new Color(0x28C7B6);
    static final Color BLUE = new Color(0x499BFF);
    static final Color VIOLET = new Color(0xA18AF8);
    static final Color IVORY = new Color(0xFFF5DB);
    static final Color WOOD = new Color(0xEDAF68);
    static final Color STEEL = new Color(0x8CAAC8);
    static final Color RUBBER = new Color(0xFF6938);
    static final Color WALL = new Color(0x8DA7C2);
    static final Color SOFT = new Color(0xAE93F3);
    private static final Color[] FOAM = {SOFT, new Color(0x829DFF), new Color(0xCF98EC), new Color(0x9891F2)};
    static Color soft(int index) { return FOAM[Math.floorMod(index, FOAM.length)]; }
    private static final Color[] DOMINO = {CORAL, GOLD, TEAL, BLUE, VIOLET};

    static Color domino(int index) { return DOMINO[Math.floorMod(index, DOMINO.length)]; }

    static Color mix(Color a, Color b, double t) {
        t=Math.max(0.0, Math.min(1.0, t));
        return new Color((int)Math.round(a.getRed()*(1-t)+b.getRed()*t),
                         (int)Math.round(a.getGreen()*(1-t)+b.getGreen()*t),
                         (int)Math.round(a.getBlue()*(1-t)+b.getBlue()*t));
    }
}
