package com.slingshot3d;

import java.util.Arrays;

/**
 * 3D 空间哈希网格（预分配定长原始数组）：哈希相同不代表空间坐标相同，查询时再核验三轴格号。
 */
public class SpatialHashGrid3D {
    public static final int TABLE_SIZE = 4096;
    public static final int TABLE_MASK = TABLE_SIZE - 1;

    public final double cellSize;
    public final double invCellSize;
    public final int[] head = new int[TABLE_SIZE];
    public final int[] next;
    private final int[] cellX, cellY, cellZ;

    public SpatialHashGrid3D(double cellSize, int maxItems) {
        this.cellSize = cellSize;
        this.invCellSize = 1.0 / cellSize;
        this.next = new int[Math.max(1, maxItems)];
        cellX = new int[next.length];
        cellY = new int[next.length];
        cellZ = new int[next.length];
        clear();
    }

    public void clear() {
        Arrays.fill(head, -1);
    }

    public int cell(double v) {
        return (int) Math.floor(v * invCellSize);
    }

    public static int hash(int cx, int cy, int cz) {
        int h = cx * 73856093 ^ cy * 19349663 ^ cz * 83492791;
        return h & TABLE_MASK;
    }

    public void insert(int idx, double x, double y, double z) {
        cellX[idx] = cell(x);
        cellY[idx] = cell(y);
        cellZ[idx] = cell(z);
        int h = hash(cellX[idx], cellY[idx], cellZ[idx]);
        next[idx] = head[h];
        head[h] = idx;
    }

    public boolean inCell(int i, int cx, int cy, int cz) {
        return cellX[i] == cx && cellY[i] == cy && cellZ[i] == cz;
    }
}
