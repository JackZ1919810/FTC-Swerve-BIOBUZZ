package org.firstinspires.ftc.teamcode.util;

/**
 * Piecewise-linear lookup (e.g. distance -> RPM).
 *   between points: y = y1 + (x - x1) / (x2 - x1) * (y2 - y1)
 *   outside:        nearest end value
 */
public final class InterpolationTable {
    private InterpolationTable() {}

    /** xs ascending, ys same count. NaN if x is NaN or the table is invalid. */
    public static double interpolate(double[] xs, double[] ys, double x) {
        if (Double.isNaN(x) || !isValid(xs, ys)) return Double.NaN;

        int last = xs.length - 1;
        if (x <= xs[0]) return ys[0];
        if (x >= xs[last]) return ys[last];

        for (int i = 0; i < last; i++) {
            if (x <= xs[i + 1]) {
                double t = (x - xs[i]) / (xs[i + 1] - xs[i]);   // 0..1 along the segment
                return ys[i] + t * (ys[i + 1] - ys[i]);
            }
        }
        return ys[last];   // unreachable
    }

    /** Non-empty, equal counts, xs strictly increasing. */
    public static boolean isValid(double[] xs, double[] ys) {
        if (xs == null || ys == null || xs.length == 0 || xs.length != ys.length) return false;
        for (int i = 0; i < xs.length - 1; i++) {
            if (!(xs[i + 1] > xs[i])) return false;   // also catches NaN
        }
        return true;
    }
}
