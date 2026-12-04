package org.firstinspires.ftc.teamcode.util;

public class TriangleZone {
    private final double[] a, b, c;

    public TriangleZone(double[] a, double[] b, double[] c) {
        this.a = a;
        this.b = b;
        this.c = c;
    }

    public boolean contains(double px, double py) {
        double d1 = cross(px, py, a[0], a[1], b[0], b[1]);
        double d2 = cross(px, py, b[0], b[1], c[0], c[1]);
        double d3 = cross(px, py, c[0], c[1], a[0], a[1]);

        boolean hasNeg = (d1 < 0) || (d2 < 0) || (d3 < 0);
        boolean hasPos = (d1 > 0) || (d2 > 0) || (d3 > 0);
        return !(hasNeg && hasPos);
    }

    // Returns {px, py} if inside; otherwise the closest perpendicular point on an edge (or vertex)
    public double[] closestPoint(double px, double py) {
        if (contains(px, py)) {
            return new double[]{px, py};
        }
        double[] p1 = closestPointOnSegment(px, py, a, b);
        double[] p2 = closestPointOnSegment(px, py, b, c);
        double[] p3 = closestPointOnSegment(px, py, c, a);

        double d1 = distSq(px, py, p1[0], p1[1]);
        double d2 = distSq(px, py, p2[0], p2[1]);
        double d3 = distSq(px, py, p3[0], p3[1]);

        if (d1 <= d2 && d1 <= d3) return p1;
        if (d2 <= d1 && d2 <= d3) return p2;
        return p3;
    }

    public double distanceTo(double px, double py) {
        double[] closest = closestPoint(px, py);
        return Math.hypot(px - closest[0], py - closest[1]);
    }

    private double[] closestPointOnSegment(double px, double py, double[] v1, double[] v2) {
        double dx = v2[0] - v1[0];
        double dy = v2[1] - v1[1];
        double lenSq = dx * dx + dy * dy;
        if (lenSq == 0) return new double[]{v1[0], v1[1]};

        double t = ((px - v1[0]) * dx + (py - v1[1]) * dy) / lenSq;
        t = Math.max(0.0, Math.min(1.0, t));
        return new double[]{v1[0] + t * dx, v1[1] + t * dy};
    }

    private double cross(double px, double py, double x1, double y1, double x2, double y2) {
        return (px - x2) * (y1 - y2) - (x1 - x2) * (py - y2);
    }

    private double distSq(double x1, double y1, double x2, double y2) {
        double dx = x1 - x2, dy = y1 - y2;
        return dx * dx + dy * dy;
    }
}